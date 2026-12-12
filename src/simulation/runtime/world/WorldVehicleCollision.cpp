// Continuous swept aircraft-to-aircraft mid-air physical collision solver (Req #3):
// swept bounding-sphere broadphase, Airframe section/panel OBB 15-axis SAT narrowphase
// with ellipsoid fallback, 3-D rigid-body impulse solve conserving linear & angular
// momentum, and direct routing into WorldDamage, DebrisField, CombatVfx, and Referee telemetry.

#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldDamageInternal.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/mission_systems/damage/Debris.h"
#include "simulation/mission_systems/damage/Impact.h"
#include "simulation/mission_systems/refuel/AerialRefuel.h"
#include "foundation/core/Log.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace fsim::session {

using namespace damage_detail;

namespace {

using ms::damage::V3;
using ms::damage::cross;
using ms::damage::dot;
using ms::damage::length;
using ms::damage::normalized;

struct Quat {
    double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
};

Quat mat3ToQuat(const double R[9]) noexcept {
    const double trace = R[0] + R[4] + R[8];
    Quat q;
    if (trace > 0.0) {
        const double s = 2.0 * std::sqrt(trace + 1.0);
        q.w = 0.25 * s;
        q.x = (R[7] - R[5]) / s;
        q.y = (R[2] - R[6]) / s;
        q.z = (R[3] - R[1]) / s;
    } else if (R[0] > R[4] && R[0] > R[8]) {
        const double s = 2.0 * std::sqrt(std::max(1.0 + R[0] - R[4] - R[8], 1e-12));
        q.w = (R[7] - R[5]) / s;
        q.x = 0.25 * s;
        q.y = (R[1] + R[3]) / s;
        q.z = (R[2] + R[6]) / s;
    } else if (R[4] > R[8]) {
        const double s = 2.0 * std::sqrt(std::max(1.0 + R[4] - R[0] - R[8], 1e-12));
        q.w = (R[2] - R[6]) / s;
        q.x = (R[1] + R[3]) / s;
        q.y = 0.25 * s;
        q.z = (R[5] + R[7]) / s;
    } else {
        const double s = 2.0 * std::sqrt(std::max(1.0 + R[8] - R[0] - R[4], 1e-12));
        q.w = (R[3] - R[1]) / s;
        q.x = (R[2] + R[6]) / s;
        q.y = (R[5] + R[7]) / s;
        q.z = 0.25 * s;
    }
    const double len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (len > 1e-12) {
        q.x /= len; q.y /= len; q.z /= len; q.w /= len;
    } else {
        q = {};
    }
    return q;
}

Quat slerpQuat(const Quat& a, Quat b, double t) noexcept {
    double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0.0) {
        d = -d;
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
    }
    Quat out;
    if (d > 0.9995) {
        out = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z), a.w + t * (b.w - a.w)};
    } else {
        const double theta = std::acos(std::clamp(d, -1.0, 1.0));
        const double sinT = std::sin(theta);
        const double w0 = std::sin((1.0 - t) * theta) / sinT;
        const double w1 = std::sin(t * theta) / sinT;
        out = {w0 * a.x + w1 * b.x, w0 * a.y + w1 * b.y, w0 * a.z + w1 * b.z, w0 * a.w + w1 * b.w};
    }
    const double len = std::sqrt(out.x * out.x + out.y * out.y + out.z * out.z + out.w * out.w);
    if (len > 1e-12) {
        out.x /= len; out.y /= len; out.z /= len; out.w /= len;
    }
    return out;
}

void quatToMat3(const Quat& q, double R[9]) noexcept {
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    R[0] = 1.0 - 2.0 * (yy + zz); R[1] = 2.0 * (xy - wz);       R[2] = 2.0 * (xz + wy);
    R[3] = 2.0 * (xy + wz);       R[4] = 1.0 - 2.0 * (xx + zz); R[5] = 2.0 * (yz - wx);
    R[6] = 2.0 * (xz - wy);       R[7] = 2.0 * (yz + wx);       R[8] = 1.0 - 2.0 * (xx + yy);
}

V3 mulMat3(const double R[9], const V3& v) noexcept {
    return {R[0] * v.x + R[1] * v.y + R[2] * v.z,
            R[3] * v.x + R[4] * v.y + R[5] * v.z,
            R[6] * v.x + R[7] * v.y + R[8] * v.z};
}

V3 mulMat3T(const double R[9], const V3& v) noexcept {
    return {R[0] * v.x + R[3] * v.y + R[6] * v.z,
            R[1] * v.x + R[4] * v.y + R[7] * v.z,
            R[2] * v.x + R[5] * v.y + R[8] * v.z};
}

struct LocalObb {
    int sectionIndex = -1;
    std::string sectionName = "hull";
    V3 centerFromCgBody{};
    V3 halfExtents{};
    bool ellipsoidFallback = false;
};

struct WorldObb {
    V3 center{};
    std::array<V3, 3> axes{};
    V3 half{};
    bool ellipsoidFallback = false;
};

WorldObb transformObb(const LocalObb& local, const V3& cgEcef, const double R[9]) noexcept {
    WorldObb w;
    w.center = cgEcef + mulMat3(R, local.centerFromCgBody);
    w.axes[0] = {R[0], R[3], R[6]};
    w.axes[1] = {R[1], R[4], R[7]};
    w.axes[2] = {R[2], R[5], R[8]};
    w.half = local.halfExtents;
    w.ellipsoidFallback = local.ellipsoidFallback;
    return w;
}

V3 clampPointToObb(const WorldObb& box, const V3& pt) noexcept {
    const V3 d = pt - box.center;
    const double cx = std::clamp(dot(d, box.axes[0]), -box.half.x, box.half.x);
    const double cy = std::clamp(dot(d, box.axes[1]), -box.half.y, box.half.y);
    const double cz = std::clamp(dot(d, box.axes[2]), -box.half.z, box.half.z);
    return box.center + box.axes[0] * cx + box.axes[1] * cy + box.axes[2] * cz;
}

struct SatResult {
    bool overlap = false;
    double minPenetration = 1e30;
    V3 normalBtoA{};
};

/// Exact 15-axis Separating Axis Theorem test between two 3-D OBBs.
/// For ellipsoidFallback boxes, also validates tighter inscribed-ellipsoid overlap.
SatResult obbOverlapSat(const WorldObb& a, const WorldObb& b) noexcept {
    SatResult res;
    const V3 d = a.center - b.center;

    auto testAxis = [&](const V3& rawAxis) -> bool {
        const double len = length(rawAxis);
        if (!(len > 1e-7)) return true; // parallel edges, skip degenerate cross axis
        const V3 axis = rawAxis * (1.0 / len);
        const double rA = a.half.x * std::abs(dot(a.axes[0], axis)) +
                          a.half.y * std::abs(dot(a.axes[1], axis)) +
                          a.half.z * std::abs(dot(a.axes[2], axis));
        const double rB = b.half.x * std::abs(dot(b.axes[0], axis)) +
                          b.half.y * std::abs(dot(b.axes[1], axis)) +
                          b.half.z * std::abs(dot(b.axes[2], axis));
        const double dist = std::abs(dot(d, axis));
        const double pen = (rA + rB) - dist;
        if (pen < 0.0) return false;
        if (pen < res.minPenetration) {
            res.minPenetration = pen;
            res.normalBtoA = (dot(d, axis) >= 0.0) ? axis : (axis * (-1.0));
        }
        return true;
    };

    for (std::size_t i = 0; i < 3; ++i) if (!testAxis(a.axes[i])) return res;
    for (std::size_t j = 0; j < 3; ++j) if (!testAxis(b.axes[j])) return res;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            if (!testAxis(cross(a.axes[i], b.axes[j]))) return res;
        }
    }

    // Ellipsoid refinement when either box is an unsectioned fallback hull.
    if (a.ellipsoidFallback || b.ellipsoidFallback) {
        const V3 pInA = clampPointToObb(a, b.center);
        const V3 pInB = clampPointToObb(b, a.center);
        const V3 mid = (pInA + pInB) * 0.5;
        auto insideEllipsoid = [](const WorldObb& box, const V3& p) {
            if (!box.ellipsoidFallback) return true;
            const V3 rel = p - box.center;
            const double lx = dot(rel, box.axes[0]) / std::max(box.half.x, 1e-3);
            const double ly = dot(rel, box.axes[1]) / std::max(box.half.y, 1e-3);
            const double lz = dot(rel, box.axes[2]) / std::max(box.half.z, 1e-3);
            return (lx * lx + ly * ly + lz * lz) <= 1.08;
        };
        if (!insideEllipsoid(a, mid) && !insideEllipsoid(b, mid)) {
            return res;
        }
    }

    res.overlap = true;
    return res;
}

V3 obbOverlapMidpoint(const WorldObb& a, const WorldObb& b) noexcept {
    // Two-pass alternating projection converges directly into the true overlap region (e.g. clipped wingtips).
    V3 pA = clampPointToObb(a, b.center);
    V3 pB = clampPointToObb(b, a.center);
    pA = clampPointToObb(a, pB);
    pB = clampPointToObb(b, pA);
    return (pA + pB) * 0.5;
}

bool sweptSphereOverlap(const V3& d0, const V3& deltaD, double radiusSum, double& tEnter, double& tExit) noexcept {
    const double r2 = radiusSum * radiusSum;
    const double c = dot(d0, d0) - r2;
    const double a = dot(deltaD, deltaD);
    if (a <= 1e-12) {
        if (c <= 0.0) {
            tEnter = 0.0;
            tExit = 1.0;
            return true;
        }
        return false;
    }
    const double b = 2.0 * dot(d0, deltaD);
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return false;
    const double sqrtD = std::sqrt(std::max(disc, 0.0));
    const double t0 = (-b - sqrtD) / (2.0 * a);
    const double t1 = (-b + sqrtD) / (2.0 * a);
    if (t1 < 0.0 || t0 > 1.0) return false;
    tEnter = std::clamp(t0, 0.0, 1.0);
    tExit = std::clamp(t1, 0.0, 1.0);
    return tEnter <= tExit;
}

int sectionSlotOfName(const std::string& name) noexcept {
    if (name == "nose") return 0;
    if (name == "centre") return 1;
    if (name == "left wing") return 2;
    if (name == "right wing") return 3;
    if (name == "tail") return 4;
    return -1;
}

bool isCoreSectionName(const std::string& name) noexcept {
    return name.empty() || name == "hull" || name == "centre" || name == "nose";
}

/// Evaluate peak impulsive root-bending shear ratio against both authored bending axes
/// and chordwise in-plane bending for cantilevered sections (wings / tail).
double sectionCollisionShearRatio(const ms::damage::Airframe& frame, const ms::damage::VehicleDamage* dmg,
                                  int secIdx, const V3& contactOriginBody, const V3& impulseBody) noexcept {
    if (secIdx < 0 || static_cast<std::size_t>(secIdx) >= frame.sections.size()) return 0.0;
    const auto& sec = frame.sections[static_cast<std::size_t>(secIdx)];
    if (!sec.hasRoot || sec.axes.empty() || sec.strengthNm.empty()) return 0.0;
    if (isCoreSectionName(sec.name)) return 0.0;

    double span = 1.0;
    for (const auto& p : frame.panels) {
        if (p.section == secIdx) {
            span = std::max(span, length(p.middle() - sec.root));
        }
    }
    const double nUlt = std::max(frame.nUltimate[1], 6.0);
    const double omega1 = std::sqrt(nUlt * kG / std::max(ms::damage::kTipDeflection * span, 0.05));
    const V3 arm = contactOriginBody - sec.root;
    const V3 mPeak = cross(arm, impulseBody) * omega1;

    const double remStrength =
        (dmg && static_cast<std::size_t>(secIdx) < dmg->sections().size())
            ? std::max(dmg->sections()[static_cast<std::size_t>(secIdx)].strength, 0.05)
            : 1.0;

    double maxRatio = 0.0;
    for (std::size_t k = 0; k < sec.axes.size() && k < sec.strengthNm.size(); ++k) {
        if (!(sec.strengthNm[k] > 1.0)) continue;
        const double mAxis = std::abs(dot(mPeak, normalized(sec.axes[k])));
        maxRatio = std::max(maxRatio, mAxis / (sec.strengthNm[k] * remStrength));
    }

    // Wings only author flapwise bending [1,0,0]; also check in-plane chordwise bending about Z
    // (orthogonal to primary bending axis and span) using 55% of primary spar bending capacity.
    if (sec.axes.size() == 1 && sec.strengthNm[0] > 1.0) {
        const V3 spanDir = normalized(sec.cg - sec.root);
        V3 chordAxis = cross(normalized(sec.axes[0]), spanDir);
        if (length(chordAxis) < 0.2) chordAxis = {0.0, 0.0, 1.0};
        chordAxis = normalized(chordAxis);
        const double mChord = std::abs(dot(mPeak, chordAxis));
        const double chordStrength = 0.55 * sec.strengthNm[0] * remStrength;
        maxRatio = std::max(maxRatio, mChord / chordStrength);
    }
    return maxRatio;
}

int closestPanelInSection(const ms::damage::Airframe& frame, int secIdx, const V3& pointOriginBody) noexcept {
    int best = -1;
    double bestD2 = 1e30;
    for (std::size_t i = 0; i < frame.panels.size(); ++i) {
        if (secIdx >= 0 && frame.panels[i].section != secIdx) continue;
        const V3 d = frame.panels[i].middle() - pointOriginBody;
        const double d2 = dot(d, d);
        if (d2 < bestD2) {
            bestD2 = d2;
            best = static_cast<int>(i);
        }
    }
    return best;
}

double airframeMaxOriginRadiusM(const ms::damage::Airframe* frame) noexcept {
    if (!frame || frame->panels.empty()) return 60.0;
    struct CacheEntry {
        const ms::damage::Airframe* ptr = nullptr;
        const void* panelData = nullptr;
        std::size_t panelCount = 0;
        double radiusM = 0.0;
    };
    thread_local std::array<CacheEntry, 16> cache{};
    thread_local std::size_t nextSlot = 0;
    const std::size_t nPanels = frame->panels.size();
    const void* panelData = frame->panels.data();
    for (const auto& entry : cache) {
        if (entry.ptr == frame && entry.panelData == panelData && entry.panelCount == nPanels) return entry.radiusM;
    }
    double maxR2 = 0.0;
    const auto acc = [&](const V3& p) noexcept {
        const double r2 = p.x * p.x + p.y * p.y + p.z * p.z;
        if (r2 > maxR2) maxR2 = r2;
    };
    for (const auto& panel : frame->panels) {
        if (panel.surface) {
            for (const auto& corner : panel.corners) acc(corner);
        } else {
            acc({std::abs(panel.centre.x) + std::abs(panel.half.x),
                 std::abs(panel.centre.y) + std::abs(panel.half.y),
                 std::abs(panel.centre.z) + std::abs(panel.half.z)});
        }
    }
    const double r = std::sqrt(maxR2);
    cache[nextSlot++ & 15u] = {frame, panelData, nPanels, r};
    return r;
}

V3 nedToEcefVec(const sim::VehicleState& st, const V3& ned) noexcept {
    const double sLat = std::sin(st.latitudeRad);
    const double cLat = std::cos(st.latitudeRad);
    const double sLon = std::sin(st.longitudeRad);
    const double cLon = std::cos(st.longitudeRad);
    const V3 north{-sLat * cLon, -sLat * sLon, cLat};
    const V3 east{-sLon, cLon, 0.0};
    const V3 down{-cLat * cLon, -cLat * sLon, -sLat};
    return north * ned.x + east * ned.y + down * ned.z;
}

struct CargoChuteParams {
    double drogueCdsM2 = 0.0;
    double mainCdsM2 = 0.0;
    double drogueDeployS = 1.0;
    double mainDeployS = 2.5;
    double mainInflateS = 3.5;
    bool valid = false;
};

CargoChuteParams resolveCargoChuteParams(const std::string& storeId,
                                         const std::string& aircraftId,
                                         const std::map<std::string, std::shared_ptr<const ms::StoreCard>>& storeCards) {
    CargoChuteParams p{};
    if (!storeId.empty()) {
        if (const auto it = storeCards.find(storeId); it != storeCards.end() && it->second) {
            const auto& card = *it->second;
            const auto getVal = [&](const char* key, double def) {
                const auto pit = card.parameters.find(key);
                return (pit != card.parameters.end() && std::isfinite(pit->second.value)) ? pit->second.value : def;
            };
            const double mainCds = getVal("main_cds_m2", 0.0);
            if (mainCds > 1.0) {
                p.drogueCdsM2 = std::max(0.0, getVal("drogue_cds_m2", 6.5));
                p.mainCdsM2 = mainCds;
                p.drogueDeployS = std::max(0.1, getVal("drogue_deploy_s", 1.0));
                p.mainDeployS = std::max(p.drogueDeployS + 0.1, getVal("main_deploy_s", 2.5));
                p.mainInflateS = std::max(0.5, getVal("main_inflate_s", 3.5));
                p.valid = true;
                return p;
            }
        }
    }
    if (storeId == "cds-a22" || aircraftId == "cdsa22") {
        // FM 4-20.142: A-22 CDS bundle with static-line drogue + G-12E 64 ft canopy (~285 m^2)
        p = {6.5, 285.0, 1.0, 2.5, 3.5, true};
    } else if (storeId == "463l-pallet" || aircraftId == "463lpallet") {
        // FM 4-20.102: 463L pallet with 15 ft extraction chute + G-11B 100 ft canopy (~750 m^2)
        p = {16.0, 750.0, 1.0, 3.0, 4.0, true};
    }
    return p;
}

double stagedParachuteCdsM2(const CargoChuteParams& p, double elapsedS) noexcept {
    if (!p.valid || !(elapsedS > 0.0)) return 0.0;
    const double drogueStart = 0.5 * p.drogueDeployS;
    if (elapsedS < drogueStart) return 0.0;
    if (elapsedS < p.drogueDeployS) {
        const double u = std::clamp((elapsedS - drogueStart) / std::max(p.drogueDeployS - drogueStart, 1e-3), 0.0, 1.0);
        return p.drogueCdsM2 * u;
    }
    if (elapsedS < p.mainDeployS) {
        return p.drogueCdsM2;
    }
    if (elapsedS < p.mainDeployS + p.mainInflateS) {
        const double u = std::clamp((elapsedS - p.mainDeployS) / std::max(p.mainInflateS, 1e-3), 0.0, 1.0);
        const double smooth = u * u * (3.0 - 2.0 * u);
        return p.drogueCdsM2 + (p.mainCdsM2 - p.drogueCdsM2) * smooth;
    }
    return p.mainCdsM2;
}

} // namespace

void World::stepVehicleCollisions(double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) return;

    // 0a0. Real hydraulic refueling probe / UARRSI slipway door actuation & parasitic aerodynamic drag
    // (3.5 s hydraulic probe transit, 2.0 s dorsal slipway door, real Delta(Cd*S) drag + asymmetric yaw moment).
    for (std::size_t s = 0; s < entries_.size() && s < afterStates_.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
        const sim::VehicleState& st = afterStates_[s];
        if (st.crashed || st.diverged) continue;
        const auto* hw = e->cachedRefuelHw;
        if (!hw || hw->kind == ms::refuel::ReceptacleKind::None) {
            e->refuelProbePos01 = 0.0;
            continue;
        }
        const bool fixedProbe = e->fixedRefuelProbe;
        if (fixedProbe) {
            e->refuelProbePos01 = 1.0;
        } else if (!e->refuelProbeDamaged) {
            const double target = e->refuelProbeCommanded ? 1.0 : 0.0;
            const double transitS = (hw->kind == ms::refuel::ReceptacleKind::ProbeAndDrogue) ? 3.5 : 2.0;
            const double stepMax = dt / transitS;
            const double delta = target - e->refuelProbePos01;
            if (std::fabs(delta) <= stepMax) e->refuelProbePos01 = target;
            else e->refuelProbePos01 += std::copysign(stepMax, delta);
        }
        if (e->refuelProbePos01 > 0.01 && !st.onGround && st.airspeedTrueMs > 30.0) {
            double ambK = 288.15, ambPa = 101325.0, rho = 1.225;
            isaAtmosphereAtAltitude(st.altitudeMslM, environment_, ambK, ambPa, rho);
            (void)ambK; (void)ambPa;
            const double qBar = 0.5 * rho * st.airspeedTrueMs * st.airspeedTrueMs;
            // Protruding nose refueling probe ~0.085 m^2 drag area; flush dorsal UARRSI slipway door ~0.025 m^2
            const double cdS = (hw->kind == ms::refuel::ReceptacleKind::ProbeAndDrogue) ? 0.085 : 0.025;
            const double dragN = qBar * cdS * e->refuelProbePos01;
            const double linImp[3] = {-std::clamp(dragN * dt, 0.0, 180.0), 0.0, 0.0};
            // Subtle asymmetric yaw/pitch trim moment from outboard starboard/port probe drag arm
            const double yawMomNm = dragN * hw->portFromOriginBodyM[1];
            const double pitchMomNm = -dragN * hw->portFromOriginBodyM[2] * 0.5;
            const double angImp[3] = {
                0.0,
                std::clamp(pitchMomNm * dt, -120.0, 120.0),
                std::clamp(yawMomNm * dt, -120.0, 120.0)};
            pool_->vehicle(s).applyImpulse(linImp, angImp);
            pool_->refreshState(s);
            afterStates_[s] = pool_->states()[s];
        }
    }

    // 0a. Sync per-vehicle aerial-refueling hardware bindings (exact aircraft type, live CG, hydraulic probe/door
    // extension, and ambient turbulence) so AerialRefuelModel resolves real .glb geometry with zero guesswork.
    const auto poolStates = pool_->states();
    bool anyRefuelPayload = false;
    for (const auto& up : entries_) {
        if (!up || up->info.role != ms::Role::Aircraft) continue;
        for (const auto& p : up->ms.payloads()) {
            if (p.family == ms::Family::Refuel) {
                anyRefuelPayload = true;
                break;
            }
        }
        if (anyRefuelPayload) break;
    }
    const bool anyActiveWake = activeTankerWakeCount_ > 0u;
    if (anyRefuelPayload || anyActiveWake) {
        for (std::size_t s = 0; s < poolStates.size(); ++s) {
            const sim::VehicleState* stPtr = &poolStates[s];
            Entry* e = (s < entries_.size()) ? entries_[s].get() : nullptr;
            const bool liveAc = e && e->info.alive && e->info.role == ms::Role::Aircraft &&
                                !e->destruction.hullRetired && s < afterStates_.size() &&
                                !afterStates_[s].crashed && !afterStates_[s].diverged;
            if (liveAc) {
                if (anyRefuelPayload) {
                    auto& model = pool_->vehicle(s);
                    ms::refuel::VehicleRefuelBinding bind{};
                    bind.entityId = e->info.id;
                    bind.aircraftId = e->info.aircraft;
                    model.cgFromOriginBodyM(bind.cgFromOriginBodyM);
                    const double m = model.energy().massKg;
                    bind.massKg = (std::isfinite(m) && m > 50.0) ? m : 0.0;
                    bind.probePosition01 = e->refuelProbePos01;
                    bind.probeExplicit = e->refuelProbeExplicit;
                    bind.probeDamaged = e->refuelProbeDamaged;
                    bind.turbulence01 = std::clamp(environment_.turbulence, 0.0, 1.0);
                    ms::refuel::registerVehicleRefuelBinding(stPtr, bind);
                }
            } else {
                if (anyRefuelPayload) {
                    ms::refuel::unregisterVehicleRefuelBinding(stPtr);
                    ms::refuel::unregisterRefuelCouplingByTanker(stPtr);
                    ms::refuel::unregisterRefuelRigVisual(stPtr);
                }
                if (e && e->inTankerWake) {
                    e->inTankerWake = false;
                    if (activeTankerWakeCount_ > 0u) --activeTankerWakeCount_;
                }
            }
        }
    }

    // 0b. Heavy/large aircraft trailing-vortex downwash, unsteady Crow meandering gusts & jetwash aerodynamic
    // coupling (Burnham-Hallock 1982 + Kutta-Joukowski Gamma = n_z*m*g/(rho*V*b0)) behind all airborne heavy
    // fixed-wing generators (wingspan >= 20 m and mass >= 25 t: KC-135R, KC-46A, C-17A, C-130J, B-52H, E-3G, etc.).
    {
        wakeSourcesBuf_.clear();
        for (std::size_t s = 0; s < entries_.size() && s < afterStates_.size(); ++s) {
            Entry* e = entries_[s].get();
            if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
            const auto* hw = e->cachedRefuelHw;
            const double wingspanM = (hw && hw->wingspanM > 0.0) ? hw->wingspanM : 0.0;
            if (wingspanM < 20.0) continue;
            const sim::VehicleState& st = afterStates_[s];
            if (st.onGround || st.crashed || st.diverged || st.airspeedTrueMs < 60.0) continue;
            const double massKg = pool_->vehicle(s).energy().massKg;
            if (!std::isfinite(massKg) || massKg < 25000.0) continue;
            wakeSourcesBuf_.push_back({s, massKg, wingspanM});
        }

        if (!wakeSourcesBuf_.empty() || activeTankerWakeCount_ > 0u) {
            const double windDirRad = environment_.windDirectionDeg * (3.14159265358979323846 / 180.0);
            const double ambWindN = -environment_.windSpeedMs * std::cos(windDirRad);
            const double ambWindE = -environment_.windSpeedMs * std::sin(windDirRad);
            const double turb01 = std::clamp(environment_.turbulence, 0.0, 1.0);
            std::size_t nextWakeCount = 0u;

            for (std::size_t s = 0; s < entries_.size() && s < afterStates_.size(); ++s) {
                Entry* e = entries_[s].get();
                if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) {
                    if (e) e->inTankerWake = false;
                    continue;
                }
                const sim::VehicleState& rSt = afterStates_[s];
                auto& rModel = pool_->vehicle(s);
                if (rSt.onGround || rSt.crashed || rSt.diverged || e->windApplied) {
                    if (e->inTankerWake) {
                        e->inTankerWake = false;
                        if (!e->windApplied) {
                            rModel.setWindNed(ambWindN, ambWindE, 0.0);
                        }
                    }
                    continue;
                }
                double wakeN = 0.0, wakeE = 0.0, wakeD = 0.0;
                double rollGradRadS = 0.0;
                bool inWake = false;
                for (const auto& tk : wakeSourcesBuf_) {
                    if (tk.slot == s) continue;
                    const auto sample = ms::refuel::evaluateTankerWake(
                        afterStates_[tk.slot], tk.massKg, tk.wingspanM, rSt,
                        environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa);
                    if (!sample.active) continue;
                    inWake = true;
                    wakeN += sample.downwashNedMs[0];
                    wakeE += sample.downwashNedMs[1];
                    wakeD += sample.downwashNedMs[2];
                    rollGradRadS += sample.rollGradientRadS;
                }
                if (inWake) {
                    // Add unsteady wake-vortex Crow meandering & local eddy shear on top of JSBSim MIL-SPEC Dryden turbulence
                    const double ph = static_cast<double>(e->info.id) * 1.37;
                    const double gustMag = 0.12 + 1.35 * turb01;
                    const double gN = gustMag * (0.60 * std::sin(simTime_ * 1.43 + ph) + 0.40 * std::cos(simTime_ * 3.17 + ph * 1.7));
                    const double gE = gustMag * (0.55 * std::cos(simTime_ * 1.61 + ph * 0.8) + 0.45 * std::sin(simTime_ * 3.53 + ph));
                    const double gD = gustMag * (0.55 * std::sin(simTime_ * 1.89 + ph * 1.3) + 0.45 * std::cos(simTime_ * 4.11 + ph * 0.5));
                    const double gRoll = (0.008 + 0.055 * turb01) * std::sin(simTime_ * 2.71 + ph * 2.1);

                    rModel.setWindNed(ambWindN + wakeN + gN, ambWindE + wakeE + gE, wakeD + gD);
                    e->inTankerWake = true;
                    ++nextWakeCount;

                    const double netRollGrad = rollGradRadS + gRoll;
                    if (std::abs(netRollGrad) > 1e-4 && rSt.airspeedTrueMs > 30.0) {
                        const auto* recHw = e->cachedRefuelHw;
                        const double b = (recHw && recHw->wingspanM > 4.0) ? recHw->wingspanM : 11.0;
                        const double wingAreaM2 = std::clamp(b * b / 4.2, 12.0, 220.0);
                        double ambK = 288.15, ambPa = 101325.0, rho = 1.225;
                        isaAtmosphereAtAltitude(rSt.altitudeMslM, environment_, ambK, ambPa, rho);
                        (void)ambK; (void)ambPa;
                        const double qBar = 0.5 * rho * rSt.airspeedTrueMs * rSt.airspeedTrueMs;
                        const double deltaAlphaTip = std::clamp(netRollGrad * (0.5 * b) / rSt.airspeedTrueMs, -0.09, 0.09);
                        const double rollMomentNm = 0.25 * qBar * wingAreaM2 * b * 1.45 * deltaAlphaTip;
                        const double clampedImpulseNmS = std::clamp(rollMomentNm * dt, -3500.0, 3500.0);
                        const double zeroLin[3] = {0.0, 0.0, 0.0};
                        const double angImp[3] = {clampedImpulseNmS, 0.0, 0.0};
                        rModel.applyImpulse(zeroLin, angImp);
                        pool_->refreshState(s);
                        afterStates_[s] = pool_->states()[s];
                    }
                } else if (e->inTankerWake) {
                    e->inTankerWake = false;
                    rModel.setWindNed(ambWindN, ambWindE, 0.0);
                }
            }
            activeTankerWakeCount_ = nextWakeCount;
        }
    }

    // 0b2. Bidirectional Newton's 3rd Law aerial-refueling coupling forces, tanker paradrogue/boom drag,
    // physical rim-strike / boom-tube collision responses, and delayed noisy cockpit optical AAR visual cues.
    if (anyRefuelPayload) {
        auto applyBodyForceImpulse = [&](std::size_t slot, const sim::VehicleState& st,
                                         const double forceEcefN[3], const double armBodyM[3],
                                         double linCapNs, double angCapNms) {
            const double* R = st.rotationBodyToEcef;
            const double fx = R[0] * forceEcefN[0] + R[3] * forceEcefN[1] + R[6] * forceEcefN[2];
            const double fy = R[1] * forceEcefN[0] + R[4] * forceEcefN[1] + R[7] * forceEcefN[2];
            const double fz = R[2] * forceEcefN[0] + R[5] * forceEcefN[1] + R[8] * forceEcefN[2];
            const double mx = armBodyM[1] * fz - armBodyM[2] * fy;
            const double my = armBodyM[2] * fx - armBodyM[0] * fz;
            const double mz = armBodyM[0] * fy - armBodyM[1] * fx;
            const double linImp[3] = {
                std::clamp(fx * dt, -linCapNs, linCapNs),
                std::clamp(fy * dt, -linCapNs, linCapNs),
                std::clamp(fz * dt, -linCapNs, linCapNs)};
            const double angImp[3] = {
                std::clamp(0.45 * mx * dt, -angCapNms, angCapNms),
                std::clamp(0.45 * my * dt, -angCapNms, angCapNms),
                std::clamp(0.45 * mz * dt, -angCapNms, angCapNms)};
            pool_->vehicle(slot).applyImpulse(linImp, angImp);
            pool_->refreshState(slot);
            afterStates_[slot] = pool_->states()[slot];
        };

        // 1) Receiver-side coupling reaction forces & tanker-side equal-and-opposite reaction + paradrogue/boom drag
        for (std::size_t s = 0; s < entries_.size() && s < afterStates_.size() && s < poolStates.size(); ++s) {
            Entry* e = entries_[s].get();
            if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
            const sim::VehicleState& st = afterStates_[s];
            if (st.onGround || st.crashed || st.diverged) continue;

            ms::refuel::RefuelCouplingForce cfRec{};
            if (ms::refuel::sumRefuelCouplingForReceiver(&poolStates[s], cfRec) && cfRec.active) {
                applyBodyForceImpulse(s, st, cfRec.forceEcefN, cfRec.armBodyM, 280.0, 380.0);
            }

            ms::refuel::RefuelCouplingForce cfTk{};
            if (ms::refuel::lookupRefuelCouplingForTanker(&poolStates[s], cfTk) && cfTk.active) {
                // Equal-and-opposite coupling pull (-cfTk.forceEcefN) + deployed paradrogue/boom aero drag
                const double netTankerEcef[3] = {
                    cfTk.tankerDragForceEcefN[0] - (cfTk.receiverState ? cfTk.forceEcefN[0] : 0.0),
                    cfTk.tankerDragForceEcefN[1] - (cfTk.receiverState ? cfTk.forceEcefN[1] : 0.0),
                    cfTk.tankerDragForceEcefN[2] - (cfTk.receiverState ? cfTk.forceEcefN[2] : 0.0)};
                applyBodyForceImpulse(s, afterStates_[s], netTankerEcef, cfTk.tankerArmBodyM, 450.0, 900.0);
            }
        }

        // 2) Physical basket rim-strike & rigid boom-tube collision events (impulses, metallic sparks, probe shear & panel damage!)
        std::vector<ms::refuel::RefuelImpactEvent> impacts;
        for (std::size_t ts = 0; ts < entries_.size() && ts < poolStates.size(); ++ts) {
            ms::refuel::drainRefuelImpactEventsForTanker(&poolStates[ts], impacts);
            for (const auto& imp : impacts) {
                std::size_t recSlot = entries_.size();
                for (std::size_t rs = 0; rs < entries_.size() && rs < poolStates.size(); ++rs) {
                    if (&poolStates[rs] == imp.receiverState) {
                        recSlot = rs;
                        break;
                    }
                }
                if (recSlot >= entries_.size() || !entries_[recSlot] || !entries_[recSlot]->info.alive) continue;
                Entry& recE = *entries_[recSlot];
                const sim::VehicleState& rSt = afterStates_[recSlot];
                const double* R = rSt.rotationBodyToEcef;
                const double jx = R[0] * imp.receiverImpulseEcefNs[0] + R[3] * imp.receiverImpulseEcefNs[1] + R[6] * imp.receiverImpulseEcefNs[2];
                const double jy = R[1] * imp.receiverImpulseEcefNs[0] + R[4] * imp.receiverImpulseEcefNs[1] + R[7] * imp.receiverImpulseEcefNs[2];
                const double jz = R[2] * imp.receiverImpulseEcefNs[0] + R[5] * imp.receiverImpulseEcefNs[1] + R[8] * imp.receiverImpulseEcefNs[2];
                const double linImp[3] = {std::clamp(jx, -3000.0, 3000.0), std::clamp(jy, -3000.0, 3000.0), std::clamp(jz, -3000.0, 3000.0)};
                const double angImp[3] = {
                    std::clamp((imp.receiverArmBodyM[1] * jz - imp.receiverArmBodyM[2] * jy) * 0.5, -2400.0, 2400.0),
                    std::clamp((imp.receiverArmBodyM[2] * jx - imp.receiverArmBodyM[0] * jz) * 0.5, -2400.0, 2400.0),
                    std::clamp((imp.receiverArmBodyM[0] * jy - imp.receiverArmBodyM[1] * jx) * 0.5, -2400.0, 2400.0)};
                pool_->vehicle(recSlot).applyImpulse(linImp, angImp);
                pool_->refreshState(recSlot);
                afterStates_[recSlot] = pool_->states()[recSlot];

                if (imp.probeSheared) {
                    recE.refuelProbeDamaged = true;
                }
                if ((imp.isBoomStrike || imp.probeSheared) && ensureDamage(recE)) {
                    const auto& af = recE.damage->airframe();
                    if (!af.panels.empty()) {
                        ms::damage::Impact dImp;
                        ms::damage::Impact::PanelHits ph;
                        ph.panel = 0;
                        ph.hits = imp.isBoomStrike ? 2 : 1;
                        ph.perforations = (imp.closingSpeedMs > 3.2) ? 1 : 0;
                        ph.holeAreaM2 = imp.isBoomStrike ? 0.04 : 0.015;
                        ph.impulsePas = std::clamp(imp.closingSpeedMs * 650.0, 400.0, 4500.0);
                        dImp.panels.push_back(ph);
                        double ambK = 288.15, ambPa = 101325.0, ambRho = 1.225;
                        isaAtmosphereAtAltitude(rSt.altitudeMslM, environment_, ambK, ambPa, ambRho);
                        (void)ambK; (void)ambRho;
                        (void)recE.damage->apply(dImp, ambPa, recE.damageRng);
                    }
                    if (recE.destruction.tier < ms::damage::DestructionTier::Damaged) {
                        recE.destruction.tier = ms::damage::DestructionTier::Damaged;
                    }
                    recE.destruction.overallDamage = std::max(recE.destruction.overallDamage, imp.isBoomStrike ? 0.18 : 0.08);
                }

                // Real gentle paradrogue basket rim bumps slap the 18 kg basket & whip the hose without
                // producing giant airframe-crash white vapor clouds! Only hard boom-tube strikes, sheared
                // probes, or high-energy metal-on-metal impacts (> 2.4 m/s) emit crisp localized metallic
                // sparks — and NEVER with kScrapeFlagMidairCollision (which spawns 1.7 m white crash clouds!).
                if (imp.isBoomStrike || imp.probeSheared || imp.closingSpeedMs > 2.4) {
                    double vRecEcef[3]{};
                    ms::geom::velocityEcef(rSt, vRecEcef);
                    if (imp.isBoomStrike || imp.probeSheared) {
                        ScrapeSparkSpawn sp;
                        sp.ownerVehicleId = recE.info.id;
                        std::copy_n(imp.contactEcef, 3, sp.positionEcef);
                        std::copy_n(vRecEcef, 3, sp.velocityEcef);
                        std::copy_n(imp.normalEcef, 3, sp.normalEcef);
                        sp.frictionPowerW = imp.isBoomStrike ? 90000.0 : 35000.0;
                        sp.tangentSpeedMs = std::max(imp.closingSpeedMs * 6.0, 18.0);
                        sp.sizeScale = imp.isBoomStrike ? 0.85 : 0.48;
                        sp.wetSurface = false;
                        sp.spawnMetalFlakes = true;
                        debrisField_.spawnScrapeSparks(sp, debrisRng_);
                    }

                    ipc::CombatVfxEventWireV1 spEv{};
                    std::copy_n(imp.contactEcef, 3, spEv.positionEcef);
                    std::copy_n(vRecEcef, 3, spEv.velocityEcef);
                    spEv.dirEcef[0] = static_cast<float>(imp.normalEcef[0]);
                    spEv.dirEcef[1] = static_cast<float>(imp.normalEcef[1]);
                    spEv.dirEcef[2] = static_cast<float>(imp.normalEcef[2]);
                    spEv.magnitude = static_cast<float>(imp.isBoomStrike ? 45000.0 : 12000.0);
                    spEv.param = static_cast<float>(imp.closingSpeedMs);
                    spEv.sourceVehicleId = recE.info.id;
                    spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                    spEv.flags = 0u; // Strictly crisp dry metallic sparks ONLY (zero midair white vapor clouds!)
                    pushCombatVfxEvent(spEv);
                }

                LOG_INFO("session") << (imp.isBoomStrike ? "refuel boom-tube strike: " : "refuel basket rim strike: ")
                                    << recE.info.name << " closing=" << imp.closingSpeedMs << " m/s"
                                    << (imp.probeSheared ? " [PROBE DAMAGED]" : "");
            }
        }

        // 3) Synthesize legal, noisy, cockpit-FOV-scoped optical AAR visual cues (0.16 s delay ring buffer)
        //    so receiver Agents visually track the swinging basket / belly PDL lights WITHOUT Link-16 basket cheats!
        struct ActiveRig {
            std::size_t slot = 0;
            ms::refuel::RefuelRigVisualSnapshot snap{};
        };
        std::vector<ActiveRig> rigs;
        for (std::size_t ts = 0; ts < entries_.size() && ts < poolStates.size(); ++ts) {
            ms::refuel::RefuelRigVisualSnapshot snap{};
            if (ms::refuel::lookupRefuelRigVisual(&poolStates[ts], snap) && snap.active) {
                rigs.push_back({ts, snap});
            }
        }
        const double turb01 = std::clamp(environment_.turbulence, 0.0, 1.0);
        for (std::size_t s = 0; s < entries_.size() && s < afterStates_.size(); ++s) {
            Entry* e = entries_[s].get();
            if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
            const sim::VehicleState& rSt = afterStates_[s];
            if (rSt.onGround || rSt.crashed || rSt.diverged) {
                e->refuelVisualHistory.clear();
                continue;
            }
            ms::RefuelVisualCueV1 bestCue{};
            bestCue.sampleTimeS = simTime_;
            double bestRange = 140.0;
            const double* R = rSt.rotationBodyToEcef;
            const double rHdg = std::isfinite(rSt.eulerRad[2]) ? rSt.eulerRad[2] : 0.0;

            for (const auto& rg : rigs) {
                if (rg.slot == s) continue;
                const double dpTip[3] = {
                    rg.snap.tipEcef[0] - rSt.positionEcef[0],
                    rg.snap.tipEcef[1] - rSt.positionEcef[1],
                    rg.snap.tipEcef[2] - rSt.positionEcef[2]};
                const double dpPiv[3] = {
                    rg.snap.pivotEcef[0] - rSt.positionEcef[0],
                    rg.snap.pivotEcef[1] - rSt.positionEcef[1],
                    rg.snap.pivotEcef[2] - rSt.positionEcef[2]};
                const double tipRange = std::sqrt(dpTip[0] * dpTip[0] + dpTip[1] * dpTip[1] + dpTip[2] * dpTip[2]);
                const double pivRange = std::sqrt(dpPiv[0] * dpPiv[0] + dpPiv[1] * dpPiv[1] + dpPiv[2] * dpPiv[2]);
                const bool isBoomRig = (rg.snap.method != ms::RefuelMethodV1::ProbeAndDrogue);
                const double sightRange = isBoomRig ? pivRange : tipRange;
                if (!(sightRange > 0.5 && sightRange < bestRange)) continue;

                // Transform target & pivot into receiver structural airframe body frame (+x fwd, +y right, +z down)
                // anchored at model origin (adds recCgFromOrigin so optical cues match structural probe/port coords
                // with zero fuel-burn CG drift!).
                double recCg[3] = {0.0, 0.0, 0.0};
                pool_->vehicle(s).cgFromOriginBodyM(recCg);
                const double tipBody[3] = {
                    R[0] * dpTip[0] + R[3] * dpTip[1] + R[6] * dpTip[2] + recCg[0],
                    R[1] * dpTip[0] + R[4] * dpTip[1] + R[7] * dpTip[2] + recCg[1],
                    R[2] * dpTip[0] + R[5] * dpTip[1] + R[8] * dpTip[2] + recCg[2]};
                const double pivBody[3] = {
                    R[0] * dpPiv[0] + R[3] * dpPiv[1] + R[6] * dpPiv[2] + recCg[0],
                    R[1] * dpPiv[0] + R[4] * dpPiv[1] + R[7] * dpPiv[2] + recCg[1],
                    R[2] * dpPiv[0] + R[5] * dpPiv[1] + R[8] * dpPiv[2] + recCg[2]};

                // Cockpit forward optical FOV cone:
                //   - Probe-and-Drogue pilot sights the trailing MA-2 basket directly ahead of the nose (`tipBody`)
                //   - Flying-Boom pilot sights the tanker ventral belly & PDL strip ahead/above the canopy (`pivBody`),
                //     since the boom nozzle plugs behind the cockpit on dorsal UARRSI aircraft (F-16C/F-35A)!
                const double* sightBody = isBoomRig ? pivBody : tipBody;
                if (sightBody[0] < 1.5) continue;
                const double az = std::atan2(sightBody[1], sightBody[0]);
                const double el = std::atan2(-sightBody[2], std::hypot(sightBody[0], sightBody[1]));
                if (std::fabs(az) > 1.08 || el < -0.42 || el > 1.08) continue;

                // Realistic NASA Dryden / VisNav binocular optical & human-eye tracking noise:
                //   range depth sigma = 0.04 + 0.008*R, angular sigma = 0.0028 rad + correlated AR(1) optical jitter
                const double alphaJ = std::exp(-dt / 0.35);
                const double jSig = (0.025 + 0.075 * turb01) * std::clamp(sightRange / 18.0, 0.4, 2.5);
                for (int k = 0; k < 3; ++k) {
                    const double u = (e->refuelVisualRng.uniform(-1.0, 1.0) + e->refuelVisualRng.uniform(-1.0, 1.0)) * 0.707;
                    e->refuelVisualJitterM[k] = alphaJ * e->refuelVisualJitterM[k] + std::sqrt(1.0 - alphaJ * alphaJ) * jSig * u;
                }
                const double sigDepth = 0.04 + 0.008 * sightRange;
                const double sigAngM = 0.0028 * sightRange;
                const double nx = e->refuelVisualJitterM[0] + sigDepth * (e->refuelVisualRng.uniform(-1.0, 1.0) * 0.65);
                const double ny = e->refuelVisualJitterM[1] + sigAngM * (e->refuelVisualRng.uniform(-1.0, 1.0) * 0.65);
                const double nz = e->refuelVisualJitterM[2] + sigAngM * (e->refuelVisualRng.uniform(-1.0, 1.0) * 0.65);

                bestRange = sightRange;
                bestCue.visible = true;
                bestCue.method = rg.snap.method;
                bestCue.rigState = rg.snap.state;
                bestCue.sampleTimeS = simTime_;
                bestCue.tankerPivotRelBodyM[0] = pivBody[0] + nx;
                bestCue.tankerPivotRelBodyM[1] = pivBody[1] + ny;
                bestCue.tankerPivotRelBodyM[2] = pivBody[2] + nz;
                bestCue.targetRelBodyM[0] = tipBody[0] + nx;
                bestCue.targetRelBodyM[1] = tipBody[1] + ny;
                bestCue.targetRelBodyM[2] = tipBody[2] + nz;
                double dHdg = rg.snap.tankerHeadingRad - rHdg;
                bestCue.tankerHeadingRelRad = std::atan2(std::sin(dHdg), std::cos(dHdg));
                bestCue.rangeM = std::max(0.5, sightRange + nx);
                bestCue.pdlVisible = isBoomRig && (sightRange < 95.0);
                bestCue.pdlUpDown = bestCue.pdlVisible ? rg.snap.pdlUpDown : 0;
                bestCue.pdlFwdAft = bestCue.pdlVisible ? rg.snap.pdlFwdAft : 0;
                bestCue.rimStrikeWarning = rg.snap.whipActive;
            }
            e->refuelVisualHistory.push_back(bestCue);
            while (e->refuelVisualHistory.size() > 32u &&
                   (simTime_ - e->refuelVisualHistory.front().sampleTimeS) > 0.35) {
                e->refuelVisualHistory.pop_front();
            }
        }
    }

    // 0c. Staged extraction drogue + main cargo parachute drag & wind drift for released cargo bundles
    // (FM 4-20.142 cds-a22 G-12E 285 m^2; FM 4-20.102 463l-pallet G-11B 750 m^2) via 8-substep Strang splitting.
    {
        const double windDirRad = environment_.windDirectionDeg * (3.14159265358979323846 / 180.0);
        const V3 baseWindNed{-environment_.windSpeedMs * std::cos(windDirRad),
                             -environment_.windSpeedMs * std::sin(windDirRad), 0.0};
        for (std::size_t s = 0; s < entries_.size() && s < stepStates_.size() && s < afterStates_.size(); ++s) {
            Entry* e = entries_[s].get();
            if (!e || !e->info.alive || e->info.role != ms::Role::Weapon || !e->hasCargoChute) continue;
            const sim::VehicleState& st0 = stepStates_[s];
            const sim::VehicleState& st1 = afterStates_[s];
            if (st1.onGround || st1.crashed || st1.diverged) continue;

            const CargoChuteParams chute = resolveCargoChuteParams(e->origin.store, e->info.aircraft, storeCards_);
            if (!chute.valid) continue;

            const double launchT = (e->info.launchTimeS > 0.0) ? e->info.launchTimeS : e->origin.launchTimeS;
            const double elapsedS = std::max(0.0, simTime_ - launchT);
            const double cdsM2 = stagedParachuteCdsM2(chute, elapsedS);
            if (!(cdsM2 > 0.05)) continue;

            auto& model = pool_->vehicle(s);
            const double massKg = std::max(model.energy().massKg, 20.0);
            double ambK = 288.15, ambPa = 101325.0, rho = 1.225;
            isaAtmosphereAtAltitude(st1.altitudeMslM, environment_, ambK, ambPa, rho);
            (void)ambK; (void)ambPa;
            const double kDrag = (0.5 * rho * cdsM2) / massKg; // 1/m

            // Honor active altitude-stratified WindShearProfile (Ekman surface layer + Gaussian jet stream)
            // attached to the cargo bundle or its releasing transport aircraft.
            V3 windNed = baseWindNed;
            const effects::WindShearProfile* ws = findWindShearProfile(e->info.id);
            const std::uint32_t launcherId = (e->info.launcher != 0u) ? e->info.launcher : e->origin.launcher;
            if (!ws && launcherId != 0u) ws = findWindShearProfile(launcherId);
            if (ws) {
                double wN = baseWindNed.x, wE = baseWindNed.y;
                sampleLocalWindNed(ws, st1.latitudeRad, st1.longitudeRad, st1.altitudeMslM, wN, wE);
                windNed = V3{wN, wE, 0.0};
            }

            const V3 v0Ned{st0.velocityNedMs[0], st0.velocityNedMs[1], st0.velocityNedMs[2]};
            const V3 v1Ned{st1.velocityNedMs[0], st1.velocityNedMs[1], st1.velocityNedMs[2]};
            const V3 aJsbNed = (v1Ned - v0Ned) * (1.0 / dt);

            // 8-substep unconditionally stable Strang-split quadratic parachute drag in air-relative NED frame.
            V3 vRel = v0Ned - windNed;
            constexpr int kSubsteps = 8;
            const double h = dt / static_cast<double>(kSubsteps);
            for (int stepIdx = 0; stepIdx < kSubsteps; ++stepIdx) {
                vRel = vRel + aJsbNed * (0.5 * h);
                const double spd = length(vRel);
                if (spd > 1e-6) {
                    vRel = vRel * (1.0 / (1.0 + kDrag * spd * h));
                }
                vRel = vRel + aJsbNed * (0.5 * h);
            }
            const V3 vTargetNed = vRel + windNed;
            const V3 dvNed = vTargetNed - v1Ned;
            const V3 dvEcef = nedToEcefVec(st1, dvNed);
            const V3 dvBody = unrotate(st1, dvEcef);
            const double linImpBody[3] = {massKg * dvBody.x, massKg * dvBody.y, massKg * dvBody.z};

            // Parachute riser pendulum damping: dissipate tumbling angular rates (strictly energy-removing).
            const double dampFrac = 1.0 - std::exp(-4.0 * dt);
            const double iEst = massKg * 0.45;
            const double angImpBody[3] = {
                -iEst * st1.angularRateBodyRadS[0] * dampFrac,
                -iEst * st1.angularRateBodyRadS[1] * dampFrac,
                -iEst * st1.angularRateBodyRadS[2] * dampFrac};
            model.applyImpulse(linImpBody, angImpBody);
            pool_->refreshState(s);
            afterStates_[s] = pool_->states()[s];
        }
    }

    struct Candidate {
        std::size_t slot = 0;
        Entry* entry = nullptr;
        V3 p0{}, p1{};
        V3 v0{}, v1{};
        V3 w0{}, w1{};
        Quat q0{}, q1{};
        V3 cgBody{};
        double conservativeBoundRadiusM = 60.0;
        double boundRadiusM = 5.0;
        double massKg = 8000.0;
        double inertiaBody[9] = {};
        double pressurePa = 101325.0;
        AirframeScale scale{};
        const ms::damage::Airframe* frame = nullptr;
        std::vector<LocalObb> obbs;
        bool detailed = false;
        bool newlyCrashed = false;
    };

    const bool hasCarriers = carriers_ && carriers_->carrierCount() > 0;
    {
        std::size_t eligibleAircraft = 0u;
        for (std::size_t s = 0; s < entries_.size() && s < stepStates_.size() && s < afterStates_.size(); ++s) {
            const Entry* e = entries_[s].get();
            if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
            const sim::VehicleState& st0 = stepStates_[s];
            const sim::VehicleState& st1 = afterStates_[s];
            const bool newlyCrashedThisTick = hasCarriers && !st0.crashed && st1.crashed && !e->impactedHandled;
            if (st0.crashed || st1.diverged) continue;
            if (st1.crashed && !newlyCrashedThisTick) continue;
            if (++eligibleAircraft >= 2u || hasCarriers) break;
        }
        if (eligibleAircraft == 0u || (!hasCarriers && eligibleAircraft < 2u)) return;
    }

    std::vector<Candidate> cands;
    cands.reserve(entries_.size());

    for (std::size_t s = 0; s < entries_.size() && s < stepStates_.size() && s < afterStates_.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
        const sim::VehicleState& st0 = stepStates_[s];
        const sim::VehicleState& st1 = afterStates_[s];
        const bool newlyCrashedThisTick = hasCarriers && !st0.crashed && st1.crashed && !e->impactedHandled;
        if (st0.crashed || st1.diverged) continue;
        if (st1.crashed && !newlyCrashedThisTick) continue;

        auto& model = pool_->vehicle(s);
        Candidate c;
        c.slot = s;
        c.entry = e;
        c.newlyCrashed = newlyCrashedThisTick;
        c.p0 = v3(st0.positionEcef);
        c.v0 = rotate(st0, v3(st0.velocityBodyMs));
        if (newlyCrashedThisTick) {
            // Reconstruct the un-arrested tick sweep so an aircraft that crossed the carrier's 2-D
            // deck footprint below deck level (stern ramp / hull side strike) is tested against the
            // exact 3-D steel bulkhead normal before World::impacted falls back to flat ground!
            c.v1 = c.v0;
            c.p1 = c.p0 + c.v0 * dt;
        } else {
            c.p1 = v3(st1.positionEcef);
            c.v1 = rotate(st1, v3(st1.velocityBodyMs));
        }

        double cgArr[3] = {0.0, 0.0, 0.0};
        model.cgFromOriginBodyM(cgArr);
        c.cgBody = v3(cgArr);

        c.frame = e->damage ? &e->damage->airframe() : e->cachedAirframe;
        if (c.frame && !c.frame->panels.empty() && !c.frame->sections.empty()) {
            // Exact triangle-inequality upper bound on exact OBB boundRadiusM (||p - cg|| <= ||p|| + ||cg||),
            // with generous margin covering degenerate/separated fallback ellipsoids.
            const double originRadM = (c.frame == e->cachedAirframe)
                                          ? e->cachedAirframeOriginRadiusM
                                          : airframeMaxOriginRadiusM(c.frame);
            c.conservativeBoundRadiusM = std::max(originRadM + length(c.cgBody) + 2.0, 2.0);
        } else if (e->surfaceModel) {
            const auto& sp = e->surfaceModel->spec();
            c.conservativeBoundRadiusM = 0.5 * std::hypot(sp.lengthM, sp.beamM, sp.heightM) + 2.0;
        } else {
            c.conservativeBoundRadiusM = 80.0;
        }
        cands.push_back(std::move(c));
    }

    if (cands.empty() || (!hasCarriers && cands.size() < 2)) return;

    const auto ensureDetailed = [&](Candidate& c) {
        if (c.detailed) return;
        c.detailed = true;
        Entry* e = c.entry;
        const sim::VehicleState& st0 = stepStates_[c.slot];
        const sim::VehicleState& st1 = afterStates_[c.slot];
        auto& model = pool_->vehicle(c.slot);
        c.w0 = rotate(st0, v3(st0.angularRateBodyRadS));
        c.w1 = rotate(st1, v3(st1.angularRateBodyRadS));
        c.q0 = mat3ToQuat(st0.rotationBodyToEcef);
        c.q1 = mat3ToQuat(st1.rotationBodyToEcef);

        const auto* surfUnit = (e->info.type.rfind("surface:", 0) == 0)
                                   ? dynamic_cast<const sim::SurfaceUnitModel*>(&model)
                                   : nullptr;
        if (surfUnit) {
            const auto& sp = surfUnit->spec();
            c.massKg = std::max(sp.massKg, 500.0);
            c.inertiaBody[0] = (c.massKg / 12.0) * (sp.beamM * sp.beamM + sp.heightM * sp.heightM);
            c.inertiaBody[4] = (c.massKg / 12.0) * (sp.lengthM * sp.lengthM + sp.heightM * sp.heightM);
            c.inertiaBody[8] = (c.massKg / 12.0) * (sp.lengthM * sp.lengthM + sp.beamM * sp.beamM);
            c.scale = computeAirframeScale(nullptr, model, c.massKg);
            c.scale.lengthM = sp.lengthM;
            c.scale.spanM = sp.beamM;
            c.scale.heightM = sp.heightM;
        } else if (const auto matter = captureMatter(*e, model)) {
            c.massKg = (std::isfinite(matter->rigid.massKg) && matter->rigid.massKg > 0.05) ? matter->rigid.massKg : 8000.0;
            std::copy_n(matter->rigid.inertiaBodyKgM2, 9, c.inertiaBody);
            if (std::isfinite(matter->pressurePa) && matter->pressurePa > 100.0) c.pressurePa = matter->pressurePa;
            c.scale = computeAirframeScale(c.frame, model, c.massKg);
        } else {
            const double aboard = model.energy().massKg;
            c.massKg = (std::isfinite(aboard) && aboard > 0.05) ? aboard : 8000.0;
            c.inertiaBody[0] = c.massKg * 1.5;
            c.inertiaBody[4] = c.massKg * 4.8;
            c.inertiaBody[8] = c.massKg * 5.8;
            c.scale = computeAirframeScale(c.frame, model, c.massKg);
        }

        // Build tight per-section OBBs from attached Airframe panels (or authored SurfaceUnitSpec / ellipsoid fallback).
        double maxR = 0.0;
        if (surfUnit) {
            const auto& sp = surfUnit->spec();
            LocalObb box;
            box.sectionIndex = -1;
            box.sectionName = "centre";
            box.centerFromCgBody = {};
            box.halfExtents = {std::max(0.5 * sp.lengthM, 0.5),
                               std::max(0.5 * sp.beamM, 0.5),
                               std::max(0.5 * sp.heightM, 0.5)};
            box.ellipsoidFallback = false;
            maxR = length(box.halfExtents);
            c.obbs.push_back(std::move(box));
        } else if (c.frame && !c.frame->panels.empty() && !c.frame->sections.empty()) {
            const std::size_t nSec = c.frame->sections.size();
            std::vector<V3> sMin(nSec, {1e30, 1e30, 1e30});
            std::vector<V3> sMax(nSec, {-1e30, -1e30, -1e30});
            std::vector<bool> sHas(nSec, false);

            auto expand = [&](std::size_t si, const V3& p) {
                sHas[si] = true;
                sMin[si].x = std::min(sMin[si].x, p.x); sMax[si].x = std::max(sMax[si].x, p.x);
                sMin[si].y = std::min(sMin[si].y, p.y); sMax[si].y = std::max(sMax[si].y, p.y);
                sMin[si].z = std::min(sMin[si].z, p.z); sMax[si].z = std::max(sMax[si].z, p.z);
                maxR = std::max(maxR, length(p - c.cgBody));
            };

            for (const auto& panel : c.frame->panels) {
                if (panel.section < 0 || static_cast<std::size_t>(panel.section) >= nSec) continue;
                const auto si = static_cast<std::size_t>(panel.section);
                if (e->damage && si < e->damage->sections().size() && e->damage->sections()[si].separated) continue;
                if (panel.surface) {
                    for (const auto& corner : panel.corners) expand(si, corner);
                } else {
                    expand(si, panel.centre - panel.half);
                    expand(si, panel.centre + panel.half);
                }
            }
            for (std::size_t si = 0; si < nSec; ++si) {
                if (!sHas[si]) continue;
                LocalObb obb;
                obb.sectionIndex = static_cast<int>(si);
                obb.sectionName = c.frame->sections[si].name;
                obb.centerFromCgBody = (sMin[si] + sMax[si]) * 0.5 - c.cgBody;
                obb.halfExtents = {
                    std::max(0.5 * (sMax[si].x - sMin[si].x), 0.12),
                    std::max(0.5 * (sMax[si].y - sMin[si].y), 0.12),
                    std::max(0.5 * (sMax[si].z - sMin[si].z), 0.10),
                };
                c.obbs.push_back(std::move(obb));
            }
        }
        if (c.obbs.empty()) {
            LocalObb ell;
            ell.sectionIndex = -1;
            ell.sectionName = "hull";
            ell.centerFromCgBody = {};
            ell.halfExtents = {std::max(0.5 * c.scale.lengthM, 0.25),
                               std::max(0.5 * c.scale.spanM, 0.25),
                               std::max(0.5 * c.scale.heightM, 0.20)};
            ell.ellipsoidFallback = true;
            maxR = length(ell.halfExtents);
            c.obbs.push_back(ell);
        }
        c.boundRadiusM = std::max(maxR + 0.30, 0.5);
    };

    // 0. Continuous swept 3-D aircraft-to-carrier collision (island superstructure, radar masts,
    //    stern transom ramp strikes, bow stem, flared hull sides, and catastrophic flight-deck impacts).
    //    Preserves 100% of normal gear-down landings, catapult launches, STOBAR ski-jump takeoffs & arrestments.
    if (hasCarriers) {
        const auto carrierList = carriers_->snapshot();
        for (Candidate& ca : cands) {
            Entry* e = ca.entry;
            if (!e || e->destruction.hullRetired || e->impactedHandled || (!ca.newlyCrashed && afterStates_[ca.slot].crashed)) continue;
            if (e->info.type.rfind("surface:", 0) == 0) continue;

            for (const effects::CarrierState& cs : carrierList) {
                if (e->destruction.hullRetired || e->impactedHandled || (!ca.newlyCrashed && afterStates_[ca.slot].crashed)) break;

                const V3 cPos1 = v3(cs.positionEcef);
                const V3 cVel = v3(cs.velocityEcefMs);
                const V3 cPos0 = cPos1 - cVel * dt;
                const V3 cOmegaShip = v3(cs.angularRateShipRadS);

                // O(1) broadphase sphere reject (~260 m carrier bounding radius + aircraft radius + step travel)
                const V3 d0 = ca.p0 - cPos0;
                const V3 d1 = ca.p1 - cPos1;
                const double carrierBoundR = std::hypot(0.5 * cs.geometry.lengthM, cs.geometry.flightDeckWidthM) + 60.0;
                double tEnter = 0.0, tExit = 0.0;
                if (!sweptSphereOverlap(d0, d1 - d0, carrierBoundR + ca.conservativeBoundRadiusM, tEnter, tExit)) {
                    continue;
                }

                ensureDetailed(ca);
                if (!sweptSphereOverlap(d0, d1 - d0, carrierBoundR + ca.boundRadiusM, tEnter, tExit)) {
                    continue;
                }

                const sim::VehicleState& st1 = afterStates_[ca.slot];
                const bool gearDown = (st1.gearPosition >= 0.5);
                const bool attitudeSafe = (st1.eulerRad[1] > -0.28 && std::abs(st1.eulerRad[0]) < 0.78);
                const double collapseSinkMs =
                    e->groundContactCache.bound ? std::max(e->groundContactCache.gearCollapseSinkMs, 6.0) : 9.5;

                // Build exact 3-D OBBs for this carrier class's island superstructure tiers (for 15-axis SAT!).
                std::array<effects::CarrierGeometry::CollisionBox, 4> islBoxes{};
                const std::size_t nIsl = cs.geometry.islandCollisionBoxes(islBoxes);

                const double travelM = length(d1 - d0) * (tExit - tEnter);
                const int nSamples = std::clamp(static_cast<int>(std::ceil(travelM / 0.45)) + 2, 4, 96);

                struct CarrierHit {
                    bool found = false;
                    bool fuselageOrCoreHit = false;
                    double toi = 0.0;
                    double maxPenM = 0.0;
                    std::uint8_t partKind = 0; // 0=deck, 1=island, 2=mast, 3=ramp/hull side
                    std::size_t obbIdx = 0;
                    V3 contactPointEcef{};
                    V3 contactShipLocal{};
                    V3 normalEcef{};
                    V3 carrierVelAtPtEcef{};
                    V3 posAc{};
                    double rotAc[9] = {};
                };

                auto evalCarrierAt = [&](double tau, CarrierHit& out) -> bool {
                    const V3 pA = ca.p0 + (ca.p1 - ca.p0) * tau;
                    const V3 vA = ca.v0 + (ca.v1 - ca.v0) * tau;
                    const V3 wA = ca.w0 + (ca.w1 - ca.w0) * tau;
                    const Quat qA = slerpQuat(ca.q0, ca.q1, tau);
                    double rotA[9];
                    quatToMat3(qA, rotA);

                    const V3 cPos = cPos0 + (cPos1 - cPos0) * tau;
                    const double* Rs = cs.rotationShipToEcef;

                    bool anyHit = false;
                    bool coreHit = false;
                    CarrierHit best{};
                    best.found = false;
                    best.maxPenM = -1.0;

                    for (std::size_t oi = 0; oi < ca.obbs.size(); ++oi) {
                        const LocalObb& lob = ca.obbs[oi];
                        const WorldObb wob = transformObb(lob, pA, rotA);
                        const bool isCore = (lob.sectionName == "nose" || lob.sectionName == "centre" || lob.sectionName == "hull");

                        // A. Exact 15-axis OBB-vs-OBB SAT against carrier island superstructure & radar masts!
                        for (std::size_t bi = 0; bi < nIsl; ++bi) {
                            const auto& ib = islBoxes[bi];
                            const double cLoc[3] = {0.5 * (ib.xMin + ib.xMax), 0.5 * (ib.yMin + ib.yMax), 0.5 * (ib.zMin + ib.zMax)};
                            double cOff[3] = {};
                            effects::carrier_math::mulMat3Vec(Rs, cLoc, cOff);
                            WorldObb islWob;
                            islWob.center = cPos + v3(cOff);
                            islWob.axes[0] = {Rs[0], Rs[3], Rs[6]};
                            islWob.axes[1] = {Rs[1], Rs[4], Rs[7]};
                            islWob.axes[2] = {Rs[2], Rs[5], Rs[8]};
                            islWob.half = {0.5 * (ib.xMax - ib.xMin), 0.5 * (ib.yMax - ib.yMin), 0.5 * (ib.zMax - ib.zMin)};
                            islWob.ellipsoidFallback = false;

                            const SatResult sat = obbOverlapSat(wob, islWob);
                            if (sat.overlap && sat.minPenetration > 0.02) {
                                const V3 ptA = clampPointToObb(wob, islWob.center);
                                const V3 ptB = clampPointToObb(islWob, ptA);
                                const V3 cp = (ptA + ptB) * 0.5;
                                const V3 relShip = mulMat3T(Rs, cp - cPos);
                                const V3 ptVelShip = cross(cOmegaShip, relShip);
                                const V3 cPtVel = cVel + mulMat3(Rs, ptVelShip);
                                const V3 acPtVel = vA + cross(wA, cp - pA);
                                const V3 islNormal = normalized(sat.normalBtoA);
                                const V3 vRelIsl = acPtVel - cPtVel;
                                const double relSpd = length(vRelIsl);
                                const double vClosingIsl = -dot(vRelIsl, islNormal);
                                // Ignore stationary jitter and actively separating post-rebound contacts
                                // unless deeply embedded inside the steel island superstructure.
                                if (relSpd < 2.0 || (vClosingIsl <= 0.10 && sat.minPenetration < 1.25)) continue;

                                anyHit = true;
                                if (isCore) coreHit = true;
                                if (!best.found || isCore || sat.minPenetration > best.maxPenM) {
                                    best.found = true;
                                    best.fuselageOrCoreHit = coreHit;
                                    best.toi = tau;
                                    best.maxPenM = sat.minPenetration;
                                    best.partKind = ib.partKind;
                                    best.obbIdx = oi;
                                    best.contactPointEcef = cp;
                                    best.contactShipLocal = relShip;
                                    best.normalEcef = islNormal;
                                    best.carrierVelAtPtEcef = cPtVel;
                                    best.posAc = pA;
                                    std::copy_n(rotA, 9, best.rotAc);
                                }
                            }
                        }

                        // B. Sample OBB center + 8 corners + 6 face centers + 12 edge midpoints (27 points)
                        //    against exact 3-D flared carrier hull, chamfered stern rounddown ramp & flight deck.
                        static constexpr double kSampleOffsets[27][3] = {
                            { 0,  0,  0},
                            {-1, -1, -1}, {-1, -1,  1}, {-1,  1, -1}, {-1,  1,  1},
                            { 1, -1, -1}, { 1, -1,  1}, { 1,  1, -1}, { 1,  1,  1},
                            {-1,  0,  0}, { 1,  0,  0}, { 0, -1,  0}, { 0,  1,  0}, { 0,  0, -1}, { 0,  0,  1},
                            {-1, -1,  0}, {-1,  1,  0}, { 1, -1,  0}, { 1,  1,  0},
                            {-1,  0, -1}, {-1,  0,  1}, { 1,  0, -1}, { 1,  0,  1},
                            { 0, -1, -1}, { 0, -1,  1}, { 0,  1, -1}, { 0,  1,  1}
                        };
                        for (int si = 0; si < 27; ++si) {
                            const V3 ptEcef = wob.center +
                                              wob.axes[0] * (kSampleOffsets[si][0] * wob.half.x) +
                                              wob.axes[1] * (kSampleOffsets[si][1] * wob.half.y) +
                                              wob.axes[2] * (kSampleOffsets[si][2] * wob.half.z);
                            const V3 ptLoc = mulMat3T(Rs, ptEcef - cPos);
                            double penM = 0.0;
                            double nLoc[3] = {};
                            std::uint8_t pk = 0u;
                            if (!cs.geometry.testSolidPoint(ptLoc.x, ptLoc.y, ptLoc.z, penM, nLoc, pk)) continue;
                            if (pk == 1u || pk == 2u) continue; // Already tested with exact 15-axis OBB SAT above.

                            const V3 nEcef = normalized(mulMat3(Rs, v3(nLoc)));
                            const V3 cPtVel = cVel + mulMat3(Rs, cross(cOmegaShip, ptLoc));
                            const V3 acPtVel = vA + cross(wA, ptEcef - pA);
                            const V3 vRel = acPtVel - cPtVel;
                            const double relSpd = length(vRel);
                            const double vClosing = -dot(vRel, nEcef);

                            if (pk == 0u) {
                                // Flight deck top surface: strictly preserve normal gear-down landings, catapult launches & STOBAR!
                                const bool normalGearOps =
                                    gearDown && attitudeSafe && vClosing <= collapseSinkMs && penM < 0.45;
                                if (normalGearOps) continue;
                                // Let WorldGroundContact's fine extremity probes handle gentle gear-down tail/wingtip rubs.
                                if (gearDown && !isCore && vClosing <= 5.5 && penM < 0.55) continue;
                                // Require actual impact closure or scraping motion (ignore stationary spawn jitter).
                                if (penM < 0.03 || (vClosing <= 1.2 && relSpd < 8.0)) continue;
                            } else {
                                // Stern transom ramp strike, bow stem, or hull side wall (pk == 3).
                                if (penM < 0.025 || (vClosing <= 0.6 && relSpd < 2.0)) continue;
                            }

                            anyHit = true;
                            if (isCore) coreHit = true;
                            if (!best.found || (isCore && !best.fuselageOrCoreHit) ||
                                (pk == 3u && best.partKind == 0u && !best.fuselageOrCoreHit) || penM > best.maxPenM) {
                                best.found = true;
                                best.fuselageOrCoreHit = coreHit;
                                best.toi = tau;
                                best.maxPenM = penM;
                                best.partKind = pk;
                                best.obbIdx = oi;
                                best.contactPointEcef = ptEcef;
                                best.contactShipLocal = ptLoc;
                                best.normalEcef = nEcef;
                                best.carrierVelAtPtEcef = cPtVel;
                                best.posAc = pA;
                                std::copy_n(rotA, 9, best.rotAc);
                            }
                        }
                    }

                    if (anyHit) {
                        best.fuselageOrCoreHit = coreHit;
                        out = best;
                    }
                    return anyHit;
                };

                CarrierHit hit;
                double prevTau = tEnter;
                for (int si = 0; si <= nSamples; ++si) {
                    const double tau = tEnter + (tExit - tEnter) * (static_cast<double>(si) / static_cast<double>(nSamples));
                    CarrierHit sampleHit;
                    if (evalCarrierAt(tau, sampleHit)) {
                        if (si == 0) {
                            hit = sampleHit;
                        } else {
                            // 5-iteration bisection refines exact TOI within < 1 cm.
                            double lo = prevTau, hi = tau;
                            hit = sampleHit;
                            for (int bi = 0; bi < 5; ++bi) {
                                const double mid = 0.5 * (lo + hi);
                                CarrierHit midHit;
                                if (evalCarrierAt(mid, midHit)) {
                                    hit = midHit;
                                    hi = mid;
                                } else {
                                    lo = mid;
                                }
                            }
                        }
                        break;
                    }
                    prevTau = tau;
                }

                if (!hit.found) continue;

                const LocalObb& hitObb = ca.obbs[hit.obbIdx];
                const V3 vA = ca.v0 + (ca.v1 - ca.v0) * hit.toi;
                const V3 wA = ca.w0 + (ca.w1 - ca.w0) * hit.toi;
                const V3 armEcef = hit.contactPointEcef - hit.posAc;
                const V3 acPtVel = vA + cross(wA, armEcef);
                const V3 vRel = acPtVel - hit.carrierVelAtPtEcef;
                const double relSpd = length(vRel);
                const double signedClosingMs = -dot(vRel, hit.normalEcef);
                const double closingMs = std::max(0.0, signedClosingMs);

                // Solve exact 3-D Newton-Euler rigid-body contact impulse against the 100,000-tonne steel carrier.
                ms::damage::ContactBody acBody;
                acBody.massKg = std::max(ca.massKg, 0.5);
                acBody.velocity = vA;
                acBody.angularVelocity = wA;
                acBody.arm = armEcef;
                for (int r = 0; r < 3; ++r) {
                    for (int col = r; col < 3; ++col) {
                        double val = 0.0;
                        for (int ii = 0; ii < 3; ++ii) {
                            for (int jj = 0; jj < 3; ++jj) {
                                val += hit.rotAc[3 * r + ii] * ca.inertiaBody[3 * ii + jj] * hit.rotAc[3 * col + jj];
                            }
                        }
                        acBody.inertia[3 * r + col] = acBody.inertia[3 * col + r] = val;
                    }
                }
                ms::damage::ContactBody shipBody;
                shipBody.massKg = std::max(cs.displacementTonnes * 1000.0, 6.5e7);
                shipBody.velocity = hit.carrierVelAtPtEcef;
                shipBody.angularVelocity = {};
                shipBody.arm = {};
                shipBody.inertia[0] = shipBody.massKg * 2500.0;
                shipBody.inertia[4] = shipBody.massKg * 6000.0;
                shipBody.inertia[8] = shipBody.massKg * 6000.0;

                const double steelRestitution = std::clamp(0.16 - 0.002 * closingMs, 0.06, 0.16);
                const double vTanMs = std::sqrt(std::max(0.0, relSpd * relSpd - closingMs * closingMs));
                // High-speed (> 35 m/s) aluminum airframe intrusion into HY-100 steel island/sponson/ramp
                // bulkheads ploughs/gouges chordwise rather than sliding cleanly with dry Coulomb friction.
                const double snagBoost =
                    (hit.partKind != 0u && vTanMs > 35.0 && hit.maxPenM > 0.03)
                        ? std::min(1.5, 0.030 * (vTanMs - 35.0) * std::min(1.0, hit.maxPenM / 0.10))
                        : 0.0;
                const double steelFriction = ((environment_.precipitation > 0.25) ? 0.28 : 0.45) + snagBoost;
                const auto rbOut = ms::damage::solveRigidBodyCollision(
                    acBody, shipBody, hit.normalEcef, steelRestitution, steelFriction);

                // Never escalate an actively separating post-rebound contact into wing shear or a deck crash
                // unless the aircraft core is already deeply embedded inside the steel ship structure.
                if ((signedClosingMs <= 0.10 || !rbOut.approaching) &&
                    (!hit.fuselageOrCoreHit || hit.maxPenM < 0.85)) {
                    continue;
                }

                const V3 impBody = rbOut.valid ? mulMat3T(hit.rotAc, rbOut.impulseA) : V3{};
                const V3 armBody = mulMat3T(hit.rotAc, armEcef);
                const V3 contactOriginBody = armBody + ca.cgBody;
                const double shearRatio =
                    (ca.frame && rbOut.valid)
                        ? sectionCollisionShearRatio(*ca.frame, e->damage.get(), hitObb.sectionIndex,
                                                     contactOriginBody, impBody)
                        : 0.0;

                const bool isOutboard = (hitObb.sectionName == "left wing" || hitObb.sectionName == "right wing" ||
                                         hitObb.sectionName == "tail");

                // Regime 1: Exact graded low-to-moderate energy physical bump / glancing metallic scrape against
                //           carrier island, mast, deck edge, stern rounddown, or shallow deck extremity rub.
                //           Low-speed (< 45 m/s) / sub-yield brushes crush outer skin/fairings and rebound
                //           elastically-plastically with sparks & localized damage rather than snapping the main spar!
                const bool lowEnergyIslandBump =
                    (hit.partKind == 1u || hit.partKind == 2u) &&
                    ((!hit.fuselageOrCoreHit && ((closingMs < 5.0 && relSpd < 45.0) || (closingMs < 8.5 && shearRatio < 1.0))) ||
                     (hit.fuselageOrCoreHit && closingMs < 5.0 && relSpd < 18.0));
                const bool lowEnergyHullRampBump =
                    (hit.partKind == 3u) &&
                    ((!hit.fuselageOrCoreHit && ((closingMs < 4.5 && relSpd < 45.0) || (closingMs < 7.0 && shearRatio < 1.0))) ||
                     (hit.fuselageOrCoreHit && closingMs < 4.0 && relSpd < 16.0));
                const bool shallowDeckExtremityScrape =
                    (hit.partKind == 0u) && !hit.fuselageOrCoreHit && closingMs < 6.0 && hit.maxPenM < 0.65 &&
                    ((closingMs < 4.0 && relSpd < 45.0) || shearRatio < 1.0);

                if (rbOut.valid && rbOut.approaching &&
                    (lowEnergyIslandBump || lowEnergyHullRampBump || shallowDeckExtremityScrape)) {
                    const V3 angImpBody = cross(armBody, impBody);
                    const double jArr[3] = {impBody.x, impBody.y, impBody.z};
                    const double lArr[3] = {angImpBody.x, angImpBody.y, angImpBody.z};
                    pool_->vehicle(ca.slot).applyImpulse(jArr, lArr);
                    pool_->refreshState(ca.slot);
                    afterStates_[ca.slot] = pool_->states()[ca.slot];

                    const bool emitFx = (simTime_ - e->lastCarrierBumpTimeS) >= 0.06;
                    if (emitFx) {
                        e->lastCarrierBumpTimeS = simTime_;
                        const double energyJ = std::max(rbOut.dissipatedJ, 0.5 * ca.massKg * closingMs * closingMs * 0.25);
                        if (ensureDamage(*e)) {
                            const int hitPanel = closestPanelInSection(e->damage->airframe(), hitObb.sectionIndex, contactOriginBody);
                            if (hitPanel >= 0) {
                                ms::damage::Impact bumpImp;
                                ms::damage::Impact::PanelHits ph;
                                ph.panel = hitPanel;
                                ph.hits = 1;
                                ph.perforations = (energyJ > 15000.0) ? 1 : 0;
                                ph.holeAreaM2 = std::clamp(energyJ / 4.5e6, 0.004, 0.35);
                                ph.impulsePas = std::min(length(impBody) / std::max(e->damage->airframe().panels[static_cast<std::size_t>(hitPanel)].areaM2, 0.25),
                                                         ms::damage::tearImpulse(e->damage->airframe().skinThicknessM(hitObb.sectionIndex)) * 0.65);
                                bumpImp.panels.push_back(ph);
                                (void)e->damage->apply(bumpImp, ca.pressurePa, e->damageRng);
                            }
                        }
                        const double dmgInc = std::clamp(energyJ / 6.0e5, 0.03, 0.28);
                        const int secSlot = sectionSlotOfName(hitObb.sectionName);
                        if (secSlot >= 0 && secSlot < 5) {
                            if (e->destruction.sectionCount < 5) e->destruction.sectionCount = 5;
                            e->destruction.sectionDamage[static_cast<std::size_t>(secSlot)] =
                                std::min(0.72, e->destruction.sectionDamage[static_cast<std::size_t>(secSlot)] + dmgInc);
                        }
                        if (e->destruction.tier < ms::damage::DestructionTier::Damaged) {
                            e->destruction.tier = ms::damage::DestructionTier::Damaged;
                            e->destruction.grade = std::max(e->destruction.grade, ms::damage::DamageGrade::LightPerforation);
                        }
                        e->destruction.overallDamage = std::min(0.55, std::max(e->destruction.overallDamage, 0.04) + dmgInc * 0.55);

                        const double powerW = std::max(energyJ / std::max(dt, 0.01), 4500.0);
                        ScrapeSparkSpawn sp;
                        sp.ownerVehicleId = e->info.id;
                        sp.positionEcef[0] = hit.contactPointEcef.x;
                        sp.positionEcef[1] = hit.contactPointEcef.y;
                        sp.positionEcef[2] = hit.contactPointEcef.z;
                        sp.velocityEcef[0] = vA.x; sp.velocityEcef[1] = vA.y; sp.velocityEcef[2] = vA.z;
                        sp.normalEcef[0] = hit.normalEcef.x; sp.normalEcef[1] = hit.normalEcef.y; sp.normalEcef[2] = hit.normalEcef.z;
                        sp.frictionPowerW = powerW;
                        sp.tangentSpeedMs = std::max(relSpd, 8.0);
                        sp.sizeScale = ca.scale.sizeScale;
                        sp.wetSurface = (environment_.precipitation > 0.25);
                        sp.spawnMetalFlakes = (energyJ > 25000.0);
                        debrisField_.spawnScrapeSparks(sp, debrisRng_);

                        ipc::CombatVfxEventWireV1 spEv{};
                        spEv.positionEcef[0] = hit.contactPointEcef.x;
                        spEv.positionEcef[1] = hit.contactPointEcef.y;
                        spEv.positionEcef[2] = hit.contactPointEcef.z;
                        spEv.velocityEcef[0] = vA.x; spEv.velocityEcef[1] = vA.y; spEv.velocityEcef[2] = vA.z;
                        spEv.dirEcef[0] = static_cast<float>(hit.normalEcef.x);
                        spEv.dirEcef[1] = static_cast<float>(hit.normalEcef.y);
                        spEv.dirEcef[2] = static_cast<float>(hit.normalEcef.z);
                        spEv.magnitude = static_cast<float>(powerW);
                        spEv.param = static_cast<float>(relSpd);
                        spEv.sourceVehicleId = e->info.id;
                        spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                        spEv.flags = (environment_.precipitation > 0.25) ? ipc::kScrapeFlagWetQuench : ipc::kScrapeFlagMidairCollision;
                        pushCombatVfxEvent(spEv);

                        LOG_INFO("session") << e->info.name << ": physical bump/scrape against carrier " << cs.name
                                            << " (" << hitObb.sectionName << ", closing=" << closingMs
                                            << " m/s, rel=" << relSpd << " m/s, dE=" << energyJ << " J)";
                    }
                    continue;
                }

                // Regime 2: High-speed glancing outboard wingtip/tail clip against island, mast, or deck/ramp edge ->
                //           spar exceeds root bending strength, shears cleanly off & surviving parent airframe kicks!
                if ((hit.partKind == 1u || hit.partKind == 2u || hit.partKind == 3u) && isOutboard && !hit.fuselageOrCoreHit &&
                    hit.maxPenM < 1.85 && hitObb.sectionIndex >= 0 && (shearRatio >= 1.0 || closingMs >= 8.5) && ensureDamage(*e)) {
                    const auto secIdx = static_cast<std::size_t>(hitObb.sectionIndex);
                    if (secIdx < e->damage->sections().size() && !e->damage->sections()[secIdx].separated) {
                        const int hitPanel = closestPanelInSection(e->damage->airframe(), hitObb.sectionIndex, contactOriginBody);
                        if (hitPanel >= 0) {
                            ms::damage::Impact clipImp;
                            ms::damage::Impact::PanelHits ph;
                            ph.panel = hitPanel;
                            ph.hits = 4;
                            ph.perforations = 4;
                            ph.holeAreaM2 = std::clamp(0.5 * ca.massKg * relSpd * relSpd / 4.0e7, 0.08, 0.75);
                            ph.impulsePas = ms::damage::tearImpulse(e->damage->airframe().skinThicknessM(hitObb.sectionIndex)) * 1.6;
                            clipImp.panels.push_back(ph);
                            (void)e->damage->apply(clipImp, ca.pressurePa, e->damageRng);
                        }
                        if (e->damage->separate(hitObb.sectionIndex)) {
                            const double secMassKg = std::max(e->damage->airframe().sections[secIdx].massKg, 50.0);
                            const V3 rawImpBody = (rbOut.valid && length(impBody) > 1.0)
                                                      ? impBody
                                                      : mulMat3T(hit.rotAc, hit.normalEcef * (secMassKg * std::max(closingMs, relSpd * 0.45)));
                            const double parentFrac = (shearRatio > 1.0) ? std::clamp(1.2 / shearRatio, 0.16, 0.55) : 0.25;
                            const V3 wingImpBody = rawImpBody * (1.0 - parentFrac);
                            const V3 parentImpBody = rawImpBody * parentFrac;
                            sim::VehicleState asToi = st1;
                            asToi.positionEcef[0] = hit.posAc.x;
                            asToi.positionEcef[1] = hit.posAc.y;
                            asToi.positionEcef[2] = hit.posAc.z;
                            std::copy_n(hit.rotAc, 9, asToi.rotationBodyToEcef);
                            Thrown thrown;
                            thrown.impulseBody[0] = wingImpBody.x;
                            thrown.impulseBody[1] = wingImpBody.y;
                            thrown.impulseBody[2] = wingImpBody.z;
                            thrown.sharedCgFromOriginBodyM = ca.cgBody;
                            separatedAt(*e, hitObb.sectionIndex, &asToi, &thrown, nullptr, false);

                            // Transfer structural-fuse root-shear yaw/roll impulse into surviving parent airframe.
                            const V3 parentAngBody = cross(armBody, parentImpBody);
                            const double pImp[3] = {parentImpBody.x, parentImpBody.y, parentImpBody.z};
                            const double pAng[3] = {parentAngBody.x, parentAngBody.y, parentAngBody.z};
                            pool_->vehicle(ca.slot).applyImpulse(pImp, pAng);
                            pool_->refreshState(ca.slot);
                            afterStates_[ca.slot] = pool_->states()[ca.slot];

                            const int secSlot = sectionSlotOfName(hitObb.sectionName);
                            if (secSlot >= 0 && secSlot < 5) {
                                if (e->destruction.sectionCount < 5) e->destruction.sectionCount = 5;
                                e->destruction.sectionDamage[static_cast<std::size_t>(secSlot)] = 1.0;
                            }
                            e->destruction.tier = std::max(e->destruction.tier, ms::damage::DestructionTier::StructuralBreakup);
                            e->destruction.grade = std::max(e->destruction.grade, ms::damage::DamageGrade::StructuralBreakup);
                            e->destruction.overallDamage = std::max(e->destruction.overallDamage, 0.48);

                            ScrapeSparkSpawn sp;
                            sp.ownerVehicleId = e->info.id;
                            sp.positionEcef[0] = hit.contactPointEcef.x;
                            sp.positionEcef[1] = hit.contactPointEcef.y;
                            sp.positionEcef[2] = hit.contactPointEcef.z;
                            sp.velocityEcef[0] = vA.x; sp.velocityEcef[1] = vA.y; sp.velocityEcef[2] = vA.z;
                            sp.normalEcef[0] = hit.normalEcef.x; sp.normalEcef[1] = hit.normalEcef.y; sp.normalEcef[2] = hit.normalEcef.z;
                            sp.frictionPowerW = std::max(0.5 * secMassKg * relSpd * relSpd / std::max(dt, 0.01), 1.0e5);
                            sp.tangentSpeedMs = std::max(relSpd, 25.0);
                            sp.sizeScale = ca.scale.sizeScale;
                            sp.wetSurface = (environment_.precipitation > 0.25);
                            sp.spawnMetalFlakes = true;
                            debrisField_.spawnScrapeSparks(sp, debrisRng_);

                            ipc::CombatVfxEventWireV1 spEv{};
                            spEv.positionEcef[0] = hit.contactPointEcef.x;
                            spEv.positionEcef[1] = hit.contactPointEcef.y;
                            spEv.positionEcef[2] = hit.contactPointEcef.z;
                            spEv.velocityEcef[0] = vA.x; spEv.velocityEcef[1] = vA.y; spEv.velocityEcef[2] = vA.z;
                            spEv.dirEcef[0] = static_cast<float>(hit.normalEcef.x);
                            spEv.dirEcef[1] = static_cast<float>(hit.normalEcef.y);
                            spEv.dirEcef[2] = static_cast<float>(hit.normalEcef.z);
                            spEv.magnitude = static_cast<float>(std::max(0.5 * secMassKg * relSpd * relSpd, 10000.0));
                            spEv.param = static_cast<float>(relSpd);
                            spEv.sourceVehicleId = e->info.id;
                            spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                            spEv.flags = ipc::kScrapeFlagMidairCollision;
                            pushCombatVfxEvent(spEv);

                            LOG_INFO("session") << e->info.name << ": clipped carrier " << cs.name
                                                << " structure (" << hitObb.sectionName
                                                << " sheared at " << relSpd << " m/s)";
                            continue;
                        }
                    }
                }

                // Regime 3: High-energy impact with carrier flight deck, island, stern ramp, or hull side!
                // Place aircraft cleanly on the struck steel surface at TOI, arrest flight model, and invoke impacted().
                sim::VehicleState preState = stepStates_[ca.slot];
                preState.positionEcef[0] = hit.posAc.x;
                preState.positionEcef[1] = hit.posAc.y;
                preState.positionEcef[2] = hit.posAc.z;
                std::copy_n(hit.rotAc, 9, preState.rotationBodyToEcef);
                double pLat = 0.0, pLon = 0.0, pAlt = 0.0;
                ms::damage::geodetic(hit.posAc, pLat, pLon, pAlt);
                preState.latitudeRad = pLat;
                preState.longitudeRad = pLon;
                preState.altitudeMslM = pAlt;
                const double sLat = std::sin(pLat), cLat = std::cos(pLat);
                const double sLon = std::sin(pLon), cLon = std::cos(pLon);
                const V3 north{-sLat * cLon, -sLat * sLon, cLat};
                const V3 east{-sLon, cLon, 0.0};
                const V3 down{-cLat * cLon, -cLat * sLon, -sLat};
                preState.velocityNedMs[0] = dot(vA, north);
                preState.velocityNedMs[1] = dot(vA, east);
                preState.velocityNedMs[2] = dot(vA, down);
                const V3 vBody = mulMat3T(hit.rotAc, vA);
                preState.velocityBodyMs[0] = vBody.x;
                preState.velocityBodyMs[1] = vBody.y;
                preState.velocityBodyMs[2] = vBody.z;
                preState.airspeedTrueMs = length(vA);

                auto& model = pool_->vehicle(ca.slot);
                if (auto* contactSrc = dynamic_cast<sim::TerrainContactLoadSourceV1*>(&model)) {
                    contactSrc->arrestOnTerrainV1();
                    pool_->refreshState(ca.slot);
                    afterStates_[ca.slot] = pool_->states()[ca.slot];
                }
                sim::VehicleState& postImpact = afterStates_[ca.slot];
                postImpact.crashed = true;
                postImpact.onGround = true;
                const V3 surfPos = hit.posAc + hit.normalEcef * std::clamp(hit.maxPenM, 0.0, 2.5);
                postImpact.positionEcef[0] = surfPos.x;
                postImpact.positionEcef[1] = surfPos.y;
                postImpact.positionEcef[2] = surfPos.z;
                ms::damage::geodetic(surfPos, postImpact.latitudeRad, postImpact.longitudeRad, postImpact.altitudeMslM);
                std::copy_n(hit.rotAc, 9, postImpact.rotationBodyToEcef);
                postImpact.eulerRad[0] = preState.eulerRad[0];
                postImpact.eulerRad[1] = preState.eulerRad[1];
                postImpact.eulerRad[2] = preState.eulerRad[2];

                const double zDeckAtHit = -cs.geometry.deckSurfaceHeightLocalM(hit.contactShipLocal.x, hit.contactShipLocal.y);
                const V3 vRelShip = mulMat3T(cs.rotationShipToEcef, vRel);
                const bool deckHit = (hit.partKind == 0u);
                const bool deckLevelIslandHit =
                    (hit.partKind == 1u) && (hit.contactShipLocal.z >= zDeckAtHit - 14.5) &&
                    cs.geometry.isPointOnDeck(hit.contactShipLocal.x, hit.contactShipLocal.y);
                const bool rampCarryOntoDeck =
                    (hit.partKind == 3u) && (hit.contactShipLocal.z <= zDeckAtHit + 3.8) &&
                    (hit.contactShipLocal.x <= -0.5 * cs.geometry.lengthM + 6.0) && (vRelShip.x > 5.0);

                CarrierImpactOverride ov{};
                ov.carrierId = cs.id;
                ov.partKind = hit.partKind;
                ov.contactEcef[0] = hit.contactPointEcef.x;
                ov.contactEcef[1] = hit.contactPointEcef.y;
                ov.contactEcef[2] = hit.contactPointEcef.z;
                ov.surfaceVelocityEcef[0] = hit.carrierVelAtPtEcef.x;
                ov.surfaceVelocityEcef[1] = hit.carrierVelAtPtEcef.y;
                ov.surfaceVelocityEcef[2] = hit.carrierVelAtPtEcef.z;
                ov.normalEcef[0] = hit.normalEcef.x;
                ov.normalEcef[1] = hit.normalEcef.y;
                ov.normalEcef[2] = hit.normalEcef.z;
                ov.onCarrierDeck = deckHit || deckLevelIslandHit || rampCarryOntoDeck;

                impacted(*e, preState, postImpact, &ov);

                if (e->destruction.hullRetired) {
                    // Catastrophic carrier impact (island / ramp strike / high-energy dive): seize engines & mark crew lost.
                    for (int eng = 0; eng < std::max(postImpact.engineCount, 1); ++eng) {
                        model.seizeEngine(eng);
                    }
                    if (!e->crewLost) {
                        e->crewLost = true;
                        engage(engagementEvent(*e, ipc::EngagementKind::CrewLost, "crew"));
                    }
                }
                const char* partLabel = (hit.partKind == 0u) ? "flight_deck"
                                      : (hit.partKind == 1u ? "island_superstructure"
                                                            : (hit.partKind == 2u ? "radar_mast" : "hull_ramp"));
                LOG_INFO("session") << e->info.name << ": carrier collision with " << cs.name << " (" << partLabel
                                    << ", rel=" << relSpd << " m/s, closing=" << closingMs << " m/s, tier="
                                    << static_cast<int>(e->destruction.tier) << ")";
                break;
            }
        }
    }

    if (cands.size() < 2) return;

    // 1. Continuous swept bounding-sphere broadphase + 15-axis OBB SAT narrowphase across all pairs.
    for (std::size_t ia = 0; ia < cands.size(); ++ia) {
        for (std::size_t ib = ia + 1; ib < cands.size(); ++ib) {
            Candidate& ca = cands[ia];
            Candidate& cb = cands[ib];
            if (ca.newlyCrashed || cb.newlyCrashed) continue;
            if (ca.entry->destruction.hullRetired || cb.entry->destruction.hullRetired) continue;

            const auto pairKey = std::make_pair(std::min(ca.entry->info.id, cb.entry->info.id),
                                                std::max(ca.entry->info.id, cb.entry->info.id));
            if (const auto cdIt = midairPairCooldownUntilS_.find(pairKey);
                cdIt != midairPairCooldownUntilS_.end() && simTime_ < cdIt->second) {
                continue;
            }

            // Guard against spurious contacts between two parked/co-located test spawns with zero relative motion.
            const V3 avgVRel = ((ca.v0 + ca.v1) - (cb.v0 + cb.v1)) * 0.5;
            const double approxRelSpeed = length(avgVRel);
            if (!(approxRelSpeed > 1.0)) continue;
            if (afterStates_[ca.slot].onGround && afterStates_[cb.slot].onGround && approxRelSpeed < 2.0) continue;

            const V3 d0 = ca.p0 - cb.p0;
            const V3 d1 = ca.p1 - cb.p1;
            const V3 deltaD = d1 - d0;
            double tEnter = 0.0, tExit = 0.0;
            if (!sweptSphereOverlap(d0, deltaD, ca.conservativeBoundRadiusM + cb.conservativeBoundRadiusM, tEnter, tExit)) continue;

            ensureDetailed(ca);
            ensureDetailed(cb);
            if (!sweptSphereOverlap(d0, deltaD, ca.boundRadiusM + cb.boundRadiusM, tEnter, tExit)) continue;

            // Narrowphase sweep over [tEnter, tExit] with spacing <= 0.35 m so thin wings cannot tunnel at 700+ m/s.
            const double travelM = length(deltaD) * (tExit - tEnter);
            const int nSamples = std::clamp(static_cast<int>(std::ceil(travelM / 0.35)) + 2, 4, 128);

            struct HitDetail {
                bool found = false;
                double toi = 0.0;
                std::size_t obbIdxA = 0;
                std::size_t obbIdxB = 0;
                V3 contactPointEcef{};
                V3 normalBtoA{};
                V3 posA{}, posB{};
                double rotA[9] = {}, rotB[9] = {};
            };

            auto evalAt = [&](double tau, HitDetail& out) -> bool {
                const V3 pA = ca.p0 + (ca.p1 - ca.p0) * tau;
                const V3 pB = cb.p0 + (cb.p1 - cb.p0) * tau;
                double rA[9], rB[9];
                quatToMat3(slerpQuat(ca.q0, ca.q1, tau), rA);
                quatToMat3(slerpQuat(cb.q0, cb.q1, tau), rB);

                bool hitAny = false;
                double bestScore = -1.0;
                for (std::size_t oa = 0; oa < ca.obbs.size(); ++oa) {
                    const WorldObb wA = transformObb(ca.obbs[oa], pA, rA);
                    for (std::size_t ob = 0; ob < cb.obbs.size(); ++ob) {
                        const WorldObb wB = transformObb(cb.obbs[ob], pB, rB);
                        const SatResult sat = obbOverlapSat(wA, wB);
                        if (!sat.overlap) continue;
                        // Prefer core/heavier overlap if multiple sections simultaneously touch at the same epoch.
                        const double score = sat.minPenetration +
                                             (isCoreSectionName(ca.obbs[oa].sectionName) ? 0.5 : 0.0) +
                                             (isCoreSectionName(cb.obbs[ob].sectionName) ? 0.5 : 0.0);
                        if (!hitAny || score > bestScore) {
                            hitAny = true;
                            bestScore = score;
                            out.found = true;
                            out.toi = tau;
                            out.obbIdxA = oa;
                            out.obbIdxB = ob;
                            out.contactPointEcef = obbOverlapMidpoint(wA, wB);
                            out.normalBtoA = sat.normalBtoA;
                            out.posA = pA;
                            out.posB = pB;
                            std::copy_n(rA, 9, out.rotA);
                            std::copy_n(rB, 9, out.rotB);
                        }
                    }
                }
                return hitAny;
            };

            HitDetail hit;
            double prevTau = tEnter;
            for (int k = 0; k <= nSamples; ++k) {
                const double tau = tEnter + (tExit - tEnter) * (static_cast<double>(k) / static_cast<double>(nSamples));
                HitDetail probe;
                if (evalAt(tau, probe)) {
                    // Binary search [prevTau, tau] for earliest millisecond-accurate TOI.
                    double lo = prevTau, hi = tau;
                    hit = probe;
                    if (k > 0) {
                        for (int it = 0; it < 8; ++it) {
                            const double mid = 0.5 * (lo + hi);
                            HitDetail midProbe;
                            if (evalAt(mid, midProbe)) {
                                hi = mid;
                                hit = midProbe;
                            } else {
                                lo = mid;
                            }
                        }
                    }
                    break;
                }
                prevTau = tau;
            }
            if (!hit.found) continue;

            // Interpolate velocities at TOI and verify closing contact normal.
            const V3 vA = ca.v0 + (ca.v1 - ca.v0) * hit.toi;
            const V3 vB = cb.v0 + (cb.v1 - cb.v0) * hit.toi;
            const V3 wA = ca.w0 + (ca.w1 - ca.w0) * hit.toi;
            const V3 wB = cb.w0 + (cb.w1 - cb.w0) * hit.toi;
            const V3 armA = hit.contactPointEcef - hit.posA;
            const V3 armB = hit.contactPointEcef - hit.posB;
            const V3 vPtA = vA + cross(wA, armA);
            const V3 vPtB = vB + cross(wB, armB);
            const V3 vRelPt = vPtA - vPtB;
            const double relPtSpeed = length(vRelPt);
            if (!(relPtSpeed > 1.0)) continue;

            V3 normal = normalized(hit.normalBtoA);
            const double closingAlongNormal = -dot(vRelPt, normal);
            if (closingAlongNormal < -0.5) {
                // Contact points are strictly separating along the SAT axis: never invert into a phantom collision.
                continue;
            }
            // Only when genuine thin-airfoil grazing occurs while CGs are still converging toward each other,
            // align a shallow SAT Z-face with the true leading-edge approach axis (-vRelPt).
            if (closingAlongNormal < 0.20 * relPtSpeed) {
                if (dot(vA - vB, hit.posA - hit.posB) >= 0.0) continue;
                normal = normalized(vRelPt * (-1.0));
            }

            // 2. Build 3-D ContactBody with full ECEF inertia tensors R * I_body * R^T and solve rigid collision impulse.
            auto makeContactBody = [](const Candidate& c, const V3& vel, const V3& angVel, const V3& arm, const double R[9]) {
                ms::damage::ContactBody body;
                body.massKg = c.massKg;
                body.velocity = vel;
                body.angularVelocity = angVel;
                body.arm = arm;
                for (int r = 0; r < 3; ++r) {
                    for (int col = r; col < 3; ++col) {
                        double val = 0.0;
                        for (int i = 0; i < 3; ++i) {
                            for (int j = 0; j < 3; ++j) {
                                val += R[3 * r + i] * c.inertiaBody[3 * i + j] * R[3 * col + j];
                            }
                        }
                        body.inertia[3 * r + col] = body.inertia[3 * col + r] = val;
                    }
                }
                return body;
            };

            const auto bodyA = makeContactBody(ca, vA, wA, armA, hit.rotA);
            const auto bodyB = makeContactBody(cb, vB, wB, armB, hit.rotB);
            const double closingApprox = std::max(0.0, -dot(vRelPt, normal));
            // Real crumpled aluminum airframe restitution e in [0.05, 0.20] decreasing with closing speed.
            const double restitution = std::clamp(0.18 - 0.0004 * closingApprox, 0.05, 0.18);
            constexpr double kAirframeFriction = 0.35;

            const auto outcome = ms::damage::solveRigidBodyCollision(bodyA, bodyB, normal, restitution, kAirframeFriction);
            if (!outcome.valid || !outcome.approaching || outcome.closingMs < 0.5) continue;

            // 3. Classify section shear vs catastrophic structural breakup on each aircraft.
            const LocalObb& obbA = ca.obbs[hit.obbIdxA];
            const LocalObb& obbB = cb.obbs[hit.obbIdxB];
            const V3 contactOriginBodyA = mulMat3T(hit.rotA, armA) + ca.cgBody;
            const V3 contactOriginBodyB = mulMat3T(hit.rotB, armB) + cb.cgBody;
            const V3 fullImpulseBodyA = mulMat3T(hit.rotA, outcome.impulseA);
            const V3 fullImpulseBodyB = mulMat3T(hit.rotB, outcome.impulseB);

            const double shearRatioA = ca.frame
                                           ? sectionCollisionShearRatio(*ca.frame, ca.entry->damage.get(), obbA.sectionIndex,
                                                                        contactOriginBodyA, fullImpulseBodyA)
                                           : 0.0;
            const double shearRatioB = cb.frame
                                           ? sectionCollisionShearRatio(*cb.frame, cb.entry->damage.get(), obbB.sectionIndex,
                                                                        contactOriginBodyB, fullImpulseBodyB)
                                           : 0.0;

            const double specEnergyA = outcome.dissipatedJ / std::max(ca.massKg, 0.5);
            const double specEnergyB = outcome.dissipatedJ / std::max(cb.massKg, 0.5);
            const bool coreA = isCoreSectionName(obbA.sectionName);
            const bool coreB = isCoreSectionName(obbB.sectionName);

            const bool catastrophicA =
                (coreA && (outcome.closingMs >= 45.0 || specEnergyA >= 800.0)) || (specEnergyA >= 18000.0 && !((shearRatioA >= 1.0) && !coreA));
            const bool catastrophicB =
                (coreB && (outcome.closingMs >= 45.0 || specEnergyB >= 800.0)) || (specEnergyB >= 18000.0 && !((shearRatioB >= 1.0) && !coreB));

            const auto canDetachSection = [](const Candidate& c, const LocalObb& obb) {
                if (obb.sectionIndex < 0 || !c.frame) return false;
                if (c.entry->damage) {
                    const auto si = static_cast<std::size_t>(obb.sectionIndex);
                    if (si >= c.entry->damage->sections().size() || c.entry->damage->sections()[si].separated) return false;
                }
                return true;
            };
            const bool willShearA = !catastrophicA && (shearRatioA >= 1.0) && canDetachSection(ca, obbA);
            const bool willShearB = !catastrophicB && (shearRatioB >= 1.0) && canDetachSection(cb, obbB);

            // Structural fuse coupling with EXACT Newtonian linear momentum conservation across all regimes:
            //   J_A_parent + J_A_wing + J_B_parent + J_B_wing === 0!
            // - Symmetric shear / non-shear: parent hulls receive equal & opposite parentAlpha * J, detached
            //   wing chunks receive equal & opposite (1 - parentAlpha) * J.
            // - Asymmetric shear (only one wing snaps off): shearing hull absorbs alpha * J, its detached wing
            //   carries away fragAlpha * J, and the intact aircraft receives the exact opposite -(alpha + fragAlpha) * J.
            const double alphaA = willShearA ? std::clamp(1.5 / shearRatioA, 0.14, 1.0) : 1.0;
            const double alphaB = willShearB ? std::clamp(1.5 / shearRatioB, 0.14, 1.0) : 1.0;
            V3 parentImpulseEcefA = outcome.impulseA;
            V3 parentImpulseEcefB = outcome.impulseB;
            V3 wingImpulseEcefA{};
            V3 wingImpulseEcefB{};
            if (!(catastrophicA || catastrophicB)) {
                if (willShearA && willShearB) {
                    const double sharedAlpha = std::min(alphaA, alphaB);
                    parentImpulseEcefA = outcome.impulseA * sharedAlpha;
                    parentImpulseEcefB = outcome.impulseB * sharedAlpha;
                    wingImpulseEcefA = outcome.impulseA * (1.0 - sharedAlpha);
                    wingImpulseEcefB = outcome.impulseB * (1.0 - sharedAlpha);
                } else if (willShearA) {
                    const double fragAlpha = 0.25 * (1.0 - alphaA);
                    parentImpulseEcefA = outcome.impulseA * alphaA;
                    wingImpulseEcefA = outcome.impulseA * fragAlpha;
                    parentImpulseEcefB = outcome.impulseB * (alphaA + fragAlpha);
                } else if (willShearB) {
                    const double fragAlpha = 0.25 * (1.0 - alphaB);
                    parentImpulseEcefB = outcome.impulseB * alphaB;
                    wingImpulseEcefB = outcome.impulseB * fragAlpha;
                    parentImpulseEcefA = outcome.impulseA * (alphaB + fragAlpha);
                }
            }

            // 4. Apply rigid-body collision impulse and route structural damage / debris / fire / Referee telemetry.
            auto applyCollisionToAircraft = [&](Candidate& self, const Candidate& other, const LocalObb& obb,
                                                const V3& contactOriginBody, const V3& wingImpEcef, const V3& parentImpEcef,
                                                const double toiRot[9], const V3& toiPos, bool willShear, bool catastrophic,
                                                bool& outSheared, bool& outFuelIgnited) {
                Entry& e = *self.entry;
                auto& model = pool_->vehicle(self.slot);
                auto* surfModel = (e.info.type.rfind("surface:", 0) == 0)
                                      ? dynamic_cast<sim::SurfaceUnitModel*>(&model)
                                      : nullptr;

                // Apply parent rigid-body linear & angular impulse in the exact TOI body frame (matching arm & impulse solve).
                if (!surfModel) {
                    const V3 jBody = mulMat3T(toiRot, parentImpEcef);
                    const V3 armBody = contactOriginBody - self.cgBody;
                    const V3 lBody = cross(armBody, jBody);
                    const double jArr[3] = {jBody.x, jBody.y, jBody.z};
                    const double lArr[3] = {lBody.x, lBody.y, lBody.z};
                    model.applyImpulse(jArr, lArr);
                    pool_->refreshState(self.slot);
                    afterStates_[self.slot] = pool_->states()[self.slot];
                }

                // Route physical impact energy directly into terrain-anchored SurfaceUnitModel hull/radar damage.
                if (surfModel) {
                    const auto& sp = surfModel->spec();
                    const double directKillJ = std::max(sp.hullTntKillKg, 10.0) * 1.2e5;
                    const double deltaDmg = catastrophic ? 1.0 : std::clamp(outcome.dissipatedJ / directKillJ, 0.05, 1.0);
                    const bool disablesRadar = catastrophic || deltaDmg >= 0.35;
                    const bool ignitesFire = catastrophic || deltaDmg >= 0.20;
                    const bool newlyKilled = surfModel->applyHullDamage(deltaDmg, disablesRadar, ignitesFire);
                    pool_->refreshState(self.slot);
                    afterStates_[self.slot] = pool_->states()[self.slot];
                    e.destruction.overallDamage =
                        std::max(e.destruction.overallDamage, 1.0 - surfModel->damageState().hullIntegrity);
                    e.destruction.scorchIntensity = std::clamp(e.destruction.overallDamage * 1.2, 0.0, 1.0);
                    const auto& dm = surfModel->damageState();
                    if (dm.radarDisabled || dm.launcherDisabled || dm.destroyed) {
                        for (const auto& p : e.ms.payloads()) {
                            if ((dm.radarDisabled || dm.destroyed) && p.family == ms::Family::AirRadar &&
                                p.state != ms::PayloadState::Failed) {
                                e.ms.setFailed(p.index, true, simTime_);
                            }
                            if ((dm.launcherDisabled || dm.destroyed) && p.family == ms::Family::StoreStation &&
                                p.state != ms::PayloadState::Failed) {
                                e.ms.setFailed(p.index, true, simTime_);
                            }
                        }
                    }
                    if (newlyKilled) {
                        catastrophic = true;
                    }
                }

                const sim::VehicleState& postState = afterStates_[self.slot];
                const V3 postVelEcef = rotate(postState, v3(postState.velocityBodyMs));
                const double fuelKg = std::isfinite(model.energy().fuelKg) ? std::max(0.0, model.energy().fuelKg) : 0.0;

                // Emit authoritative EngagementKind::Impact event.
                ipc::EngagementEvent impEv = engagementEvent(e, ipc::EngagementKind::Impact, "midair_collision");
                impEv.target = other.entry->info.id;
                impEv.positionEcef[0] = hit.contactPointEcef.x;
                impEv.positionEcef[1] = hit.contactPointEcef.y;
                impEv.positionEcef[2] = hit.contactPointEcef.z;
                impEv.velocityEcef[0] = vRelPt.x;
                impEv.velocityEcef[1] = vRelPt.y;
                impEv.velocityEcef[2] = vRelPt.z;
                impEv.normalEcef[0] = normal.x;
                impEv.normalEcef[1] = normal.y;
                impEv.normalEcef[2] = normal.z;
                impEv.massKg = self.massKg;
                impEv.energyJ = outcome.dissipatedJ * 0.5;
                impEv.loadG = (length(parentImpEcef) / std::max(self.massKg * 0.04, 1.0)) / kG;
                engage(impEv);

                if (catastrophic) {
                    // Catastrophic mid-air fuselage breakup: full fuel fireball, DebrisField disintegration,
                    // crew loss, engine seizure, and Referee telemetry.
                    const bool ignites = (fuelKg > 1.0) && (outcome.dissipatedJ > 2.0e5 || outcome.closingMs >= 45.0);
                    outFuelIgnited = ignites;
                    const double fireballKg =
                        ignites ? std::min(fuelKg * 0.45, std::clamp(220.0 * self.scale.massScale, 15.0, 950.0)) : 0.0;
                    const double eqTntKg =
                        std::clamp(outcome.dissipatedJ / 4.184e6 * 0.15 + fireballKg * 0.08, 2.5, 45.0);

                    if (ensureDamage(e)) {
                        const auto& af = e.damage->airframe();
                        ms::damage::Impact colImp;
                        for (std::size_t ci = 0; ci < af.components.size(); ++ci) {
                            const auto& comp = af.components[ci];
                            if (comp.kind == "fuel" || comp.kind == "engine" || comp.kind == "crew") {
                                ms::damage::Impact::ComponentHits ch;
                                ch.component = static_cast<int>(ci);
                                ch.hits = 4;
                                ch.energyJ = std::max(outcome.dissipatedJ * 0.1, 2.0e5);
                                ch.fastestMs = std::max(outcome.closingMs, 350.0);
                                ch.areaM2 = 0.08;
                                colImp.components.push_back(ch);
                            }
                        }
                        (void)e.damage->apply(colImp, self.pressurePa, e.damageRng);
                    }

                    if (ignites) {
                        ipc::EngagementEvent fireEv = engagementEvent(e, ipc::EngagementKind::Fire, "fuel");
                        fireEv.positionEcef[0] = hit.contactPointEcef.x;
                        fireEv.positionEcef[1] = hit.contactPointEcef.y;
                        fireEv.positionEcef[2] = hit.contactPointEcef.z;
                        fireEv.velocityEcef[0] = postVelEcef.x;
                        fireEv.velocityEcef[1] = postVelEcef.y;
                        fireEv.velocityEcef[2] = postVelEcef.z;
                        fireEv.amountKg = fireballKg;
                        fireEv.rateKgS = 0.0;
                        fireEv.massKg = 0.0;
                        engage(fireEv);
                    }

                    ipc::EngagementEvent detEv = engagementEvent(e, ipc::EngagementKind::Detonation, "midair_collision");
                    detEv.positionEcef[0] = hit.contactPointEcef.x;
                    detEv.positionEcef[1] = hit.contactPointEcef.y;
                    detEv.positionEcef[2] = hit.contactPointEcef.z;
                    detEv.velocityEcef[0] = postVelEcef.x;
                    detEv.velocityEcef[1] = postVelEcef.y;
                    detEv.velocityEcef[2] = postVelEcef.z;
                    detEv.amountKg = eqTntKg;
                    detEv.massKg = eqTntKg * 2.0;
                    engage(detEv);

                    e.destruction.tier = ms::damage::DestructionTier::CatastrophicKill;
                    e.destruction.grade = ms::damage::DamageGrade::CatastrophicKill;
                    e.destruction.cause = ignites ? ms::damage::CatastrophicCause::UllageOverpressure
                                                  : ms::damage::CatastrophicCause::StructuralCollapse;
                    e.destruction.overallDamage = 1.0;
                    e.destruction.scorchIntensity = ignites ? 1.0 : 0.65;
                    if (!surfModel && destructionMode_ == DestructionModeV1::LightweightDebris) {
                        e.destruction.hullRetired = true;
                    }
                    if (surfModel && ignites) {
                        e.wreckFireUntilS = std::max(e.wreckFireUntilS, simTime_ + 45.0);
                        e.wreckFireName = "sam_fire";
                    }

                    CatastrophicSpawn spawn;
                    spawn.ownerVehicleId = e.info.id;
                    std::copy_n(postState.positionEcef, 3, spawn.positionEcef);
                    spawn.velocityEcef[0] = postVelEcef.x;
                    spawn.velocityEcef[1] = postVelEcef.y;
                    spawn.velocityEcef[2] = postVelEcef.z;
                    std::copy_n(postState.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
                    std::copy_n(postState.angularRateBodyRadS, 3, spawn.angularRateBodyRadS);
                    spawn.airframeMassKg = self.massKg;
                    spawn.remainingFuelKg = fuelKg;
                    spawn.explosionTntKg = eqTntKg;
                    spawn.radiusM = std::clamp(0.5 * std::max(self.scale.lengthM, self.scale.spanM), 0.25, 28.0);
                    spawn.sizeScale = self.scale.sizeScale;
                    spawn.massScale = self.scale.massScale;
                    spawn.availableSectionsMask = surfModel ? 0u : self.scale.availableSectionsMask;
                    spawn.hasSectionOffsets = self.scale.hasSectionOffsets;
                    spawn.hasSectionHalfExtents = self.scale.hasSectionHalfExtents;
                    for (int si = 0; si < 5; ++si) {
                        for (int k = 0; k < 3; ++k) {
                            spawn.sectionOffsetsBodyM[si][k] = self.scale.sectionOffsets[si][k];
                            spawn.sectionHalfExtentsM[si][k] = self.scale.sectionHalfExtents[si][k];
                        }
                    }
                    if (e.damage) {
                        static constexpr const char* kNames[5] = {"nose", "centre", "left wing", "right wing", "tail"};
                        for (int si = 0; si < 5; ++si) {
                            const int idx = e.damage->airframe().section(kNames[si]);
                            if (idx >= 0 && static_cast<std::size_t>(idx) < e.damage->sections().size() &&
                                e.damage->sections()[static_cast<std::size_t>(idx)].separated) {
                                spawn.alreadySeparatedMask |= static_cast<std::uint8_t>(1u << si);
                            }
                        }
                    }
                    debrisField_.spawnCatastrophicKill(spawn, debrisRng_);

                    for (auto& tankProp : e.damageReads.tanks) {
                        if (tankProp.valid()) tankProp.set(0.0);
                    }
                    for (int eng = 0; eng < std::max(postState.engineCount, 1); ++eng) {
                        model.seizeEngine(eng);
                    }
                    if (!e.crewLost) {
                        e.crewLost = true;
                        engage(engagementEvent(e, ipc::EngagementKind::CrewLost, "crew"));
                    }
                    recordEngagement("midair_collision", e, other.entry->info.id, "catastrophic_collision", true);
                    return;
                }

                // Non-catastrophic glancing collision / wingtip clip:
                if (willShear && obb.sectionIndex >= 0 && ensureDamage(e)) {
                    const auto& af = e.damage->airframe();
                    const auto secIdx = static_cast<std::size_t>(obb.sectionIndex);
                    if (secIdx < e.damage->sections().size() && !e.damage->sections()[secIdx].separated) {
                        // Damage panels on the struck section before detaching so damage state reflects the clip.
                        const int hitPanel = closestPanelInSection(af, obb.sectionIndex, contactOriginBody);
                        if (hitPanel >= 0) {
                            ms::damage::Impact clipImp;
                            ms::damage::Impact::PanelHits ph;
                            ph.panel = hitPanel;
                            ph.hits = 3;
                            ph.perforations = 3;
                            ph.holeAreaM2 = std::clamp(outcome.dissipatedJ / 2.5e7, 0.05, 0.65);
                            ph.impulsePas = ms::damage::tearImpulse(af.skinThicknessM(obb.sectionIndex)) * 1.5;
                            clipImp.panels.push_back(ph);
                            (void)e.damage->apply(clipImp, self.pressurePa, e.damageRng);
                        }

                        if (e.damage->separate(obb.sectionIndex)) {
                            outSheared = true;
                            // Route exact momentum-conserving wing impulse into departing wing chunk.
                            sim::VehicleState asToi = postState;
                            asToi.positionEcef[0] = toiPos.x;
                            asToi.positionEcef[1] = toiPos.y;
                            asToi.positionEcef[2] = toiPos.z;
                            std::copy_n(toiRot, 9, asToi.rotationBodyToEcef);
                            const V3 remImpBody = mulMat3T(toiRot, wingImpEcef);
                            Thrown thrown;
                            thrown.impulseBody[0] = remImpBody.x;
                            thrown.impulseBody[1] = remImpBody.y;
                            thrown.impulseBody[2] = remImpBody.z;
                            thrown.sharedCgFromOriginBodyM = self.cgBody;
                            separatedAt(e, obb.sectionIndex, &asToi, &thrown, nullptr, false);

                            const int slot = sectionSlotOfName(obb.sectionName);
                            if (slot >= 0 && slot < 5) {
                                if (e.destruction.sectionCount < 5) e.destruction.sectionCount = 5;
                                e.destruction.sectionDamage[static_cast<std::size_t>(slot)] = 1.0;
                            }
                            e.destruction.tier = std::max(e.destruction.tier, ms::damage::DestructionTier::StructuralBreakup);
                            e.destruction.grade = std::max(e.destruction.grade, ms::damage::DamageGrade::StructuralBreakup);
                            e.destruction.overallDamage = std::max(e.destruction.overallDamage, 0.45);
                        }
                    }
                } else {
                    // Localized non-shearing glancing airframe dent/scrape damage.
                    if (ensureDamage(e)) {
                        const auto& af = e.damage->airframe();
                        const int hitPanel = closestPanelInSection(af, obb.sectionIndex, contactOriginBody);
                        if (hitPanel >= 0) {
                            ms::damage::Impact clipImp;
                            ms::damage::Impact::PanelHits ph;
                            ph.panel = hitPanel;
                            ph.hits = 1;
                            ph.perforations = 1;
                            ph.holeAreaM2 = std::clamp(outcome.dissipatedJ / 4.0e7, 0.01, 0.35);
                            clipImp.panels.push_back(ph);
                            (void)e.damage->apply(clipImp, self.pressurePa, e.damageRng);
                        }
                    }
                    if (e.destruction.tier < ms::damage::DestructionTier::Damaged) {
                        e.destruction.tier = ms::damage::DestructionTier::Damaged;
                    }
                    e.destruction.overallDamage = std::max(e.destruction.overallDamage, std::clamp(outcome.dissipatedJ / 8.0e6, 0.08, 0.40));
                }

                // Always spawn metallic collision sparks & aluminum shards at the mid-air contact point.
                ScrapeSparkSpawn sp;
                sp.ownerVehicleId = e.info.id;
                sp.positionEcef[0] = hit.contactPointEcef.x;
                sp.positionEcef[1] = hit.contactPointEcef.y;
                sp.positionEcef[2] = hit.contactPointEcef.z;
                sp.velocityEcef[0] = postVelEcef.x;
                sp.velocityEcef[1] = postVelEcef.y;
                sp.velocityEcef[2] = postVelEcef.z;
                sp.normalEcef[0] = normal.x;
                sp.normalEcef[1] = normal.y;
                sp.normalEcef[2] = normal.z;
                sp.frictionPowerW = std::max(outcome.dissipatedJ / std::max(dt, 0.01), 60000.0);
                sp.tangentSpeedMs = std::max(relPtSpeed, 20.0);
                sp.sizeScale = self.scale.sizeScale;
                sp.wetSurface = false;
                sp.spawnMetalFlakes = true;
                debrisField_.spawnScrapeSparks(sp, debrisRng_);

                recordEngagement("midair_collision", e, other.entry->info.id,
                                 outSheared ? "wingtip_shear" : "glancing_contact", false);
            };

            bool shearedA = false, shearedB = false;
            bool fuelIgnA = false, fuelIgnB = false;
            applyCollisionToAircraft(ca, cb, obbA, contactOriginBodyA, wingImpulseEcefA, parentImpulseEcefA,
                                     hit.rotA, hit.posA, willShearA, catastrophicA, shearedA, fuelIgnA);
            applyCollisionToAircraft(cb, ca, obbB, contactOriginBodyB, wingImpulseEcefB, parentImpulseEcefB,
                                     hit.rotB, hit.posB, willShearB, catastrophicB, shearedB, fuelIgnB);

            // Emit shared CombatVfx events for GPU renderer & .vfx recording sidecar.
            {
                ipc::CombatVfxEventWireV1 spEv{};
                spEv.positionEcef[0] = hit.contactPointEcef.x;
                spEv.positionEcef[1] = hit.contactPointEcef.y;
                spEv.positionEcef[2] = hit.contactPointEcef.z;
                const V3 meanVel = (vA + vB) * 0.5;
                spEv.velocityEcef[0] = meanVel.x;
                spEv.velocityEcef[1] = meanVel.y;
                spEv.velocityEcef[2] = meanVel.z;
                spEv.dirEcef[0] = static_cast<float>(normal.x);
                spEv.dirEcef[1] = static_cast<float>(normal.y);
                spEv.dirEcef[2] = static_cast<float>(normal.z);
                spEv.magnitude = static_cast<float>(std::max(outcome.dissipatedJ, 1000.0));
                spEv.param = static_cast<float>(relPtSpeed);
                spEv.sourceVehicleId = ca.entry->info.id;
                spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                spEv.flags = ipc::kScrapeFlagMidairCollision;
                pushCombatVfxEvent(spEv);

                if (catastrophicA || catastrophicB) {
                    ipc::CombatVfxEventWireV1 shock{};
                    std::copy_n(spEv.positionEcef, 3, shock.positionEcef);
                    std::copy_n(spEv.velocityEcef, 3, shock.velocityEcef);
                    shock.dirEcef[0] = static_cast<float>(normal.x);
                    shock.dirEcef[1] = static_cast<float>(normal.y);
                    shock.dirEcef[2] = static_cast<float>(normal.z);
                    const double tntEq = std::clamp(outcome.dissipatedJ / 4.184e6 * 0.20, 4.0, 60.0);
                    shock.magnitude = static_cast<float>(tntEq);
                    shock.param = static_cast<float>(std::clamp(std::cbrt(tntEq) * 8.5, 10.0, 90.0));
                    shock.sourceVehicleId = ca.entry->info.id;
                    shock.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::DetonationShockwave);
                    pushCombatVfxEvent(shock);
                }
            }

            // Record structured mid-air collision telemetry on World.
            MidairCollisionRecord rec;
            rec.serial = nextCollisionSerial_++;
            rec.simTimeS = simTime_;
            rec.toiFraction = hit.toi;
            rec.vehicleA = ca.entry->info.id;
            rec.vehicleB = cb.entry->info.id;
            rec.contactPointEcef[0] = hit.contactPointEcef.x;
            rec.contactPointEcef[1] = hit.contactPointEcef.y;
            rec.contactPointEcef[2] = hit.contactPointEcef.z;
            rec.contactNormalEcef[0] = normal.x;
            rec.contactNormalEcef[1] = normal.y;
            rec.contactNormalEcef[2] = normal.z;
            rec.closingSpeedMs = outcome.closingMs;
            rec.relativeSpeedMs = relPtSpeed;
            rec.impulseA[0] = parentImpulseEcefA.x;
            rec.impulseA[1] = parentImpulseEcefA.y;
            rec.impulseA[2] = parentImpulseEcefA.z;
            rec.impulseB[0] = parentImpulseEcefB.x;
            rec.impulseB[1] = parentImpulseEcefB.y;
            rec.impulseB[2] = parentImpulseEcefB.z;
            rec.dissipatedEnergyJ = outcome.dissipatedJ;
            rec.sectionA = obbA.sectionName;
            rec.sectionB = obbB.sectionName;
            rec.sectionShearedA = shearedA;
            rec.sectionShearedB = shearedB;
            rec.catastrophicA = catastrophicA;
            rec.catastrophicB = catastrophicB;
            rec.fuelIgnitedA = fuelIgnA;
            rec.fuelIgnitedB = fuelIgnB;
            midairCollisions_.push_back(std::move(rec));

            midairPairCooldownUntilS_[pairKey] = simTime_ + 0.12;

            LOG_INFO("session") << "mid-air collision: " << ca.entry->info.name << " (" << obbA.sectionName
                                << (catastrophicA ? ", catastrophic" : (shearedA ? ", sheared" : "")) << ") <-> "
                                << cb.entry->info.name << " (" << obbB.sectionName
                                << (catastrophicB ? ", catastrophic" : (shearedB ? ", sheared" : ""))
                                << ") at toi=" << hit.toi << " closing=" << outcome.closingMs
                                << " m/s Ediss=" << outcome.dissipatedJ * 1e-6 << " MJ";
        }
    }
}

} // namespace fsim::session
