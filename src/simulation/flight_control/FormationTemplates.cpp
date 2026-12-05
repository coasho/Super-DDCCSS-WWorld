#include "simulation/flight_control/FormationTemplates.h"

#include "foundation/core/Geodesy.h"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <unordered_map>

namespace fsim::control {

const char* formationTemplateName(FormationTemplate tmpl) noexcept {
    switch (tmpl) {
    case FormationTemplate::Custom: return "custom";
    case FormationTemplate::FingerFour: return "finger_four";
    case FormationTemplate::CombatSpread: return "combat_spread";
    case FormationTemplate::EchelonRight: return "echelon_right";
    case FormationTemplate::EchelonLeft: return "echelon_left";
    case FormationTemplate::Wedge: return "wedge";
    case FormationTemplate::Trail: return "trail";
    case FormationTemplate::Wall: return "wall";
    }
    return "custom";
}

FormationTemplate parseFormationTemplate(std::string_view name) noexcept {
    if (name == "finger_four" || name == "finger4") return FormationTemplate::FingerFour;
    if (name == "combat_spread" || name == "spread") return FormationTemplate::CombatSpread;
    if (name == "echelon_right" || name == "echelon") return FormationTemplate::EchelonRight;
    if (name == "echelon_left") return FormationTemplate::EchelonLeft;
    if (name == "wedge" || name == "v") return FormationTemplate::Wedge;
    if (name == "trail" || name == "column") return FormationTemplate::Trail;
    if (name == "wall" || name == "line_abreast") return FormationTemplate::Wall;
    return FormationTemplate::Custom;
}

FormationSlotOffset resolveFormationSlot(FormationTemplate tmpl, std::uint32_t slotIndex1Based,
                                         double spacingM, double stepDownM) noexcept {
    const double s = std::max(spacingM, 20.0);
    const std::uint32_t slot = std::max(slotIndex1Based, 1u);
    const double idx = static_cast<double>(slot - 1u);
    FormationSlotOffset out{};
    if (slot == 1u) return out; // Lead sits on anchor

    switch (tmpl) {
    case FormationTemplate::FingerFour:
        // Classic 4-ship Finger-Four: #2 starboard wing, #3 port element lead, #4 outer port wing
        if (slot == 2u) {
            out.aheadM = -0.6 * s;
            out.rightM = +1.0 * s;
        } else if (slot == 3u) {
            out.aheadM = -0.6 * s;
            out.rightM = -1.0 * s;
        } else if (slot == 4u) {
            out.aheadM = -1.2 * s;
            out.rightM = -2.0 * s;
        } else {
            const int rank = static_cast<int>((slot - 1u) / 2u);
            const double side = (slot % 2u == 0u) ? +1.0 : -1.0;
            out.aheadM = -0.6 * static_cast<double>(rank + 1) * s;
            out.rightM = side * static_cast<double>(rank + 1) * s;
        }
        out.belowM = stepDownM * idx;
        break;

    case FormationTemplate::CombatSpread:
        // Tactical fighter Combat Spread: #2 abeam starboard, #3 slightly aft port, #4 abeam outer starboard
        if (slot == 2u) {
            out.aheadM = 0.0;
            out.rightM = +1.0 * s;
        } else if (slot == 3u) {
            out.aheadM = -0.35 * s;
            out.rightM = -1.0 * s;
        } else if (slot == 4u) {
            out.aheadM = -0.35 * s;
            out.rightM = +2.0 * s;
        } else {
            const double side = (slot % 2u == 0u) ? +1.0 : -1.0;
            const double col = static_cast<double>((slot) / 2u);
            out.aheadM = -0.35 * s * (col - 1.0);
            out.rightM = side * col * s;
        }
        out.belowM = stepDownM * idx;
        break;

    case FormationTemplate::EchelonRight:
        out.aheadM = -0.7 * idx * s;
        out.rightM = +1.0 * idx * s;
        out.belowM = stepDownM * idx;
        break;

    case FormationTemplate::EchelonLeft:
        out.aheadM = -0.7 * idx * s;
        out.rightM = -1.0 * idx * s;
        out.belowM = stepDownM * idx;
        break;

    case FormationTemplate::Wedge: {
        const double rank = static_cast<double>(slot / 2u);
        const double side = (slot % 2u == 0u) ? +1.0 : -1.0;
        out.aheadM = -0.75 * rank * s;
        out.rightM = side * 0.85 * rank * s;
        out.belowM = stepDownM * rank;
        break;
    }

    case FormationTemplate::Trail:
        out.aheadM = -1.0 * idx * s;
        out.rightM = 0.0;
        out.belowM = stepDownM * idx;
        break;

    case FormationTemplate::Wall: {
        const double col = static_cast<double>(slot / 2u);
        const double side = (slot % 2u == 0u) ? +1.0 : -1.0;
        out.aheadM = 0.0;
        out.rightM = side * col * s;
        out.belowM = stepDownM * idx;
        break;
    }

    case FormationTemplate::Custom:
    default:
        out.aheadM = -100.0 * idx;
        out.rightM = 60.0 * idx;
        out.belowM = stepDownM * idx;
        break;
    }
    return out;
}

void FormationAnchor::stepVirtual(double dt) noexcept {
    if (!useVirtualAnchor || dt <= 0.0) return;
    const double dN = speedMs * std::cos(headingRad) * dt;
    const double dE = speedMs * std::sin(headingRad) * dt;
    geo::offsetLatLon(latitudeRad, longitudeRad, dN, dE, latitudeRad, longitudeRad);
    altitudeMslM += verticalSpeedMs * dt;
}

FormationZoneStatus evaluateFormationKeepInZone(const sim::VehicleState& follower,
                                                const FormationAnchor& anchor,
                                                const FormationSlotOffset& slot,
                                                const FormationKeepInZone& zone) noexcept {
    FormationZoneStatus st{};
    const double psi = anchor.headingRad;
    const double cs = std::cos(psi), sn = std::sin(psi);
    const double slotN = slot.aheadM * cs - slot.rightM * sn;
    const double slotE = slot.aheadM * sn + slot.rightM * cs;

    double meN = 0.0, meE = 0.0;
    geo::localNorthEastM(anchor.latitudeRad, anchor.longitudeRad, follower.latitudeRad, follower.longitudeRad, meN, meE);
    const double errN = slotN - meN;
    const double errE = slotE - meE;

    st.alongErrM = errN * cs + errE * sn;
    st.crossErrM = -errN * sn + errE * cs;
    st.altErrM = (anchor.altitudeMslM - slot.belowM) - follower.altitudeMslM;
    st.totalErrM = std::hypot(std::hypot(st.alongErrM, st.crossErrM), st.altErrM);

    st.inside = (std::abs(st.alongErrM) <= zone.maxAlongErrorM) &&
                (std::abs(st.crossErrM) <= zone.maxCrossErrorM) &&
                (std::abs(st.altErrM) <= zone.maxAltErrorM);

    if (!st.inside) {
        const double alongOvershoot = std::abs(st.alongErrM) - zone.maxAlongErrorM;
        const double mag = std::clamp(0.08 * std::max(alongOvershoot, st.totalErrM * 0.25), 2.0, zone.rejoinSpeedBoostMs);
        st.rejoinSpeedBiasMs = std::copysign(mag, st.alongErrM);
    }
    return st;
}

std::uint32_t FormationPackage::activeLeadId() const noexcept {
    if (anchor.useVirtualAnchor) return 0;
    if (anchor.leaderVehicleId != 0) return anchor.leaderVehicleId;
    return members.empty() ? 0 : members.front();
}

bool FormationPackage::reconcileLiveMembers(const std::vector<std::uint32_t>& liveVehicleIds) {
    const std::uint32_t prevLead = activeLeadId();
    members.erase(
        std::remove_if(members.begin(), members.end(),
                       [&](std::uint32_t id) {
                           return std::find(liveVehicleIds.begin(), liveVehicleIds.end(), id) == liveVehicleIds.end();
                       }),
        members.end());
    if (!anchor.useVirtualAnchor) {
        anchor.leaderVehicleId = members.empty() ? 0 : members.front();
    }
    return !anchor.useVirtualAnchor && prevLead != 0 && anchor.leaderVehicleId != prevLead;
}

std::uint32_t FormationPackage::slotIndexOf(std::uint32_t vehicleId) const noexcept {
    for (std::size_t i = 0; i < members.size(); ++i) {
        if (members[i] == vehicleId) return static_cast<std::uint32_t>(i + 1u);
    }
    return 0;
}

FormationSlotOffset FormationPackage::slotOffsetFor(std::uint32_t vehicleId) const noexcept {
    const std::uint32_t slot = slotIndexOf(vehicleId);
    if (slot == 0) return FormationSlotOffset{};
    return resolveFormationSlot(tmpl, slot, spacingM, stepDownM);
}

BehaviorCommand FormationPackage::buildMemberCommand(std::uint32_t vehicleId) const {
    BehaviorCommand cmd{};
    cmd.id = "formation";
    cmd.target = activeLeadId();
    const std::uint32_t slot = std::max(slotIndexOf(vehicleId), 1u);
    const FormationSlotOffset off = resolveFormationSlot(tmpl, slot, spacingM, stepDownM);
    cmd.params["template"] = static_cast<double>(tmpl);
    cmd.params["slot"] = static_cast<double>(slot);
    cmd.params["spacing_m"] = spacingM;
    cmd.params["ahead_m"] = off.aheadM;
    cmd.params["right_m"] = off.rightM;
    cmd.params["below_m"] = off.belowM;
    return cmd;
}

VelocityCommand FormationPackage::computeGuidance(std::uint32_t vehicleId, const sim::VehicleState& memberState,
                                                  const sim::VehicleState* liveLeaderState,
                                                  FormationZoneStatus* zoneStatusOut) const noexcept {
    FormationAnchor effAnchor = anchor;
    if (!anchor.useVirtualAnchor && liveLeaderState) {
        effAnchor.latitudeRad = liveLeaderState->latitudeRad;
        effAnchor.longitudeRad = liveLeaderState->longitudeRad;
        effAnchor.altitudeMslM = liveLeaderState->altitudeMslM;
        effAnchor.headingRad = liveLeaderState->eulerRad[2];
        effAnchor.speedMs = liveLeaderState->airspeedTrueMs > 1.0
                                ? liveLeaderState->airspeedTrueMs
                                : std::hypot(liveLeaderState->velocityNedMs[0], liveLeaderState->velocityNedMs[1]);
        effAnchor.verticalSpeedMs = -liveLeaderState->velocityNedMs[2];
    }

    const FormationSlotOffset slot = slotOffsetFor(vehicleId);
    const FormationZoneStatus zs = evaluateFormationKeepInZone(memberState, effAnchor, slot, keepInZone);
    if (zoneStatusOut) *zoneStatusOut = zs;

    VelocityCommand out{};
    const double baseClosure = std::clamp(0.05 * zs.alongErrM, -25.0, 25.0);
    const double speedBias = zs.inside ? baseClosure : (baseClosure + zs.rejoinSpeedBiasMs);
    out.airspeedMs = std::clamp(effAnchor.speedMs + speedBias, 0.6 * effAnchor.speedMs, 1.5 * effAnchor.speedMs + 10.0);
    const double lookahead = std::max(3.0 * std::max(memberState.airspeedTrueMs, 30.0), 180.0);
    out.headingRad = geo::wrapTwoPi(effAnchor.headingRad + std::clamp(std::atan2(zs.crossErrM, lookahead), -0.6, 0.6));
    out.verticalSpeedMs = std::clamp(0.25 * zs.altErrM + effAnchor.verticalSpeedMs, -12.0, 12.0);
    return out;
}

// ============================================================================
// fsim.fa/tight_formation
// ============================================================================

FormationSlotOffset resolveTightFormationSlot(TightFormationMode mode, FormationSlotOffset custom) noexcept {
    switch (mode) {
    case TightFormationMode::ParadeWingtip:
        return FormationSlotOffset{-15.0, 18.0, 0.0};
    case TightFormationMode::RefuelPreContact:
        return FormationSlotOffset{-55.0, 0.0, 14.0};
    case TightFormationMode::RefuelContact:
        // Centered inside KC-135R .glb boom contact envelope (pivot -15.0, +0.42; 11.2 m @ -30 deg)
        return FormationSlotOffset{-24.7, 0.0, 6.02};
    case TightFormationMode::RefuelObservation:
        // Left-wing observation waiting slot outside tanker wake core
        return FormationSlotOffset{-55.0, -50.0, 6.0};
    case TightFormationMode::RefuelDroguePreContact:
        // Stabilized astern slot behind KC-46A 15.2 m centerline drogue basket
        return FormationSlotOffset{-52.0, 0.0, 6.0};
    case TightFormationMode::RefuelDrogueContact:
        // Coupled drogue basket with ~0.9 m push-in hose slack
        return FormationSlotOffset{-33.1, 0.0, 5.5};
    case TightFormationMode::RefuelEchelon:
        // Post-refueling starboard echelon reform clear of tanker wake
        return FormationSlotOffset{-50.0, 55.0, 6.0};
    case TightFormationMode::Custom:
    default:
        return custom;
    }
}

FormationSlotOffset computeRefuelFormationSlot(const double tankerPivotBodyM[3],
                                               double desiredTipAftFromPivotM,
                                               double desiredTipBelowPivotM,
                                               const double receiverPortBodyM[3],
                                               double pushInSlackM) noexcept {
    FormationSlotOffset out{};
    const double tipX = tankerPivotBodyM[0] - std::max(desiredTipAftFromPivotM - pushInSlackM, 2.0);
    const double tipY = tankerPivotBodyM[1];
    const double tipZ = tankerPivotBodyM[2] + desiredTipBelowPivotM;
    out.aheadM = tipX - receiverPortBodyM[0];
    out.rightM = tipY - receiverPortBodyM[1];
    out.belowM = tipZ - receiverPortBodyM[2];
    return out;
}

void TightFormationController::reset() noexcept {
    alongInt_ = crossInt_ = altInt_ = stabilizedS_ = 0.0;
    last_ = TightFormationStatus{};
}

VelocityCommand TightFormationController::update(const sim::VehicleState& follower, const sim::VehicleState& leader,
                                                 double dt, bool hovers,
                                                 TightFormationStatus* statusOut) noexcept {
    const double effDt = (dt > 0.0 && dt < 1.0) ? dt : 0.0;
    const FormationSlotOffset slot = (config.mode == TightFormationMode::Custom)
                                         ? config.slot
                                         : resolveTightFormationSlot(config.mode, config.slot);

    const double psi = leader.eulerRad[2];
    const double cs = std::cos(psi), sn = std::sin(psi);
    const double leaderGroundSpeed = std::hypot(leader.velocityNedMs[0], leader.velocityNedMs[1]);
    const double leaderTrack = leaderGroundSpeed > 5.0 ? std::atan2(leader.velocityNedMs[1], leader.velocityNedMs[0]) : psi;

    // Target slot relative to leader in local NE, extrapolating leader to follower.simTime to eliminate 1-tick stepping lag
    const double dtLag = std::clamp(follower.simTime - leader.simTime, -0.1, 0.1);
    const double leadShiftN = leader.velocityNedMs[0] * dtLag;
    const double leadShiftE = leader.velocityNedMs[1] * dtLag;
    const double leadAltNow = leader.altitudeMslM - leader.velocityNedMs[2] * dtLag;
    const double slotN = slot.aheadM * cs - slot.rightM * sn;
    const double slotE = slot.aheadM * sn + slot.rightM * cs;
    double meN = 0.0, meE = 0.0;
    geo::localNorthEastM(leader.latitudeRad, leader.longitudeRad, follower.latitudeRad, follower.longitudeRad, meN, meE);

    const double errN = (leadShiftN + slotN) - meN;
    const double errE = (leadShiftE + slotE) - meE;
    const double alongErr = errN * cs + errE * sn;
    const double crossErr = -errN * sn + errE * cs;
    const double altErr = (leadAltNow - slot.belowM) - follower.altitudeMslM;

    // Relative velocity (leader - follower) in leader heading frame
    const double dVn = leader.velocityNedMs[0] - follower.velocityNedMs[0];
    const double dVe = leader.velocityNedMs[1] - follower.velocityNedMs[1];
    const double relAlong = dVn * cs + dVe * sn;
    const double relCross = -dVn * sn + dVe * cs;
    const double relVert = (-leader.velocityNedMs[2]) - (-follower.velocityNedMs[2]);

    // Conditional anti-windup integration inside precision trim zone (cancels steady tanker wake downwash without overshoot)
    if (effDt > 0.0) {
        if (std::abs(alongErr) < 10.0 && std::abs(relAlong) < 2.5) {
            alongInt_ = std::clamp(alongInt_ + alongErr * effDt, -20.0, 20.0);
        } else {
            alongInt_ *= std::exp(-effDt * 0.5);
        }
        if (std::abs(crossErr) < 6.0 && std::abs(relCross) < 2.0) {
            crossInt_ = std::clamp(crossInt_ + crossErr * effDt, -15.0, 15.0);
        } else {
            crossInt_ *= std::exp(-effDt * 0.5);
        }
        if (std::abs(altErr) < 10.0 && std::abs(relVert) < 2.5) {
            altInt_ = std::clamp(altInt_ + altErr * effDt, -25.0, 25.0);
        } else {
            altInt_ *= std::exp(-effDt * 0.5);
        }
    }

    TightFormationStatus st{};
    st.alongErrM = alongErr;
    st.crossErrM = crossErr;
    st.altErrM = altErr;
    st.totalErrM = std::hypot(std::hypot(alongErr, crossErr), altErr);
    st.relAlongMs = relAlong;
    st.relCrossMs = relCross;
    st.relVertMs = relVert;
    st.relSpeedMs = std::hypot(std::hypot(relAlong, relCross), relVert);
    st.inPrecisionBox = (st.totalErrM <= config.contactBoxToleranceM) &&
                        (st.relSpeedMs <= config.maxContactRelSpeedMs);
    stabilizedS_ = st.inPrecisionBox ? (stabilizedS_ + effDt) : 0.0;
    st.stabilizedS = stabilizedS_;
    last_ = st;
    if (statusOut) *statusOut = st;

    // Smooth distance-scheduled rendezvous deceleration profile: for multi-km approaches, cap desired
    // closing speed to sqrt(2 * a_decel * |alongErr|) so receiver decelerates asymptotically with zero overshoot.
    const double aDecel = std::clamp(config.closureDecelMs2, 0.4, 5.0);
    double vAlongDes = config.kpAlong * alongErr;
    if (std::abs(alongErr) > 20.0) {
        const double maxDecelSpd = std::sqrt(2.0 * aDecel * std::abs(alongErr));
        vAlongDes = std::copysign(std::min(std::abs(vAlongDes), maxDecelSpd), alongErr);
    }
    const double vAlongCmd = std::clamp(vAlongDes + config.kiAlong * alongInt_ + config.kdAlong * relAlong,
                                        -config.maxSpeedDeltaMs, config.maxSpeedDeltaMs);
    const double vCrossCmd = std::clamp(config.kpCross * crossErr + config.kiCross * crossInt_ + config.kdCross * relCross,
                                        -config.maxLateralSpeedMs, config.maxLateralSpeedMs);
    const double vzCmd = std::clamp((-leader.velocityNedMs[2]) + config.kpAlt * altErr + config.kiAlt * altInt_ + config.kdAlt * relVert,
                                    -config.maxVerticalSpeedMs, config.maxVerticalSpeedMs);

    VelocityCommand out{};
    out.verticalSpeedMs = vzCmd;
    if (hovers) {
        out.northMs = leader.velocityNedMs[0] + vAlongCmd * cs - vCrossCmd * sn;
        out.eastMs = leader.velocityNedMs[1] + vAlongCmd * sn + vCrossCmd * cs;
        out.headingRad = geo::wrapTwoPi(psi);
        return out;
    }

    const double leaderTas = leader.airspeedTrueMs > 1.0 ? leader.airspeedTrueMs : std::max(leaderGroundSpeed, 40.0);
    const double refTas = std::max(follower.airspeedTrueMs, leaderTas);
    out.airspeedMs = std::clamp(leaderTas + vAlongCmd, 0.55 * leaderTas, 1.45 * leaderTas + 10.0);
    const double dPsi = std::clamp(std::atan2(vCrossCmd, std::max(refTas, 40.0)),
                                   -config.maxHeadingOffsetRad, config.maxHeadingOffsetRad);
    out.headingRad = geo::wrapTwoPi(leaderTrack + dPsi);
    return out;
}

namespace detail {

namespace {
std::mutex& tightMutex() noexcept {
    static std::mutex m;
    return m;
}
std::unordered_map<const FormationBehavior*, TightFormationController>& tightMap() {
    static std::unordered_map<const FormationBehavior*, TightFormationController> m;
    return m;
}
} // namespace

void attachTightFormation(const FormationBehavior* owner, const TightFormationConfig& cfg) {
    TightFormationController ctrl{};
    ctrl.config = cfg;
    ctrl.reset();
    std::lock_guard<std::mutex> lock(tightMutex());
    tightMap()[owner] = ctrl;
}

void detachTightFormation(const FormationBehavior* owner) noexcept {
    std::lock_guard<std::mutex> lock(tightMutex());
    tightMap().erase(owner);
}

bool updateTightFormation(const FormationBehavior* owner, const sim::VehicleState& follower,
                          const sim::VehicleState& leader, double dt, bool hovers,
                          VelocityCommand& out) noexcept {
    std::lock_guard<std::mutex> lock(tightMutex());
    auto it = tightMap().find(owner);
    if (it == tightMap().end()) return false;
    out = it->second.update(follower, leader, dt, hovers);
    return true;
}

} // namespace detail

} // namespace fsim::control
