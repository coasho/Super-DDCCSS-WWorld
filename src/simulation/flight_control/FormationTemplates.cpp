#include "simulation/flight_control/FormationTemplates.h"

#include "foundation/core/Geodesy.h"

#include <algorithm>
#include <cmath>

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

} // namespace fsim::control
