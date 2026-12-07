#include "simulation/flight_control/SafetyFa.h"

#include "foundation/core/Geodesy.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>

namespace fsim::control {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kG = 9.80665;

bool isOctal4(std::uint16_t code) noexcept {
    if (code > 7777u) return false;
    for (int i = 0; i < 4; ++i) {
        if ((code % 10u) > 7u) return false;
        code /= 10u;
    }
    return true;
}

bool isOctal2(std::uint16_t code) noexcept {
    return code <= 77u && (code % 10u) <= 7u && (code / 10u) <= 7u;
}

// Point-in-polygon and closest boundary point in local NE plane around (refLat, refLon).
void polygonSignedDistance(const std::vector<GeoVertex>& verts, double lat, double lon,
                           double& signedInsideM, double& closestEdgeN, double& closestEdgeE) noexcept {
    const std::size_t n = verts.size();
    if (n < 3) {
        signedInsideM = 1e9;
        closestEdgeN = closestEdgeE = 0.0;
        return;
    }
    bool inside = false;
    double minDistSq = std::numeric_limits<double>::infinity();
    closestEdgeN = closestEdgeE = 0.0;

    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        double ni = 0.0, ei = 0.0, nj = 0.0, ej = 0.0;
        geo::localNorthEastM(lat, lon, verts[i].latitudeRad, verts[i].longitudeRad, ni, ei);
        geo::localNorthEastM(lat, lon, verts[j].latitudeRad, verts[j].longitudeRad, nj, ej);

        // Ray casting along +East from origin (0, 0)
        if (((ni > 0.0) != (nj > 0.0)) &&
            (0.0 < (ej - ei) * (0.0 - ni) / (nj - ni) + ei)) {
            inside = !inside;
        }

        // Closest point on segment (ni, ei) -> (nj, ej) to origin (0, 0)
        const double dn = nj - ni, de = ej - ei;
        const double lenSq = dn * dn + de * de;
        const double t = lenSq > 1e-12 ? std::clamp(-(ni * dn + ei * de) / lenSq, 0.0, 1.0) : 0.0;
        const double cn = ni + t * dn;
        const double ce = ei + t * de;
        const double dSq = cn * cn + ce * ce;
        if (dSq < minDistSq) {
            minDistSq = dSq;
            closestEdgeN = cn;
            closestEdgeE = ce;
        }
    }

    const double dist = std::sqrt(std::max(minDistSq, 0.0));
    signedInsideM = inside ? dist : -dist;
}

} // namespace

// ============================================================================
// fsim.fa/geofence
// ============================================================================

GeofenceStatus evaluateGeofence(const sim::VehicleState& state, const GeofenceConfig& cfg,
                                const VelocityCommand* nominal) noexcept {
    GeofenceStatus out{};
    const double speed = std::max(state.airspeedTrueMs, std::hypot(state.velocityNedMs[0], state.velocityNedMs[1]));
    const double bank = std::clamp(cfg.turnBankLimitRad, 10.0 * kDeg, 65.0 * kDeg);
    const double turnRadiusM = (speed * speed) / (kG * std::tan(bank));
    const double lookaheadM = std::max(turnRadiusM * std::max(cfg.lookaheadScale, 0.5), 100.0);

    out.safeCommand.airspeedMs = (nominal && !isHold(nominal->airspeedMs)) ? nominal->airspeedMs : std::max(speed, 30.0);
    out.safeCommand.headingRad = (nominal && !isHold(nominal->headingRad)) ? nominal->headingRad : state.eulerRad[2];
    out.safeCommand.verticalSpeedMs = (nominal && !isHold(nominal->verticalSpeedMs)) ? nominal->verticalSpeedMs : 0.0;

    double worstMargin = 1e9;
    bool haveTrigger = false;
    double trigHeading = out.safeCommand.headingRad;
    double trigVz = out.safeCommand.verticalSpeedMs;
    std::uint32_t trigId = 0;
    GeofenceKind trigKind = GeofenceKind::KeepIn;
    bool anyBreached = false;

    const double vN = state.velocityNedMs[0], vE = state.velocityNedMs[1];

    for (const GeofenceZone& z : cfg.zones) {
        double signedSafeM = 1e9; // + safe, - breached
        double escapeN = 0.0, escapeE = 0.0;

        if (z.shape == GeofenceShape::Cylinder) {
            double dN = 0.0, dE = 0.0; // aircraft wrt center
            geo::localNorthEastM(z.centerLatRad, z.centerLonRad, state.latitudeRad, state.longitudeRad, dN, dE);
            const double dist = std::hypot(dN, dE);
            if (z.kind == GeofenceKind::KeepIn) {
                signedSafeM = z.radiusM - dist;
                // Escape vector points back toward center
                escapeN = -dN;
                escapeE = -dE;
            } else {
                signedSafeM = dist - z.radiusM;
                // Escape vector points radially away from KeepOut center
                escapeN = dist > 1.0 ? dN : std::cos(state.eulerRad[2]);
                escapeE = dist > 1.0 ? dE : std::sin(state.eulerRad[2]);
            }
        } else {
            double signedInsideM = 0.0, edgeN = 0.0, edgeE = 0.0;
            polygonSignedDistance(z.vertices, state.latitudeRad, state.longitudeRad,
                                  signedInsideM, edgeN, edgeE);
            if (z.kind == GeofenceKind::KeepIn) {
                signedSafeM = signedInsideM;
                if (signedInsideM >= 0.0) {
                    // Inside: push away from nearest edge (inward)
                    escapeN = -edgeN;
                    escapeE = -edgeE;
                } else {
                    // Outside: push straight toward nearest edge (back inside)
                    escapeN = edgeN;
                    escapeE = edgeE;
                }
            } else {
                signedSafeM = -signedInsideM;
                if (signedInsideM <= 0.0) {
                    // Outside KeepOut: push away from nearest edge
                    escapeN = -edgeN;
                    escapeE = -edgeE;
                } else {
                    // Inside KeepOut: push straight out toward nearest edge
                    escapeN = edgeN;
                    escapeE = edgeE;
                }
            }
        }

        // Check if altitude is inside the KeepOut band (for KeepOut, being outside vertical limits is safe)
        const bool withinAltBand = (state.altitudeMslM >= z.minAltitudeMslM - 50.0) &&
                                   (state.altitudeMslM <= z.maxAltitudeMslM + 50.0);
        if (z.kind == GeofenceKind::KeepOut && !withinAltBand) {
            continue;
        }

        // Check closing rate toward the boundary: dot(velocity, -escapeUnit)
        const double escMag = std::hypot(escapeN, escapeE);
        const double uEscN = escMag > 1e-6 ? escapeN / escMag : std::cos(state.eulerRad[2]);
        const double uEscE = escMag > 1e-6 ? escapeE / escMag : std::sin(state.eulerRad[2]);
        const double closingRateMs = -(vN * uEscN + vE * uEscE);

        const double triggerDistM = z.bufferM + (closingRateMs > 0.0 ? lookaheadM : 0.25 * z.bufferM);
        const bool horizTrigger = (signedSafeM < triggerDistM);
        const bool horizBreached = (signedSafeM < 0.0);

        // Altitude limits for KeepIn zones
        double altMargin = 1e9;
        double altVz = out.safeCommand.verticalSpeedMs;
        bool altTrigger = false;
        bool altBreached = false;
        if (z.kind == GeofenceKind::KeepIn) {
            if (state.altitudeMslM < z.minAltitudeMslM + 60.0) {
                altMargin = state.altitudeMslM - z.minAltitudeMslM;
                altBreached = state.altitudeMslM < z.minAltitudeMslM;
                altTrigger = true;
                altVz = std::clamp(0.35 * (z.minAltitudeMslM + 80.0 - state.altitudeMslM), 2.0, cfg.maxVerticalSpeedMs);
            } else if (state.altitudeMslM > z.maxAltitudeMslM - 60.0) {
                altMargin = z.maxAltitudeMslM - state.altitudeMslM;
                altBreached = state.altitudeMslM > z.maxAltitudeMslM;
                altTrigger = true;
                altVz = std::clamp(0.35 * (z.maxAltitudeMslM - 80.0 - state.altitudeMslM), -cfg.maxVerticalSpeedMs, -2.0);
            }
        }

        const double effMargin = std::min(signedSafeM, altMargin);
        if (horizBreached || altBreached) anyBreached = true;

        if ((horizTrigger || altTrigger) && effMargin < worstMargin) {
            worstMargin = effMargin;
            haveTrigger = true;
            trigId = z.id;
            trigKind = z.kind;
            trigHeading = horizTrigger ? geo::wrapTwoPi(std::atan2(uEscE, uEscN)) : out.safeCommand.headingRad;
            trigVz = altTrigger ? altVz : out.safeCommand.verticalSpeedMs;
        }
    }

    out.signedMarginM = worstMargin;
    out.breached = anyBreached;
    if (haveTrigger) {
        out.active = true;
        out.zoneId = trigId;
        out.triggeredKind = trigKind;
        out.escapeHeadingRad = trigHeading;
        out.escapeVerticalSpeedMs = trigVz;
        out.safeCommand.headingRad = trigHeading;
        out.safeCommand.verticalSpeedMs = trigVz;
    }
    return out;
}

// ============================================================================
// fsim.fa/terrain_avoidance (AGCAS)
// ============================================================================

AgcasStatus evaluateTerrainAvoidance(const sim::VehicleState& state, const AgcasConfig& cfg,
                                     const TerrainElevationFn& terrainFn, bool previouslyActive) noexcept {
    AgcasStatus out{};
    const auto sampleTerrain = [&](double lat, double lon) noexcept -> double {
        if (!terrainFn) return 0.0;
        try {
            const double h = terrainFn(lat, lon);
            return std::isfinite(h) ? h : 0.0;
        } catch (...) {
            return 0.0;
        }
    };

    out.currentTerrainMslM = sampleTerrain(state.latitudeRad, state.longitudeRad);
    out.currentAglM = state.altitudeMslM - out.currentTerrainMslM;

    if (state.onGround || state.airspeedTrueMs < cfg.minAirspeedMs) {
        out.minPredictedClearanceM = out.currentAglM;
        return out;
    }

    const double vHoriz = std::hypot(state.velocityNedMs[0], state.velocityNedMs[1]);
    const double speed = std::max(std::hypot(vHoriz, state.velocityNedMs[2]), cfg.minAirspeedMs);
    const double course = vHoriz > 1.0 ? std::atan2(state.velocityNedMs[1], state.velocityNedMs[0]) : state.eulerRad[2];
    const double gamma0 = std::asin(std::clamp(-state.velocityNedMs[2] / speed, -0.98, 0.98));

    const double phi = geo::wrapPi(state.eulerRad[0]);
    const double rollRate = std::max(cfg.rollRateRadS, 0.5);
    const double tRoll = std::abs(phi) / rollRate + std::max(cfg.reactionDelayS, 0.0);
    const double pullG = std::clamp(cfg.pullUpLoadFactorG, 2.0, cfg.maxLoadFactorG);

    // Simulate forward wings-level + pull-up recovery arc and find worst clearance to terrain
    const double dt = std::clamp(cfg.sampleStepS, 0.05, 0.5);
    const double horizon = std::clamp(cfg.horizonS, 2.0, 20.0);
    double lat = state.latitudeRad;
    double lon = state.longitudeRad;
    double alt = state.altitudeMslM;
    double gamma = gamma0;

    double minClearance = out.currentAglM;
    double tAtMin = 0.0;

    for (double t = dt; t <= horizon + 1e-6; t += dt) {
        if (t > tRoll) {
            // Pull-up curvature d(gamma)/dt = (n - cos(gamma)) * g / V
            const double dGamma = ((pullG - std::cos(gamma)) * kG / speed) * dt;
            gamma = std::min(gamma + std::max(dGamma, 0.0), 25.0 * kDeg);
        }
        const double stepH = speed * std::cos(gamma) * dt;
        const double stepZ = speed * std::sin(gamma) * dt;
        geo::offsetLatLon(lat, lon, stepH * std::cos(course), stepH * std::sin(course), lat, lon);
        alt += stepZ;

        const double terr = sampleTerrain(lat, lon);
        const double clr = alt - terr;
        if (clr < minClearance) {
            minClearance = clr;
            tAtMin = t;
        }
        // Once safely climbing above +6 deg and clearing upward, arc bottom is passed
        if (t > tRoll && gamma > 6.0 * kDeg && clr > minClearance + 20.0) {
            break;
        }
    }

    out.minPredictedClearanceM = minClearance;
    out.timeToMinClearanceS = tAtMin;

    const bool triggerNow = (minClearance < cfg.minClearanceAglM) &&
                            (gamma0 < 2.0 * kDeg || out.currentAglM < cfg.minClearanceAglM);
    const bool keepLatched = previouslyActive &&
                             !(gamma0 >= cfg.releaseClimbRad && out.currentAglM >= cfg.minClearanceAglM + cfg.releaseMarginAglM);
    out.active = triggerNow || keepLatched;

    if (out.active) {
        // Real Auto-GCAS: roll upright BEFORE pulling hard so inverted dives never pull into terrain!
        const bool needRoll = std::abs(phi) > 22.0 * kDeg;
        out.rollingWingsLevel = needRoll;

        out.accelCommand.throttle = 1.0;
        out.accelCommand.longitudinalMs2 = kHold;
        out.accelCommand.rollRateRadS = std::clamp(-3.0 * phi, -rollRate, rollRate);
        out.accelCommand.loadFactorG = needRoll ? 1.2 : (gamma0 < 15.0 * kDeg ? pullG : 2.2);

        out.attitudeCommand.rollRad = 0.0;
        out.attitudeCommand.pitchRad = needRoll ? std::max(state.eulerRad[1], 0.0) : (18.0 * kDeg);
        out.attitudeCommand.headingRad = kHold;
        out.attitudeCommand.maxBankRad = 15.0 * kDeg;
        out.attitudeCommand.throttle = 1.0;
        out.attitudeCommand.airspeedMs = kHold;
    }

    return out;
}

AgcasStatus evaluateTerrainAvoidance(const sim::VehicleState& state, const AgcasConfig& cfg,
                                     const sim::GroundProvider* ground, bool previouslyActive) noexcept {
    if (!ground) {
        return evaluateTerrainAvoidance(state, cfg, TerrainElevationFn{}, previouslyActive);
    }
    return evaluateTerrainAvoidance(
        state, cfg,
        [ground](double lat, double lon) { return ground->pointHeightAboveEllipsoidM(lat, lon); },
        previouslyActive);
}

// ============================================================================
// fsim.fa/collision_avoidance
// ============================================================================

CollisionAvoidanceStatus evaluateCollisionAvoidance(std::uint32_t ownId, const sim::VehicleState& own,
                                                    const std::vector<TrafficTarget>& traffic,
                                                    const CollisionAvoidanceConfig& cfg) noexcept {
    CollisionAvoidanceStatus out{};
    const double ownSpeed = std::max(own.airspeedTrueMs, std::hypot(own.velocityNedMs[0], own.velocityNedMs[1]));
    const double ownHdg = own.eulerRad[2];
    out.commandedHeadingRad = ownHdg;
    out.commandedVerticalSpeedMs = 0.0;
    out.safeCommand = VelocityCommand{std::max(ownSpeed, 30.0), 0.0, ownHdg, kHold, kHold, kHold};

    if (own.onGround) return out;

    double bestT = cfg.lookaheadS + 1.0;
    const TrafficTarget* worstTarget = nullptr;
    double worstCpaH = 1e9, worstCpaV = 1e9, worstCurR = 1e9;
    double worstRelN = 0.0, worstRelE = 0.0, worstRelAlt = 0.0;

    for (const TrafficTarget& t : traffic) {
        if (t.id == ownId || t.state.onGround) continue;
        // Relative position of intruder wrt ownship (NED: +N, +E, +Up)
        double rN = 0.0, rE = 0.0;
        geo::localNorthEastM(own.latitudeRad, own.longitudeRad, t.state.latitudeRad, t.state.longitudeRad, rN, rE);
        const double rU = t.state.altitudeMslM - own.altitudeMslM;
        const double curR = std::hypot(std::hypot(rN, rE), rU);

        // Relative velocity of intruder wrt ownship
        const double vN = t.state.velocityNedMs[0] - own.velocityNedMs[0];
        const double vE = t.state.velocityNedMs[1] - own.velocityNedMs[1];
        const double vU = -(t.state.velocityNedMs[2] - own.velocityNedMs[2]);

        const double vSq = vN * vN + vE * vE + vU * vU;
        const double tCpa = vSq > 1e-4 ? std::clamp(-(rN * vN + rE * vE + rU * vU) / vSq, 0.0, cfg.lookaheadS) : 0.0;

        const double cpaN = rN + vN * tCpa;
        const double cpaE = rE + vE * tCpa;
        const double cpaU = rU + vU * tCpa;
        const double cpaH = std::hypot(cpaN, cpaE);
        const double cpaV = std::abs(cpaU);

        const bool conflict = (cpaH < cfg.horizontalSepM && cpaV < cfg.verticalSepM);
        if (conflict && tCpa < bestT) {
            bestT = tCpa;
            worstTarget = &t;
            worstCpaH = cpaH;
            worstCpaV = cpaV;
            worstCurR = curR;
            worstRelN = rN;
            worstRelE = rE;
            worstRelAlt = rU;
        }
    }

    if (!worstTarget) return out;

    out.active = true;
    out.intruderId = worstTarget->id;
    out.timeToCpaS = bestT;
    out.cpaHorizontalM = worstCpaH;
    out.cpaVerticalM = worstCpaV;
    out.currentRangeM = worstCurR;

    // Deterministic complementary vertical escape (TCAS RA convention):
    // If ownship is above intruder (or exact tie with higher ID), climb; otherwise descend (above floor).
    const bool climb = (worstRelAlt < -1.0) || (std::abs(worstRelAlt) <= 1.0 && ownId > worstTarget->id) ||
                       (own.altitudeAglM < cfg.minTerrainAglM + 80.0);
    const double escVz = climb ? std::abs(cfg.escapeVerticalSpeedMs) : -std::abs(cfg.escapeVerticalSpeedMs);

    // ICAO Annex 2 right-of-way lateral escape:
    // - Head-on (|relBearing| < 0.2*pi): BOTH aircraft turn RIGHT (+1).
    // - Intruder to starboard (0 < relBearing <= 0.75*pi): break LEFT (-1) away from intruder.
    // - Intruder to port (relBearing < 0) or aft: break RIGHT (+1) away from intruder.
    const double bearingToIntruder = std::atan2(worstRelE, worstRelN);
    const double relBearing = geo::wrapPi(bearingToIntruder - ownHdg);
    const double turnSign = (relBearing > 0.0 && relBearing <= 0.75 * kPi) ? -1.0 : +1.0;
    const double rightOfWaySign = (std::abs(relBearing) < 0.2 * kPi) ? +1.0 : turnSign;
    const double escHdg = geo::wrapTwoPi(ownHdg + rightOfWaySign * std::abs(cfg.escapeTurnRad));

    out.commandedHeadingRad = escHdg;
    out.commandedVerticalSpeedMs = escVz;
    out.safeCommand.airspeedMs = std::max(ownSpeed, 30.0);
    out.safeCommand.headingRad = escHdg;
    out.safeCommand.verticalSpeedMs = escVz;
    return out;
}

// ============================================================================
// SafetySupervisor
// ============================================================================

SafetyIntervention SafetySupervisor::filter(std::uint32_t ownId, const sim::VehicleState& state,
                                            const Command& nominal, const std::vector<TrafficTarget>& traffic,
                                            const TerrainElevationFn& terrainFn) noexcept {
    SafetyIntervention res{};
    res.output = nominal;

    // Priority 1: AGCAS Terrain Avoidance (prevents CFIT above all else)
    if (enableAgcas) {
        res.agcas = evaluateTerrainAvoidance(state, agcas, terrainFn, agcasLatched_);
        agcasLatched_ = res.agcas.active;
        if (res.agcas.active) {
            res.intervened = true;
            res.agcasActive = true;
            res.output = res.agcas.accelCommand;
            return res;
        }
    }

    // Priority 2: Air-to-Air Collision Avoidance
    if (enableCollisionAvoidance && !traffic.empty()) {
        res.collision = evaluateCollisionAvoidance(ownId, state, traffic, collision);
        if (res.collision.active) {
            res.intervened = true;
            res.collisionActive = true;
            res.output = res.collision.safeCommand;
            return res;
        }
    }

    // Priority 3: Geofence Keep-In / Keep-Out Boundary Protection
    if (enableGeofence && !geofence.zones.empty()) {
        const auto* velNom = std::get_if<VelocityCommand>(&nominal);
        res.geofence = evaluateGeofence(state, geofence, velNom);
        if (res.geofence.active) {
            res.intervened = true;
            res.geofenceActive = true;
            res.output = res.geofence.safeCommand;
            return res;
        }
    }

    return res;
}

// ============================================================================
// fsim.setting/{lights,transponder,rf_transmit,iff,lost_comm}
// ============================================================================

bool TransponderSetting::squawkValid() const noexcept {
    return isOctal4(squawkOctal);
}

bool RfTransmitSetting::radarAllowed() const noexcept {
    return emcon <= EmconLevel::Reduced && radarTx;
}

bool RfTransmitSetting::datalinkAllowed() const noexcept {
    return emcon <= EmconLevel::Reduced && datalinkTx;
}

bool RfTransmitSetting::commsAllowed() const noexcept {
    return emcon <= EmconLevel::Reduced && commsTx;
}

bool RfTransmitSetting::ecmAllowed() const noexcept {
    return emcon == EmconLevel::Unrestricted && ecmTx;
}

bool IffSetting::effectiveReply(const RfTransmitSetting& rf) const noexcept {
    if (!replyEnabled) return false;
    if (inhibitUnderEmcon && rf.emcon >= EmconLevel::ReceiveOnly) return false;
    return true;
}

bool AntennasSetting::txAllowed(const RfTransmitSetting& rf) const noexcept {
    if (!rf.commsAllowed() && !rf.datalinkAllowed()) return false;
    if (channels.empty()) return satcomEnabled || datalinkUpperActive || datalinkLowerActive;
    for (const AntennaChannel& ch : channels) {
        if (ch.enabled && ch.pointingMode != AntennaPointingMode::Stowed && ch.txPowerW > 0.0) return true;
    }
    return false;
}

bool RadioSetting::effectiveTx(const RfTransmitSetting& rf) const noexcept {
    if (!txEnabled || !rf.commsAllowed()) return false;
    if (channels.empty()) return true;
    for (const RadioChannel& ch : channels) {
        if (ch.txEnabled && ch.txPowerW > 0.0) return true;
    }
    return false;
}

double CommAllocationSetting::allocatedBandwidthKbps() const noexcept {
    double sum = 0.0;
    for (const CommLinkAllocation& a : allocations) {
        if (std::isfinite(a.bandwidthKbps) && a.bandwidthKbps > 0.0) sum += a.bandwidthKbps;
    }
    return sum;
}

bool SurvivabilitySetting::effectiveEcmActive(const RfTransmitSetting& rf) const noexcept {
    return rf.ecmAllowed() && (towedDecoyEnabled || posture == SignaturePosture::FullCombat);
}

bool validateVehicleSettings(const VehicleSettings& s, std::string* errorOut) {
    auto fail = [&](const char* msg) {
        if (errorOut) *errorOut = msg;
        return false;
    };
    if (!std::isfinite(s.lights.formationIntensity01) ||
        s.lights.formationIntensity01 < 0.0 || s.lights.formationIntensity01 > 1.0) {
        return fail("lights.formationIntensity01 out of [0, 1]");
    }
    if (!s.transponder.squawkValid()) {
        return fail("transponder.squawkOctal must be 4 octal digits (0000..7777)");
    }
    if (!isOctal2(s.iff.mode1Code)) {
        return fail("iff.mode1Code must be 2 octal digits (00..77)");
    }
    if (!isOctal4(s.iff.mode2Code)) {
        return fail("iff.mode2Code must be 4 octal digits (0000..7777)");
    }
    if (!isOctal4(s.iff.mode3ACode)) {
        return fail("iff.mode3ACode must be 4 octal digits (0000..7777)");
    }
    if (!std::isfinite(s.lostComm.timeoutS) || s.lostComm.timeoutS <= 0.0) {
        return fail("lostComm.timeoutS must be > 0");
    }
    if (!std::isfinite(s.lostComm.failsafeSpeedMs) || s.lostComm.failsafeSpeedMs <= 0.0) {
        return fail("lostComm.failsafeSpeedMs must be > 0");
    }
    // fsim.setting/antennas
    for (const AntennaChannel& ch : s.antennas.channels) {
        if (!std::isfinite(ch.azimuthRad) || !std::isfinite(ch.elevationRad) ||
            std::abs(ch.elevationRad) > 0.5 * kPi + 1e-6) {
            return fail("antennas channel pointing angles out of range");
        }
        if (!std::isfinite(ch.gainDbi) || ch.gainDbi < -30.0 || ch.gainDbi > 60.0) {
            return fail("antennas channel gainDbi out of [-30, 60]");
        }
        if (!std::isfinite(ch.txPowerW) || ch.txPowerW < 0.0 || ch.txPowerW > 5000.0) {
            return fail("antennas channel txPowerW out of [0, 5000]");
        }
    }
    // fsim.setting/radio
    if (!std::isfinite(s.radio.primaryFrequencyMhz) || s.radio.primaryFrequencyMhz < 30.0 || s.radio.primaryFrequencyMhz > 30000.0) {
        return fail("radio.primaryFrequencyMhz out of [30, 30000]");
    }
    if (!std::isfinite(s.radio.guardFrequencyMhz) || s.radio.guardFrequencyMhz < 30.0 || s.radio.guardFrequencyMhz > 30000.0) {
        return fail("radio.guardFrequencyMhz out of [30, 30000]");
    }
    for (const RadioChannel& ch : s.radio.channels) {
        if (!std::isfinite(ch.frequencyMhz) || ch.frequencyMhz < 30.0 || ch.frequencyMhz > 30000.0) {
            return fail("radio channel frequencyMhz out of [30, 30000]");
        }
        if (!std::isfinite(ch.txPowerW) || ch.txPowerW < 0.0 || ch.txPowerW > 2000.0) {
            return fail("radio channel txPowerW out of [0, 2000]");
        }
    }
    // fsim.setting/comm_allocation
    if (!std::isfinite(s.commAllocation.totalBandwidthBudgetKbps) || s.commAllocation.totalBandwidthBudgetKbps <= 0.0) {
        return fail("commAllocation.totalBandwidthBudgetKbps must be > 0");
    }
    for (const CommLinkAllocation& a : s.commAllocation.allocations) {
        if (a.priority > 15u) return fail("commAllocation priority out of [0, 15]");
        if (!std::isfinite(a.bandwidthKbps) || a.bandwidthKbps < 0.0) return fail("commAllocation bandwidthKbps must be >= 0");
        if (!std::isfinite(a.maxLatencyMs) || a.maxLatencyMs <= 0.0) return fail("commAllocation maxLatencyMs must be > 0");
        if (!std::isfinite(a.dutyCycle01) || a.dutyCycle01 < 0.0 || a.dutyCycle01 > 1.0) return fail("commAllocation dutyCycle01 out of [0, 1]");
    }
    if (s.commAllocation.allocatedBandwidthKbps() > s.commAllocation.totalBandwidthBudgetKbps + 1e-6) {
        return fail("commAllocation allocated bandwidth exceeds totalBandwidthBudgetKbps");
    }
    // fsim.setting/survivability
    if (!std::isfinite(s.survivability.minSafeThreatRangeM) || s.survivability.minSafeThreatRangeM < 0.0) {
        return fail("survivability.minSafeThreatRangeM must be >= 0");
    }
    if (!std::isfinite(s.survivability.autoDispensePkThreshold01) ||
        s.survivability.autoDispensePkThreshold01 < 0.0 || s.survivability.autoDispensePkThreshold01 > 1.0) {
        return fail("survivability.autoDispensePkThreshold01 out of [0, 1]");
    }
    if (errorOut) errorOut->clear();
    return true;
}

namespace {

struct SettingsKey {
    const WorldView* world = nullptr;
    std::uint32_t vehicleId = 0;

    bool operator<(const SettingsKey& o) const noexcept {
        if (world != o.world) return world < o.world;
        return vehicleId < o.vehicleId;
    }
};

std::mutex& settingsMutex() noexcept {
    static std::mutex m;
    return m;
}

std::map<SettingsKey, VehicleSettings>& settingsMap() {
    static std::map<SettingsKey, VehicleSettings> m;
    return m;
}

} // namespace

bool setVehicleSettings(const WorldView* world, std::uint32_t vehicleId, const VehicleSettings& settings,
                        std::string* errorOut) {
    if (!validateVehicleSettings(settings, errorOut)) return false;
    std::lock_guard<std::mutex> lock(settingsMutex());
    settingsMap()[SettingsKey{world, vehicleId}] = settings;
    return true;
}

VehicleSettings vehicleSettings(const WorldView* world, std::uint32_t vehicleId) {
    std::lock_guard<std::mutex> lock(settingsMutex());
    const auto& m = settingsMap();
    if (const auto it = m.find(SettingsKey{world, vehicleId}); it != m.end()) return it->second;
    if (world != nullptr) {
        if (const auto fb = m.find(SettingsKey{nullptr, vehicleId}); fb != m.end()) return fb->second;
    }
    return VehicleSettings{};
}

void clearVehicleSettings(const WorldView* world, std::uint32_t vehicleId) noexcept {
    std::lock_guard<std::mutex> lock(settingsMutex());
    settingsMap().erase(SettingsKey{world, vehicleId});
}

} // namespace fsim::control
