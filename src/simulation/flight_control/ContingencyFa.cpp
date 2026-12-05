#include "simulation/flight_control/ContingencyFa.h"

#include "foundation/core/Geodesy.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace fsim::control {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

struct VehicleKey {
    const WorldView* world = nullptr;
    std::uint32_t vehicleId = 0;

    bool operator<(const VehicleKey& o) const noexcept {
        if (world != o.world) return world < o.world;
        return vehicleId < o.vehicleId;
    }
};

constexpr std::uint8_t contingencyBit(Contingency c) noexcept {
    return c == Contingency::Normal ? 0u : static_cast<std::uint8_t>(1u << static_cast<unsigned>(c));
}

Contingency highestFromMask(std::uint8_t mask) noexcept {
    if (mask & contingencyBit(Contingency::FlightCritical)) return Contingency::FlightCritical;
    if (mask & contingencyBit(Contingency::LostComms)) return Contingency::LostComms;
    if (mask & contingencyBit(Contingency::MissionCritical)) return Contingency::MissionCritical;
    return Contingency::Normal;
}

std::mutex& contingencyMutex() noexcept {
    static std::mutex m;
    return m;
}

std::map<VehicleKey, std::uint8_t>& contingencyMap() {
    static std::map<VehicleKey, std::uint8_t> map;
    return map;
}

std::map<VehicleKey, std::vector<VehicleFault>>& faultMap() {
    static std::map<VehicleKey, std::vector<VehicleFault>> map;
    return map;
}

std::map<VehicleKey, LaunchDivertTarget>& launchDivertTargetMap() {
    static std::map<VehicleKey, LaunchDivertTarget> map;
    return map;
}

struct LaunchDivertInstance {
    LaunchDivertTarget target{};
    double distToTargetM = 1e9;
    double initialDistM = 1e9;
    bool done = false;
    bool stopping = false;
    double stoppedS = 0.0;
    double lastS = -1.0;
};

std::mutex& launchDivertMutex() noexcept {
    static std::mutex m;
    return m;
}

std::unordered_map<const LaunchBehavior*, LaunchDivertInstance>& launchDivertInstances() {
    static std::unordered_map<const LaunchBehavior*, LaunchDivertInstance> map;
    return map;
}

std::uint8_t lookupContingencyMaskLocked(const WorldView* world, std::uint32_t vehicleId) noexcept {
    const auto& map = contingencyMap();
    if (const auto it = map.find(VehicleKey{world, vehicleId}); it != map.end()) return it->second;
    if (world != nullptr) {
        if (const auto it = map.find(VehicleKey{nullptr, vehicleId}); it != map.end()) return it->second;
    }
    return 0u;
}

} // namespace

// ============================================================================
// Vehicle Contingency Registry
// ============================================================================

void setVehicleContingency(const WorldView* world, std::uint32_t vehicleId, Contingency level) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    if (level == Contingency::Normal) {
        contingencyMap().erase(VehicleKey{world, vehicleId});
        return;
    }
    contingencyMap()[VehicleKey{world, vehicleId}] = contingencyBit(level);
}

void setVehicleContingencyFlag(const WorldView* world, std::uint32_t vehicleId, Contingency flag, bool active) noexcept {
    if (flag == Contingency::Normal) return;
    std::lock_guard<std::mutex> lock(contingencyMutex());
    const VehicleKey key{world, vehicleId};
    std::uint8_t& mask = contingencyMap()[key];
    const std::uint8_t bit = contingencyBit(flag);
    if (active) mask = static_cast<std::uint8_t>(mask | bit);
    else mask = static_cast<std::uint8_t>(mask & ~bit);
    if (mask == 0u) contingencyMap().erase(key);
}

Contingency vehicleContingency(const WorldView* world, std::uint32_t vehicleId) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    return highestFromMask(lookupContingencyMaskLocked(world, vehicleId));
}

bool hasVehicleContingency(const WorldView* world, std::uint32_t vehicleId, Contingency flag) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    const std::uint8_t mask = lookupContingencyMaskLocked(world, vehicleId);
    if (flag == Contingency::Normal) return mask == 0u;
    return (mask & contingencyBit(flag)) != 0u;
}

void clearVehicleContingency(const WorldView* world, std::uint32_t vehicleId) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    contingencyMap().erase(VehicleKey{world, vehicleId});
}

void clearAllVehicleContingencies(const WorldView* world) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    auto& map = contingencyMap();
    for (auto it = map.begin(); it != map.end();) {
        if (it->first.world == world) it = map.erase(it);
        else ++it;
    }
}

// ============================================================================
// fsim.fault & fsim.fa/faults
// ============================================================================

const char* faultKindName(FaultKind kind) noexcept {
    switch (kind) {
    case FaultKind::None: return "none";
    case FaultKind::EngineFailure: return "engine_failure";
    case FaultKind::EngineFire: return "engine_fire";
    case FaultKind::HydraulicFailure: return "hydraulic_failure";
    case FaultKind::ElectricalFailure: return "electrical_failure";
    case FaultKind::FlightControlDegraded: return "flight_control_degraded";
    case FaultKind::SensorDegraded: return "sensor_degraded";
    case FaultKind::NavigationLoss: return "navigation_loss";
    case FaultKind::FuelLeak: return "fuel_leak";
    case FaultKind::CommsFailure: return "comms_failure";
    case FaultKind::GearFailure: return "gear_failure";
    case FaultKind::WeaponBayFault: return "weapon_bay_fault";
    }
    return "unknown";
}

const char* faultSeverityName(FaultSeverity severity) noexcept {
    switch (severity) {
    case FaultSeverity::Advisory: return "advisory";
    case FaultSeverity::Caution: return "caution";
    case FaultSeverity::MissionCritical: return "mission_critical";
    case FaultSeverity::FlightCritical: return "flight_critical";
    }
    return "advisory";
}

void injectVehicleFault(const WorldView* world, std::uint32_t vehicleId, const VehicleFault& fault) {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    auto& list = faultMap()[VehicleKey{world, vehicleId}];
    for (auto& existing : list) {
        if (fault.faultId != 0 && existing.faultId == fault.faultId) {
            existing = fault;
            return;
        }
    }
    list.push_back(fault);
}

bool clearVehicleFault(const WorldView* world, std::uint32_t vehicleId, std::uint32_t faultId) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    const auto it = faultMap().find(VehicleKey{world, vehicleId});
    if (it == faultMap().end()) return false;
    auto& list = it->second;
    const auto prev = list.size();
    list.erase(std::remove_if(list.begin(), list.end(),
                              [faultId](const VehicleFault& f) { return f.faultId == faultId; }),
               list.end());
    if (list.empty()) faultMap().erase(it);
    return list.size() != prev;
}

void clearAllVehicleFaults(const WorldView* world, std::uint32_t vehicleId) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    faultMap().erase(VehicleKey{world, vehicleId});
}

std::vector<VehicleFault> activeVehicleFaults(const WorldView* world, std::uint32_t vehicleId) {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    const auto& map = faultMap();
    const auto it = map.find(VehicleKey{world, vehicleId});
    if (it != map.end()) return it->second;
    if (world != nullptr) {
        if (const auto fb = map.find(VehicleKey{nullptr, vehicleId}); fb != map.end()) return fb->second;
    }
    return {};
}

FaultResponse evaluateFaultResponse(const std::vector<VehicleFault>& faults, bool hasReachableAirfield) noexcept {
    FaultResponse res{};
    bool totalPropulsionLoss = false;
    bool flightControlCritical = false;

    for (const VehicleFault& f : faults) {
        if (!f.active || f.kind == FaultKind::None) continue;
        ++res.activeFaultCount;
        if (static_cast<std::uint8_t>(f.severity) > static_cast<std::uint8_t>(res.highestSeverity)) {
            res.highestSeverity = f.severity;
        }
        res.thrustScale = std::min(res.thrustScale, std::clamp(f.thrustScale, 0.0, 1.0));
        res.maxBankScale = std::min(res.maxBankScale, std::clamp(f.maxBankScale, 0.2, 1.0));
        res.maxLoadFactorScale = std::min(res.maxLoadFactorScale, std::clamp(f.maxLoadFactorScale, 0.25, 1.0));

        if (f.kind == FaultKind::WeaponBayFault) res.inhibitStoresRelease = true;
        if (f.kind == FaultKind::FuelLeak) res.fuelLeakFaultActive = true;
        if (f.kind == FaultKind::CommsFailure) res.commsFaultActive = true;
        if ((f.kind == FaultKind::EngineFailure || f.kind == FaultKind::EngineFire) && f.thrustScale <= 0.05) {
            totalPropulsionLoss = true;
        }
        if ((f.kind == FaultKind::FlightControlDegraded || f.kind == FaultKind::HydraulicFailure) &&
            f.severity == FaultSeverity::FlightCritical) {
            flightControlCritical = true;
            res.maxBankScale = std::min(res.maxBankScale, 0.55);
            res.maxLoadFactorScale = std::min(res.maxLoadFactorScale, 0.55);
        }
    }

    if (res.activeFaultCount == 0) return res;

    if (res.highestSeverity == FaultSeverity::FlightCritical) {
        res.contingency = Contingency::FlightCritical;
        res.inhibitStoresRelease = true;
        if ((totalPropulsionLoss || flightControlCritical) && !hasReachableAirfield) {
            res.action = FaultResponseAction::HardDitch;
        } else {
            res.action = FaultResponseAction::EmergencyDivert;
        }
    } else if (res.commsFaultActive) {
        res.contingency = Contingency::LostComms;
        res.action = FaultResponseAction::ActivateFailsafe;
    } else if (res.highestSeverity == FaultSeverity::MissionCritical) {
        res.contingency = Contingency::MissionCritical;
        res.action = (res.maxBankScale < 0.99 || res.maxLoadFactorScale < 0.99 || res.thrustScale < 0.99)
                         ? FaultResponseAction::DegradeEnvelope
                         : FaultResponseAction::ActivateFailsafe;
    } else if (res.highestSeverity == FaultSeverity::Caution) {
        res.contingency = Contingency::Normal;
        res.action = FaultResponseAction::DegradeEnvelope;
    }
    return res;
}

// ============================================================================
// fsim.fa/fuel_management
// ============================================================================

const char* fuelAlertName(FuelAlertLevel level) noexcept {
    switch (level) {
    case FuelAlertLevel::Normal: return "normal";
    case FuelAlertLevel::Joker: return "joker";
    case FuelAlertLevel::Bingo: return "bingo";
    case FuelAlertLevel::Emergency: return "emergency";
    case FuelAlertLevel::Starved: return "starved";
    case FuelAlertLevel::AbnormalFlowLeak: return "abnormal_flow_leak";
    }
    return "normal";
}

void FuelMonitor::reset() noexcept {
    initialized_ = false;
    prevFuelKg_ = 0.0;
    prevTimeS_ = 0.0;
    smoothedLossKgS_ = 0.0;
    baselineBurnKgS_ = 0.0;
    leakAccumS_ = 0.0;
    last_ = FuelManagementStatus{};
}

FuelManagementStatus FuelMonitor::update(const sim::VehicleState& state, const NavigationReport& nav,
                                         double simTimeS, double dt, const FuelManagementConfig& cfg) noexcept {
    FuelManagementStatus st{};
    const double fuelKg = std::isfinite(nav.fuelKg) && nav.fuelKg >= 0.0 ? nav.fuelKg : std::max(0.0, state.fuelKg);
    const double capKg = (std::isfinite(nav.capacity) && nav.capacity > 0.0) ? nav.capacity : std::max(fuelKg, 1.0);
    const double frac = std::clamp(fuelKg / capKg, 0.0, 1.0);
    const double engineBurn = (std::isfinite(nav.consumption) && nav.consumption >= 0.0) ? nav.consumption : 0.0;

    double effDt = dt;
    if (!(effDt > 0.0) && initialized_) effDt = std::max(0.0, simTimeS - prevTimeS_);

    if (!initialized_) {
        initialized_ = true;
        prevFuelKg_ = fuelKg;
        prevTimeS_ = simTimeS;
        smoothedLossKgS_ = engineBurn;
        baselineBurnKgS_ = engineBurn;
    } else if (effDt > 1e-6) {
        const double instLoss = std::max(0.0, (prevFuelKg_ - fuelKg) / effDt);
        const double alpha = std::clamp(effDt / 0.5, 0.15, 1.0);
        smoothedLossKgS_ += alpha * (instLoss - smoothedLossKgS_);
        prevFuelKg_ = fuelKg;
        prevTimeS_ = simTimeS;
    }

    const double expectedFlow = std::isfinite(cfg.expectedNominalFlowKgS)
                                    ? std::max(0.0, cfg.expectedNominalFlowKgS)
                                    : (engineBurn > 1e-4 ? engineBurn : baselineBurnKgS_);
    const double unexplained = std::max(0.0, smoothedLossKgS_ - expectedFlow);
    const bool abnormalBurn = (expectedFlow > 1e-4 && smoothedLossKgS_ >= cfg.abnormalFlowRatio * expectedFlow) ||
                              (std::isfinite(cfg.expectedNominalFlowKgS) && cfg.expectedNominalFlowKgS > 1e-4 &&
                               engineBurn >= cfg.abnormalFlowRatio * cfg.expectedNominalFlowKgS);
    const bool leakingNow = (unexplained >= cfg.leakThresholdKgS) || abnormalBurn;

    if (leakingNow) {
        leakAccumS_ += std::max(effDt, 0.0);
    } else {
        leakAccumS_ = std::max(0.0, leakAccumS_ - 0.5 * std::max(effDt, 0.0));
        if (engineBurn > 1e-4) {
            const double beta = std::clamp(effDt / 5.0, 0.02, 0.25);
            baselineBurnKgS_ = baselineBurnKgS_ > 1e-4 ? (baselineBurnKgS_ + beta * (engineBurn - baselineBurnKgS_)) : engineBurn;
        }
    }

    const double jokerKg = std::isfinite(cfg.jokerFuelKg) ? cfg.jokerFuelKg : (cfg.jokerFuelFraction * capKg);
    const double bingoKg = std::isfinite(cfg.bingoFuelKg) ? cfg.bingoFuelKg : (cfg.bingoFuelFraction * capKg);
    const double emergKg = std::isfinite(cfg.emergencyFuelKg)
                               ? cfg.emergencyFuelKg
                               : std::max(cfg.emergencyFuelFraction * capKg, std::isfinite(nav.reserve) ? nav.reserve : 0.0);

    st.fuelKg = fuelKg;
    st.capacityKg = capKg;
    st.fuelFraction = frac;
    st.measuredLossRateKgS = smoothedLossKgS_;
    st.engineBurnRateKgS = engineBurn;
    st.unexplainedLeakKgS = unexplained;
    st.playtimeS = nav.playtimeS;

    const double effDrain = std::max(smoothedLossKgS_, engineBurn);
    const double calcEndurance = !(fuelKg > 0.0) ? 0.0 : (effDrain > 1e-5 ? fuelKg / effDrain : std::numeric_limits<double>::infinity());
    st.enduranceS = (std::isfinite(nav.enduranceS) && nav.enduranceS >= 0.0) ? std::min(nav.enduranceS, calcEndurance) : calcEndurance;

    const bool starved = nav.starved || fuelKg <= 1e-3;
    st.leakDetected = leakAccumS_ >= std::max(cfg.leakConfirmDurationS, 0.0);
    st.lowFuelEmergency = starved || fuelKg <= emergKg;
    st.bingoReached = st.lowFuelEmergency || fuelKg <= bingoKg;
    st.jokerReached = st.bingoReached || fuelKg <= jokerKg;
    st.enduranceAlert = st.lowFuelEmergency || (std::isfinite(st.enduranceS) && st.enduranceS <= cfg.minEnduranceAlertS);

    if (starved) {
        st.level = FuelAlertLevel::Starved;
        st.recommendedContingency = Contingency::FlightCritical;
        st.recommendDivert = true;
    } else if (st.lowFuelEmergency) {
        st.level = FuelAlertLevel::Emergency;
        st.recommendedContingency = Contingency::FlightCritical;
        st.recommendDivert = true;
    } else if (st.leakDetected) {
        st.level = FuelAlertLevel::AbnormalFlowLeak;
        st.recommendedContingency = Contingency::FlightCritical;
        st.recommendDivert = true;
    } else if (st.bingoReached) {
        st.level = FuelAlertLevel::Bingo;
        st.recommendedContingency = Contingency::FlightCritical;
        st.recommendDivert = true;
    } else if (st.jokerReached || st.enduranceAlert) {
        st.level = FuelAlertLevel::Joker;
        st.recommendedContingency = Contingency::MissionCritical;
        st.recommendDivert = false;
    } else {
        st.level = FuelAlertLevel::Normal;
        st.recommendedContingency = Contingency::Normal;
        st.recommendDivert = false;
    }

    last_ = st;
    return st;
}

// ============================================================================
// fsim.fa/lost_link
// ============================================================================

void LostLinkMonitor::reset(double initialSimTimeS) noexcept {
    lastHeartbeatS_ = initialSimTimeS;
    initialized_ = true;
    last_ = LostLinkStatus{};
    last_.lastHeartbeatS = initialSimTimeS;
}

void LostLinkMonitor::recordHeartbeat(double simTimeS) noexcept {
    lastHeartbeatS_ = simTimeS;
    initialized_ = true;
}

LostLinkStatus LostLinkMonitor::update(const sim::VehicleState& state, double simTimeS,
                                       const LostCommSetting& setting, bool linkAvailable) {
    if (!initialized_) reset(simTimeS);
    if (linkAvailable) lastHeartbeatS_ = simTimeS;

    LostLinkStatus st{};
    st.lastHeartbeatS = lastHeartbeatS_;
    st.elapsedWithoutLinkS = std::max(0.0, simTimeS - lastHeartbeatS_);
    st.executedPolicy = setting.policy;

    if (linkAvailable || st.elapsedWithoutLinkS <= 1e-6) {
        st.state = LostLinkState::Connected;
        st.active = false;
        st.contingency = Contingency::Normal;
        last_ = st;
        return st;
    }

    if (!setting.isTriggered(lastHeartbeatS_, simTimeS)) {
        st.state = LostLinkState::Degraded;
        st.active = false;
        st.contingency = Contingency::Normal;
        last_ = st;
        return st;
    }

    st.state = LostLinkState::LostLink;
    st.active = true;
    st.contingency = Contingency::LostComms;

    switch (setting.policy) {
    case LostCommPolicy::ContinueMission:
        st.hasActionCommand = false;
        break;
    case LostCommPolicy::HoldAndWait:
    case LostCommPolicy::ClimbAndLoiter: {
        PatternCommand pat{};
        pat.pattern = static_cast<double>(PatternKind::Orbit);
        pat.latitudeRad = state.latitudeRad;
        pat.longitudeRad = state.longitudeRad;
        pat.altitudeM = std::max(state.altitudeMslM, setting.failsafeAltitudeMslM);
        pat.altitudeReference = static_cast<double>(AltitudeReference::Msl);
        pat.speed = setting.failsafeSpeedMs;
        pat.speedReference = static_cast<double>(SpeedReference::TrueAirspeed);
        pat.clockwise = 1.0;
        st.actionCommand = pat;
        st.hasActionCommand = true;
        break;
    }
    case LostCommPolicy::ReturnToBase: {
        RouteCommand rc{};
        rc.projection = static_cast<double>(Projection::GreatCircle);
        rc.end = static_cast<double>(EndBehavior::Loiter);
        Waypoint rtb{};
        rtb.latitudeRad = setting.returnLatRad;
        rtb.longitudeRad = setting.returnLonRad;
        rtb.altitudeM = setting.failsafeAltitudeMslM;
        rtb.altitudeReference = static_cast<double>(AltitudeReference::Msl);
        rtb.speed = setting.failsafeSpeedMs;
        rtb.speedReference = static_cast<double>(SpeedReference::TrueAirspeed);
        rtb.id = 9001u;
        st.actionCommand = rc;
        st.actionWaypoints = {rtb};
        st.hasActionCommand = true;
        break;
    }
    case LostCommPolicy::CarrierDelta: {
        BehaviorCommand cmd{};
        cmd.id = "recovery";
        cmd.params["carrier_mode"] = 2.0; // CarrierRecoveryMode::Delta
        cmd.params["altitude_m"] = setting.failsafeAltitudeMslM;
        st.actionCommand = cmd;
        st.hasActionCommand = true;
        break;
    }
    }

    last_ = st;
    return st;
}

// ============================================================================
// fsim.fa/emergency_divert
// ============================================================================

bool selectEmergencyDivertAirfield(const sim::VehicleState& state,
                                   const std::vector<Airfield>& airfields,
                                   DivertAirfieldCandidate& out,
                                   double minRunwayLengthM,
                                   double availableFuelKg,
                                   double fuelBurnKgPerM) noexcept {
    bool foundAny = false;
    DivertAirfieldCandidate best{};

    for (const Airfield& af : airfields) {
        for (const Runway& r : af.runways) {
            const RunwayPoint& pt = !isHold(r.landing.threshold.latitudeRad) ? r.landing.threshold
                                  : !isHold(r.landing.start.latitudeRad)     ? r.landing.start
                                                                             : r.takeoff.start;
            if (isHold(pt.latitudeRad) || isHold(pt.longitudeRad)) continue;

            double rwyLen = r.availableLengthM;
            double rwyDir = r.directionRad;
            const RunwayPoint& lim = !isHold(r.landing.limit.latitudeRad) ? r.landing.limit : r.takeoff.limit;
            if (!isHold(lim.latitudeRad) && !isHold(lim.longitudeRad)) {
                if (isHold(rwyLen)) rwyLen = geo::distanceM(pt.latitudeRad, pt.longitudeRad, lim.latitudeRad, lim.longitudeRad);
                if (isHold(rwyDir)) rwyDir = geo::bearingRad(pt.latitudeRad, pt.longitudeRad, lim.latitudeRad, lim.longitudeRad);
            }
            if (isHold(rwyLen)) rwyLen = 2000.0;
            if (isHold(rwyDir)) rwyDir = 0.0;
            if (rwyLen < minRunwayLengthM) continue;

            const double dist = geo::distanceM(state.latitudeRad, state.longitudeRad, pt.latitudeRad, pt.longitudeRad);
            const double brg = geo::wrapTwoPi(geo::bearingRad(state.latitudeRad, state.longitudeRad, pt.latitudeRad, pt.longitudeRad));
            const double fieldElevM = isHold(pt.altitudeM) ? 0.0 : pt.altitudeM;
            const double estFuel = std::max(0.0, fuelBurnKgPerM) * dist;
            bool reach = false;
            if (availableFuelKg <= 1e-3) {
                // Fuel-starved engine-out: evaluate physical aerodynamic glide-ratio reachability (conservative L/D = 9).
                constexpr double kConservativeGlideRatio = 9.0;
                const double heightMarginM = std::max(0.0, state.altitudeMslM - (fieldElevM + 150.0));
                reach = (dist <= heightMarginM * kConservativeGlideRatio);
            } else if (fuelBurnKgPerM > 1e-9) {
                reach = (estFuel <= availableFuelKg);
            } else {
                // Non-zero fuel with no measured burn rate yet: conservative upper-bound burn floor (0.008 kg/m ~ 125 km/t).
                reach = (dist * 0.008 <= availableFuelKg);
            }

            const bool better = !foundAny ||
                                (reach && !best.reachable) ||
                                (reach == best.reachable && dist < best.distanceM);
            if (better) {
                foundAny = true;
                best.airfieldId = af.id;
                best.runwayId = r.id;
                best.icao = af.icao;
                best.latitudeRad = pt.latitudeRad;
                best.longitudeRad = pt.longitudeRad;
                best.elevationM = isHold(pt.altitudeM) ? 0.0 : pt.altitudeM;
                best.runwayHeadingRad = geo::wrapTwoPi(rwyDir);
                best.runwayLengthM = rwyLen;
                best.distanceM = dist;
                best.bearingRad = brg;
                best.estimatedFuelKg = estFuel;
                best.reachable = reach;
            }
        }
    }

    if (!foundAny) return false;
    out = best;
    return true;
}

EmergencyDivertPlan buildEmergencyDivertRoute(const sim::VehicleState& state,
                                              const DivertAirfieldCandidate& target,
                                              double cruiseSpeedMs) {
    EmergencyDivertPlan plan{};
    plan.valid = true;
    plan.target = target;
    plan.routeCommand.projection = static_cast<double>(Projection::GreatCircle);
    plan.routeCommand.repeat = 0.0;
    plan.routeCommand.end = static_cast<double>(EndBehavior::Loiter);
    plan.routeCommand.start = 0.0;

    const double speed = !isHold(cruiseSpeedMs) && cruiseSpeedMs > 20.0
                             ? cruiseSpeedMs
                             : std::max(state.airspeedTrueMs, 80.0);
    const double approachAltM = std::max(target.elevationM + 450.0, std::min(state.altitudeMslM, target.elevationM + 1200.0));
    const double finalAltM = target.elevationM + 200.0;

    // Entry fix 2.5 km ahead of runway threshold along reciprocal runway heading
    double iafLat = target.latitudeRad, iafLon = target.longitudeRad;
    const double recip = geo::wrapTwoPi(target.runwayHeadingRad + kPi);
    geo::destination(target.latitudeRad, target.longitudeRad, recip, 2500.0, iafLat, iafLon);

    Waypoint wpIaf{};
    wpIaf.latitudeRad = iafLat;
    wpIaf.longitudeRad = iafLon;
    wpIaf.altitudeM = approachAltM;
    wpIaf.altitudeReference = static_cast<double>(AltitudeReference::Msl);
    wpIaf.speed = speed;
    wpIaf.speedReference = static_cast<double>(SpeedReference::TrueAirspeed);
    wpIaf.kind = static_cast<double>(EndPointKind::Waypoint);
    wpIaf.waypointType = static_cast<double>(WaypointType::ApproachInitialPoint);
    wpIaf.id = 9101u;

    Waypoint wpFinal{};
    wpFinal.latitudeRad = target.latitudeRad;
    wpFinal.longitudeRad = target.longitudeRad;
    wpFinal.altitudeM = finalAltM;
    wpFinal.altitudeReference = static_cast<double>(AltitudeReference::Msl);
    wpFinal.speed = speed;
    wpFinal.speedReference = static_cast<double>(SpeedReference::TrueAirspeed);
    wpFinal.kind = static_cast<double>(EndPointKind::Waypoint);
    wpFinal.waypointType = static_cast<double>(WaypointType::ApproachFinalPoint);
    wpFinal.id = 9102u;

    plan.waypoints = {wpIaf, wpFinal};

    const double directBrg = geo::wrapTwoPi(geo::bearingRad(state.latitudeRad, state.longitudeRad, iafLat, iafLon));
    plan.immediateSteer.airspeedMs = speed;
    plan.immediateSteer.headingRad = directBrg;
    plan.immediateSteer.verticalSpeedMs = std::clamp(0.2 * (approachAltM - state.altitudeMslM), -8.0, 6.0);
    return plan;
}

// ============================================================================
// fsim.fa/failsafe_plan
// ============================================================================

FailsafePlanStatus evaluateFailsafePlan(const FailsafePlanConfig& cfg, Contingency contingency,
                                        double simTimeS, bool alreadyActivated) {
    FailsafePlanStatus st{};
    st.configured = (cfg.planId != 0) || (cfg.hasInlineFallback && !cfg.inlineFallbackPlan.waypoints.empty());
    if (!st.configured) return st;

    const bool triggers =
        (contingency == Contingency::FlightCritical && cfg.triggerOnFlightCritical) ||
        (contingency == Contingency::LostComms && cfg.triggerOnLostComms) ||
        (contingency == Contingency::MissionCritical && cfg.triggerOnMissionCritical);

    if (alreadyActivated || triggers) {
        st.activated = true;
        st.activePlanId = cfg.planId != 0 ? cfg.planId : cfg.inlineFallbackPlan.id;
        st.triggerContingency = contingency;
        st.activationTimeS = simTimeS;
        if (cfg.hasInlineFallback && !cfg.inlineFallbackPlan.waypoints.empty()) {
            st.routeCommand = cfg.inlineFallbackPlan.route;
            st.waypoints = cfg.inlineFallbackPlan.waypoints;
        }
    }
    return st;
}

// ============================================================================
// fsim.fa/contingency_management
// ============================================================================

const char* contingencyActionName(ContingencyAction action) noexcept {
    switch (action) {
    case ContingencyAction::None: return "none";
    case ContingencyAction::DegradeEnvelope: return "degrade_envelope";
    case ContingencyAction::LostLinkProcedure: return "lost_link_procedure";
    case ContingencyAction::ActivateFailsafePlan: return "activate_failsafe_plan";
    case ContingencyAction::EmergencyDivert: return "emergency_divert";
    case ContingencyAction::HardDitch: return "hard_ditch";
    }
    return "none";
}

void ContingencySupervisor::reset(double initialSimTimeS) noexcept {
    fuel_.reset();
    lostLink_.reset(initialSimTimeS);
    failsafeLatched_ = false;
    last_ = ContingencySnapshot{};
}

ContingencySnapshot ContingencySupervisor::update(const WorldView* world, std::uint32_t vehicleId,
                                                  const sim::VehicleState& state, const NavigationReport& nav,
                                                  const std::vector<Airfield>& airfields,
                                                  double simTimeS, double dt, bool linkAvailable) {
    ContingencySnapshot snap{};
    snap.fuel = fuel_.update(state, nav, simTimeS, dt, fuelConfig);
    snap.lostLink = lostLink_.update(state, simTimeS, lostCommSetting, linkAvailable);

    const double burnPerM = (state.airspeedTrueMs > 10.0 && snap.fuel.measuredLossRateKgS > 0.0)
                                ? (snap.fuel.measuredLossRateKgS / state.airspeedTrueMs)
                                : 0.0;
    DivertAirfieldCandidate cand{};
    const bool haveAirfield = selectEmergencyDivertAirfield(
        state, airfields, cand, minDivertRunwayLengthM,
        std::max(0.0, snap.fuel.fuelKg), burnPerM);

    const auto faults = activeVehicleFaults(world, vehicleId);
    snap.faults = evaluateFaultResponse(faults, haveAirfield && cand.reachable);

    // Combine contingency flags: FlightCritical > LostComms > MissionCritical > Normal
    const bool flightCrit = (nav.contingency == Contingency::FlightCritical) ||
                            (snap.fuel.recommendedContingency == Contingency::FlightCritical) ||
                            (snap.faults.contingency == Contingency::FlightCritical);
    const bool lostComms = snap.lostLink.active || (snap.faults.contingency == Contingency::LostComms);
    const bool missionCrit = (snap.fuel.recommendedContingency == Contingency::MissionCritical) ||
                             (snap.faults.contingency == Contingency::MissionCritical);

    if (flightCrit) snap.level = Contingency::FlightCritical;
    else if (lostComms) snap.level = Contingency::LostComms;
    else if (missionCrit) snap.level = Contingency::MissionCritical;
    else snap.level = Contingency::Normal;

    if (publishToRegistry) {
        setVehicleContingencyFlag(world, vehicleId, Contingency::FlightCritical, flightCrit);
        setVehicleContingencyFlag(world, vehicleId, Contingency::LostComms, lostComms);
        setVehicleContingencyFlag(world, vehicleId, Contingency::MissionCritical, missionCrit);
    }

    // Evaluate failsafe plan eligibility
    snap.failsafe = evaluateFailsafePlan(failsafeConfig, snap.level, simTimeS, failsafeLatched_);
    if (snap.failsafe.activated) failsafeLatched_ = true;

    // Priority arbitration: HardDitch > EmergencyDivert > FailsafePlan > LostLink > DegradeEnvelope
    if (snap.faults.action == FaultResponseAction::HardDitch ||
        (snap.fuel.level == FuelAlertLevel::Starved && (!haveAirfield || !cand.reachable))) {
        snap.action = ContingencyAction::HardDitch;
        Waypoint ditch{};
        double dLat = state.latitudeRad, dLon = state.longitudeRad;
        geo::destination(state.latitudeRad, state.longitudeRad, state.eulerRad[2], 3000.0, dLat, dLon);
        ditch.latitudeRad = dLat;
        ditch.longitudeRad = dLon;
        ditch.altitudeM = 0.0;
        ditch.altitudeReference = static_cast<double>(AltitudeReference::AboveGround);
        ditch.speed = std::max(state.airspeedTrueMs * 0.8, 55.0);
        ditch.speedReference = static_cast<double>(SpeedReference::TrueAirspeed);
        ditch.kind = static_cast<double>(EndPointKind::Waypoint);
        ditch.waypointType = static_cast<double>(WaypointType::HardDitch);
        ditch.id = 9999u;
        snap.hasRouteOverride = true;
        snap.routeCommand = RouteCommand{};
        snap.routeWaypoints = {ditch};
    } else if ((snap.faults.action == FaultResponseAction::EmergencyDivert || snap.fuel.recommendDivert) && haveAirfield) {
        snap.action = ContingencyAction::EmergencyDivert;
        snap.divert = buildEmergencyDivertRoute(state, cand);
        snap.hasRouteOverride = true;
        snap.routeCommand = snap.divert.routeCommand;
        snap.routeWaypoints = snap.divert.waypoints;
        snap.hasCommandOverride = true;
        snap.commandOverride = snap.divert.immediateSteer;
    } else if (snap.failsafe.activated) {
        snap.action = ContingencyAction::ActivateFailsafePlan;
        if (!snap.failsafe.waypoints.empty()) {
            snap.hasRouteOverride = true;
            snap.routeCommand = snap.failsafe.routeCommand;
            snap.routeWaypoints = snap.failsafe.waypoints;
        }
    } else if (snap.lostLink.active) {
        snap.action = ContingencyAction::LostLinkProcedure;
        if (!snap.lostLink.actionWaypoints.empty()) {
            snap.hasRouteOverride = true;
            if (const auto* rc = std::get_if<RouteCommand>(&snap.lostLink.actionCommand)) snap.routeCommand = *rc;
            snap.routeWaypoints = snap.lostLink.actionWaypoints;
        } else if (snap.lostLink.hasActionCommand) {
            snap.hasCommandOverride = true;
            snap.commandOverride = snap.lostLink.actionCommand;
        }
    } else if (snap.faults.action == FaultResponseAction::DegradeEnvelope) {
        snap.action = ContingencyAction::DegradeEnvelope;
    }

    last_ = snap;
    return snap;
}

// ============================================================================
// fsim.guidance.launch/emergency_divert
// ============================================================================

void triggerLaunchEmergencyDivert(const WorldView* world, std::uint32_t vehicleId,
                                  const LaunchDivertTarget& target) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    LaunchDivertTarget copy = target;
    copy.active = true;
    launchDivertTargetMap()[VehicleKey{world, vehicleId}] = copy;
}

bool launchEmergencyDivertTarget(const WorldView* world, std::uint32_t vehicleId,
                                 LaunchDivertTarget& out) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    const auto& map = launchDivertTargetMap();
    if (const auto it = map.find(VehicleKey{world, vehicleId}); it != map.end() && it->second.active) {
        out = it->second;
        return true;
    }
    if (world != nullptr) {
        if (const auto it = map.find(VehicleKey{nullptr, vehicleId}); it != map.end() && it->second.active) {
            out = it->second;
            return true;
        }
    }
    return false;
}

void clearLaunchEmergencyDivert(const WorldView* world, std::uint32_t vehicleId) noexcept {
    std::lock_guard<std::mutex> lock(contingencyMutex());
    launchDivertTargetMap().erase(VehicleKey{world, vehicleId});
}

namespace detail {

void attachLaunchDivert(const LaunchBehavior* owner, const ControlContext& ctx,
                        const BehaviorCommand& command) {
    const auto& s = ctx.sensed;
    LaunchDivertInstance inst{};
    inst.target.active = true;
    inst.target.airfieldId = static_cast<AirfieldId>(std::max(0.0, command.param("airfield", 0.0)));
    inst.target.runwayId = static_cast<RunwayId>(std::max(0.0, command.param("runway", 0.0)));

    if (command.params.count("divert_lat_rad") && command.params.count("divert_lon_rad")) {
        inst.target.latitudeRad = command.param("divert_lat_rad", s.latitudeRad);
        inst.target.longitudeRad = command.param("divert_lon_rad", s.longitudeRad);
    } else if (command.params.count("_start_lat") && command.params.count("_start_lon")) {
        inst.target.latitudeRad = command.param("_start_lat", s.latitudeRad);
        inst.target.longitudeRad = command.param("_start_lon", s.longitudeRad);
    } else {
        // Default reciprocal emergency return fix 4 km behind current position
        geo::destination(s.latitudeRad, s.longitudeRad, geo::wrapTwoPi(s.eulerRad[2] + kPi), 4000.0,
                         inst.target.latitudeRad, inst.target.longitudeRad);
    }
    inst.target.altitudeMslM = command.param("divert_alt_m", std::max(s.altitudeMslM, 600.0));
    inst.target.courseRad = command.param("divert_course_rad",
                                          geo::wrapTwoPi(geo::bearingRad(s.latitudeRad, s.longitudeRad,
                                                                         inst.target.latitudeRad, inst.target.longitudeRad)));
    inst.target.speedMs = command.param("divert_speed_ms", std::max(s.airspeedTrueMs, 95.0));
    inst.initialDistM = std::max(geo::distanceM(s.latitudeRad, s.longitudeRad,
                                                inst.target.latitudeRad, inst.target.longitudeRad),
                                 1.0);
    inst.distToTargetM = inst.initialDistM;
    inst.stopping = s.onGround;

    std::lock_guard<std::mutex> lock(launchDivertMutex());
    launchDivertInstances()[owner] = inst;
}

bool hasLaunchDivert(const LaunchBehavior* owner) noexcept {
    std::lock_guard<std::mutex> lock(launchDivertMutex());
    return launchDivertInstances().count(owner) != 0;
}

bool updateLaunchDivert(const LaunchBehavior* owner, const ControlContext& ctx,
                        double startLat, double startLon, double courseRad,
                        Command& out) {
    const auto& s = ctx.sensed;

    // Check whether an external mid-launch emergency divert trigger arrived for this vehicle
    LaunchDivertTarget external{};
    const bool externalTriggered = launchEmergencyDivertTarget(ctx.world, ctx.vehicleId, external);

    std::lock_guard<std::mutex> lock(launchDivertMutex());
    auto it = launchDivertInstances().find(owner);
    if (it == launchDivertInstances().end()) {
        if (!externalTriggered) return false;
        LaunchDivertInstance inst{};
        inst.target = external;
        if (inst.target.latitudeRad == 0.0 && inst.target.longitudeRad == 0.0) {
            inst.target.latitudeRad = startLat;
            inst.target.longitudeRad = startLon;
            inst.target.courseRad = geo::wrapTwoPi(courseRad + kPi);
        }
        if (inst.target.speedMs <= 10.0) inst.target.speedMs = std::max(s.airspeedTrueMs, 95.0);
        inst.initialDistM = std::max(geo::distanceM(s.latitudeRad, s.longitudeRad,
                                                    inst.target.latitudeRad, inst.target.longitudeRad),
                                     1.0);
        inst.distToTargetM = inst.initialDistM;
        inst.stopping = s.onGround;
        it = launchDivertInstances().emplace(owner, inst).first;
    }

    LaunchDivertInstance& inst = it->second;
    const double dt = inst.lastS < 0.0 ? 0.0 : std::max(s.simTime - inst.lastS, 0.0);
    inst.lastS = s.simTime;

    if (inst.stopping || s.onGround) {
        // Emergency abort on runway: idle thrust, full wheel brakes, wings level
        const double gs = std::hypot(s.velocityNedMs[0], s.velocityNedMs[1]);
        ActuatorCommand a{};
        a.throttle = 0.0;
        a.brakeLeft = a.brakeRight = 1.0;
        a.gearDown = 1.0;
        a.aileron = std::clamp(-2.0 * s.eulerRad[0] - 0.5 * s.angularRateBodyRadS[0], -1.0, 1.0);
        a.rudder = std::clamp(0.5 * s.angularRateBodyRadS[2], -1.0, 1.0);
        inst.stoppedS = gs < 0.5 ? (inst.stoppedS + dt) : 0.0;
        if (inst.stoppedS >= 0.8) inst.done = true;
        out = a;
        return true;
    }

    // Airborne emergency divert: bank-limited turn & safe climb/descent directly to divert airfield/fix
    inst.distToTargetM = geo::distanceM(s.latitudeRad, s.longitudeRad,
                                        inst.target.latitudeRad, inst.target.longitudeRad);
    const double brg = geo::wrapTwoPi(geo::bearingRad(s.latitudeRad, s.longitudeRad,
                                                      inst.target.latitudeRad, inst.target.longitudeRad));
    VelocityCommand v{};
    v.airspeedMs = std::max(inst.target.speedMs, 45.0);
    v.headingRad = inst.distToTargetM > 150.0 ? brg : inst.target.courseRad;
    v.verticalSpeedMs = std::clamp(0.25 * (inst.target.altitudeMslM - s.altitudeMslM), -8.0, 8.0);
    if (inst.distToTargetM <= 500.0 && std::abs(s.altitudeMslM - inst.target.altitudeMslM) <= 150.0) {
        inst.done = true;
    }
    out = v;
    return true;
}

bool finishedLaunchDivert(const LaunchBehavior* owner) noexcept {
    std::lock_guard<std::mutex> lock(launchDivertMutex());
    const auto it = launchDivertInstances().find(owner);
    return it != launchDivertInstances().end() && it->second.done;
}

bool progressLaunchDivert(const LaunchBehavior* owner, ActivityProgress& out) noexcept {
    std::lock_guard<std::mutex> lock(launchDivertMutex());
    const auto it = launchDivertInstances().find(owner);
    if (it == launchDivertInstances().end()) return false;
    const LaunchDivertInstance& inst = it->second;
    out.distanceToGoM = inst.distToTargetM;
    out.percent = inst.done ? 100.0
                            : std::clamp(100.0 * (1.0 - inst.distToTargetM / std::max(inst.initialDistM, 1.0)), 0.0, 99.0);
    out.courseRad = out.headingRad = inst.target.courseRad;
    out.altitudeMslM = inst.target.altitudeMslM;
    out.speedMs = inst.target.speedMs;
    return true;
}

void releaseLaunchDivert(const LaunchBehavior* owner) noexcept {
    std::lock_guard<std::mutex> lock(launchDivertMutex());
    launchDivertInstances().erase(owner);
}

} // namespace detail

} // namespace fsim::control
