#include "simulation/flight_control/CarrierOps.h"

#include "foundation/core/Geodesy.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace fsim::control {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

double clamp1(double v) noexcept { return std::clamp(v, -1.0, 1.0); }

struct VehicleKey {
    const WorldView* world = nullptr;
    std::uint32_t vehicleId = 0;
    bool operator==(const VehicleKey& o) const noexcept { return world == o.world && vehicleId == o.vehicleId; }
};

struct VehicleKeyHash {
    std::size_t operator()(const VehicleKey& k) const noexcept {
        return std::hash<const void*>{}(k.world) ^ (std::hash<std::uint32_t>{}(k.vehicleId) * 0x9e3779b97f4a7c15ull);
    }
};

struct CarrierRegistryState {
    std::mutex mutex;
    std::unordered_map<const WorldView*, const effects::ICarrierQuery*> queries;
    const effects::ICarrierQuery* defaultQuery = nullptr;
    std::unordered_map<VehicleKey, CarrierOverrideKind, VehicleKeyHash> overrides;
    std::unordered_map<VehicleKey, bool, VehicleKeyHash> hooks;
    std::unordered_map<VehicleKey, LsoReport, VehicleKeyHash> lsoReports;
};

CarrierRegistryState& carrierRegistry() {
    static CarrierRegistryState s;
    return s;
}

void storeLsoReport(const WorldView* world, std::uint32_t vehicleId, const LsoReport& report) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    r.lsoReports[VehicleKey{world, vehicleId}] = report;
    // Also mirror under nullptr key so external callers without WorldView* can query live LSO calls.
    if (world != nullptr) r.lsoReports[VehicleKey{nullptr, vehicleId}] = report;
}

bool resolveCarrier(const ControlContext& ctx, effects::CarrierId requestedId, effects::CarrierState& out) noexcept {
    const effects::ICarrierQuery* q = carrierQueryFor(ctx.world);
    if (!q) return false;
    if (requestedId != effects::kNoCarrier && q->carrierState(requestedId, out)) return true;
    return q->primaryCarrierState(out);
}

// Estimate horizontal ambient wind from VehicleState (air velocity vs ground velocity in NED).
void estimateWindNed(const sim::VehicleState& s, double& windN, double& windE) noexcept {
    const double tas = s.airspeedTrueMs;
    if (!std::isfinite(tas) || tas < 10.0) {
        windN = 0.0;
        windE = 0.0;
        return;
    }
    // Air-relative velocity in NED using Euler angles and aero angles alpha/beta.
    const double ca = std::cos(s.alphaRad), sa = std::sin(s.alphaRad);
    const double cb = std::cos(s.betaRad), sb = std::sin(s.betaRad);
    const double airBody[3] = {tas * ca * cb, tas * sb, tas * sa * cb};
    double R[9];
    effects::carrier_math::eulerToRotationShipToNed(s.eulerRad[0], s.eulerRad[1], s.eulerRad[2], R);
    double airNed[3];
    effects::carrier_math::mulMat3Vec(R, airBody, airNed);
    windN = std::clamp(s.velocityNedMs[0] - airNed[0], -35.0, 35.0);
    windE = std::clamp(s.velocityNedMs[1] - airNed[1], -35.0, 35.0);
}

} // namespace

// ============================================================================
// Per-world carrier query & per-vehicle hook / override / LSO channels
// ============================================================================

void bindCarrierQuery(const WorldView* world, const effects::ICarrierQuery* query, bool makeDefault) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    if (world) {
        if (query) r.queries[world] = query;
        else r.queries.erase(world);
    }
    if (makeDefault) r.defaultQuery = query;
}

void unbindCarrierQuery(const WorldView* world) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    const effects::ICarrierQuery* removed = nullptr;
    if (auto it = r.queries.find(world); it != r.queries.end()) {
        removed = it->second;
        r.queries.erase(it);
    }
    if (removed && r.defaultQuery == removed) r.defaultQuery = nullptr;
    for (auto it = r.overrides.begin(); it != r.overrides.end();)
        it = (it->first.world == world) ? r.overrides.erase(it) : std::next(it);
    for (auto it = r.hooks.begin(); it != r.hooks.end();)
        it = (it->first.world == world) ? r.hooks.erase(it) : std::next(it);
    for (auto it = r.lsoReports.begin(); it != r.lsoReports.end();)
        it = (it->first.world == world) ? r.lsoReports.erase(it) : std::next(it);
}

const effects::ICarrierQuery* carrierQueryFor(const WorldView* world) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    if (auto it = r.queries.find(world); it != r.queries.end()) return it->second;
    return r.defaultQuery;
}

void setCarrierOverride(const WorldView* world, std::uint32_t vehicleId, CarrierOverrideKind overrideKind) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    const VehicleKey k{world, vehicleId};
    if (overrideKind == CarrierOverrideKind::None || overrideKind == CarrierOverrideKind::ClearDeck) {
        r.overrides.erase(k);
    } else {
        r.overrides[k] = overrideKind;
    }
}

CarrierOverrideKind carrierOverride(const WorldView* world, std::uint32_t vehicleId) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    if (auto it = r.overrides.find(VehicleKey{world, vehicleId}); it != r.overrides.end()) return it->second;
    if (auto it = r.overrides.find(VehicleKey{nullptr, vehicleId}); it != r.overrides.end()) return it->second;
    return CarrierOverrideKind::None;
}

void clearCarrierOverrides(const WorldView* world) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    for (auto it = r.overrides.begin(); it != r.overrides.end();)
        it = (it->first.world == world) ? r.overrides.erase(it) : std::next(it);
}

void setArresterHookCommand(const WorldView* world, std::uint32_t vehicleId, bool deploy) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    r.hooks[VehicleKey{world, vehicleId}] = deploy;
}

bool arresterHookCommand(const WorldView* world, std::uint32_t vehicleId) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    if (auto it = r.hooks.find(VehicleKey{world, vehicleId}); it != r.hooks.end()) return it->second;
    if (auto it = r.hooks.find(VehicleKey{nullptr, vehicleId}); it != r.hooks.end()) return it->second;
    return false;
}

bool lastLsoReport(const WorldView* world, std::uint32_t vehicleId, LsoReport& out) noexcept {
    auto& r = carrierRegistry();
    std::lock_guard<std::mutex> lock(r.mutex);
    if (auto it = r.lsoReports.find(VehicleKey{world, vehicleId}); it != r.lsoReports.end()) {
        out = it->second;
        return true;
    }
    if (auto it = r.lsoReports.find(VehicleKey{nullptr, vehicleId}); it != r.lsoReports.end()) {
        out = it->second;
        return true;
    }
    return false;
}

// ============================================================================
// LSO Optical Glideslope & Lineup Grading (fsim.guidance.recovery/carrier_calls)
// ============================================================================

const char* lsoCallText(LsoCallKind call) noexcept {
    switch (call) {
    case LsoCallKind::None: return "";
    case LsoCallKind::OnGlideslope: return "ON GLIDESLOPE";
    case LsoCallKind::High: return "HIGH";
    case LsoCallKind::Low: return "LOW";
    case LsoCallKind::Power: return "POWER";
    case LsoCallKind::Fast: return "EASY WITH IT";
    case LsoCallKind::LeftForLineup: return "LEFT FOR LINEUP";
    case LsoCallKind::RightForLineup: return "RIGHT FOR LINEUP";
    case LsoCallKind::RampCaution: return "RAMP CAUTION";
    case LsoCallKind::Bolter: return "BOLTER";
    case LsoCallKind::WaveOff: return "WAVE OFF";
    }
    return "";
}

LsoReport evaluateLsoCall(const sim::VehicleState& ac, const effects::CarrierState& carrier,
                          double targetApproachCasMs, double hookToEyeM) noexcept {
    LsoReport r{};
    r.carrierId = carrier.id;
    r.deckPitchDeg = carrier.pitchRad * kRadToDeg;
    r.deckRollDeg = carrier.rollRad * kRadToDeg;
    r.deckMotionExcessive = (std::abs(r.deckPitchDeg) > carrier.deckPitchLimitDeg) ||
                            (std::abs(r.deckRollDeg) > carrier.deckRollLimitDeg);

    double shipLocal[3] = {0.0, 0.0, 0.0};
    effects::carrier_math::geodeticToShipLocal(carrier, ac.latitudeRad, ac.longitudeRad, ac.altitudeMslM, shipLocal);
    double alongM = 0.0, crossM = 0.0;
    carrier.geometry.shipToAngled(shipLocal[0], shipLocal[1], alongM, crossM);

    const std::size_t targetWireIdx = carrier.geometry.targetWireIdx();
    const std::size_t lastWireIdx = carrier.geometry.activeWireCount() - 1;
    const double aimAlong = carrier.geometry.wireStationAlongM(targetWireIdx); // #3 on 4-wire, #2 on 3-wire
    double aimLocal[3] = {0.0, 0.0, 0.0};
    carrier.geometry.touchdownAimLocal(aimLocal[0], aimLocal[1], aimLocal[2]);
    double aimLat = 0.0, aimLon = 0.0, aimDeckMsl = carrier.geometry.deckHeightMslM;
    effects::carrier_math::shipLocalToGeodetic(carrier, aimLocal, aimLat, aimLon, aimDeckMsl);

    r.rangeToTouchdownM = aimAlong - alongM;
    r.heightAboveDeckM = ac.altitudeMslM - aimDeckMsl;
    const double glideRad = carrier.geometry.glideslopeDeg * kDeg;
    r.idealGlideslopeHeightM = hookToEyeM + std::max(r.rangeToTouchdownM, 0.0) * std::tan(glideRad);

    const double dh = r.heightAboveDeckM - r.idealGlideslopeHeightM;
    const double rangeEff = std::max(r.rangeToTouchdownM, 75.0);
    r.glideslopeErrorDeg = std::atan2(dh, rangeEff) * kRadToDeg;
    // IFLOLS vertical optical spread is ~+/-0.85 deg (5 vertical cells)
    r.meatballNorm = std::clamp(r.glideslopeErrorDeg / 0.85, -1.0, 1.0);
    r.lineupErrorM = crossM;

    // Stern ramp clearance check: hook hangs ~1.2 m below main gear / ~3.2 m below CG
    const double rampRangeM = std::max(0.0 - alongM, 0.0);
    const double expectedRampH = r.heightAboveDeckM - rampRangeM * std::tan(glideRad);
    r.rampClearanceCaution = (r.rangeToTouchdownM > 40.0 && r.rangeToTouchdownM < 320.0) &&
                             (dh < -2.6 || expectedRampH < 3.5);

    const double lastWireAlong = carrier.geometry.wireStationAlongM(lastWireIdx);
    const bool pastLastWire = alongM > lastWireAlong + 8.0 && r.heightAboveDeckM < 12.0;

    if (carrier.foulDeck) {
        r.call = LsoCallKind::WaveOff;
        r.waveOffMandatory = true;
    } else if (r.deckMotionExcessive && r.rangeToTouchdownM > 0.0 && r.rangeToTouchdownM < 700.0) {
        r.call = LsoCallKind::WaveOff;
        r.waveOffMandatory = true;
    } else if (r.rampClearanceCaution && expectedRampH < 1.2 && r.rangeToTouchdownM > 45.0 && r.rangeToTouchdownM < 160.0) {
        r.call = LsoCallKind::WaveOff;
        r.waveOffMandatory = true;
    } else if (pastLastWire && !ac.onGround) {
        r.call = LsoCallKind::Bolter;
    } else if (r.rampClearanceCaution) {
        r.call = LsoCallKind::RampCaution;
    } else if (r.glideslopeErrorDeg < -0.55) {
        r.call = LsoCallKind::Power;
    } else if (r.glideslopeErrorDeg < -0.25) {
        r.call = LsoCallKind::Low;
    } else if (r.glideslopeErrorDeg > 0.35) {
        r.call = LsoCallKind::High;
    } else if (ac.airspeedCalibratedMs > targetApproachCasMs + 8.0) {
        r.call = LsoCallKind::Fast;
    } else if (r.lineupErrorM > std::max(4.5, 0.015 * std::max(r.rangeToTouchdownM, 0.0))) {
        r.call = LsoCallKind::LeftForLineup;
    } else if (r.lineupErrorM < -std::max(4.5, 0.015 * std::max(r.rangeToTouchdownM, 0.0))) {
        r.call = LsoCallKind::RightForLineup;
    } else {
        r.call = LsoCallKind::OnGlideslope;
    }

    r.text = lsoCallText(r.call);
    return r;
}

// ============================================================================
// CarrierCatapultBehavior (fsim.guidance.launch/carrier_catapult)
// ============================================================================

void CarrierCatapultBehavior::reset() {
    phase_ = Phase::Tension;
    carrierId_ = effects::kNoCarrier;
    catapultIdx_ = 0;
    isStobar_ = false;
    launchHeadingRad_ = 0.0;
    deckHeightM_ = 20.1;
    lipHeightM_ = 20.1;
    climbAltM_ = 152.4;
    targetSpeedMs_ = 150.0;
    minBowMslM_ = 1e9;
    lastS_ = -1.0;
    pitchIntegral_ = 0.0;
    gearUp_ = false;
    flapsUp_ = false;
}

void CarrierCatapultBehavior::start(const ControlContext& ctx, const BehaviorCommand& command) {
    reset();
    carrierId_ = static_cast<effects::CarrierId>(std::max(0.0, command.param("carrier_id", 0.0)));
    const double rawIdx = command.param("stobar_spot", command.param("catapult", 0.0));
    catapultIdx_ = std::clamp(static_cast<int>(std::lround(rawIdx)), 0, 3);
    climbAltM_ = std::max(command.param("complete_agl_m", command.param("climb_alt_m", 152.4)), 60.0);
    targetSpeedMs_ = std::max(command.param("airspeed_ms", 150.0), 85.0);

    effects::CarrierState carrier{};
    if (resolveCarrier(ctx, carrierId_, carrier)) {
        carrierId_ = carrier.id;
        isStobar_ = carrier.geometry.hasSkiJump() ||
                    carrier.geometry.launchSystem == effects::LaunchSystemKind::StobarSkiJump ||
                    carrier.geometry.activeCatapultCount() == 0;
        if (isStobar_) {
            catapultIdx_ = std::clamp(catapultIdx_, 0, static_cast<int>(effects::CarrierGeometry::kMaxStobarSpots) - 1);
            const auto spot = carrier.geometry.stobarSpot(static_cast<std::size_t>(catapultIdx_));
            launchHeadingRad_ = geo::wrapTwoPi(carrier.steadyHeadingRad + spot.headingOffsetRad);
            deckHeightM_ = carrier.geometry.deckHeightMslM;
            lipHeightM_ = carrier.geometry.deckSurfaceHeightLocalM(0.5 * carrier.geometry.lengthM, 0.0);
        } else {
            const int maxCat = std::max(1, static_cast<int>(carrier.geometry.activeCatapultCount())) - 1;
            catapultIdx_ = std::clamp(catapultIdx_, 0, maxCat);
            const auto cat = carrier.geometry.catapultTrack(static_cast<std::size_t>(catapultIdx_));
            launchHeadingRad_ = geo::wrapTwoPi(carrier.steadyHeadingRad + cat.headingOffsetRad);
            deckHeightM_ = carrier.geometry.deckHeightMslM;
            lipHeightM_ = deckHeightM_;
        }
    } else {
        launchHeadingRad_ = ctx.sensed.eulerRad[2];
        deckHeightM_ = std::max(ctx.sensed.altitudeMslM - ctx.sensed.altitudeAglM, 20.1);
        lipHeightM_ = deckHeightM_;
    }
    setArresterHookCommand(ctx.world, ctx.vehicleId, false);
}

Command CarrierCatapultBehavior::update(const ControlContext& ctx, const Command&) {
    const auto& s = ctx.sensed;
    const double dt = lastS_ < 0.0 ? 0.0 : std::max(s.simTime - lastS_, 0.0);
    lastS_ = s.simTime;

    effects::CarrierState carrier{};
    const bool haveCarrier = resolveCarrier(ctx, carrierId_, carrier);
    double relSpeedMs = std::hypot(s.velocityNedMs[0], s.velocityNedMs[1]);
    double shipLocal[3] = {0.0, 0.0, 0.0};
    bool pastCatEnd = false;
    double laneCrossErrM = 0.0;
    double localRampSlopeRad = 0.0;
    if (haveCarrier) {
        isStobar_ = carrier.geometry.hasSkiJump() ||
                    carrier.geometry.launchSystem == effects::LaunchSystemKind::StobarSkiJump ||
                    carrier.geometry.activeCatapultCount() == 0;
        effects::carrier_math::geodeticToShipLocal(carrier, s.latitudeRad, s.longitudeRad, s.altitudeMslM, shipLocal);
        const double dvN = s.velocityNedMs[0] - carrier.velocityNedMs[0];
        const double dvE = s.velocityNedMs[1] - carrier.velocityNedMs[1];
        relSpeedMs = std::hypot(dvN, dvE);
        if (isStobar_) {
            const auto spot = carrier.geometry.stobarSpot(static_cast<std::size_t>(catapultIdx_));
            launchHeadingRad_ = geo::wrapTwoPi(carrier.steadyHeadingRad + spot.headingOffsetRad);
            const double dx = shipLocal[0] - spot.startX;
            const double dy = shipLocal[1] - spot.startY;
            laneCrossErrM = -dx * std::sin(spot.headingOffsetRad) + dy * std::cos(spot.headingOffsetRad);
            localRampSlopeRad = carrier.geometry.deckSurfaceSlopePitchRad(shipLocal[0], shipLocal[1]);
            lipHeightM_ = carrier.geometry.deckSurfaceHeightLocalM(0.5 * carrier.geometry.lengthM, 0.0);
            pastCatEnd = (shipLocal[0] >= 0.5 * carrier.geometry.lengthM - 0.5) ||
                         !carrier.geometry.isPointOnDeck(shipLocal[0], shipLocal[1]);
        } else {
            const auto cat = carrier.geometry.catapultTrack(static_cast<std::size_t>(catapultIdx_));
            launchHeadingRad_ = geo::wrapTwoPi(carrier.steadyHeadingRad + cat.headingOffsetRad);
            pastCatEnd = (shipLocal[0] > cat.endX + 4.0) || !carrier.geometry.isPointOnDeck(shipLocal[0], shipLocal[1]);
        }
    }

    // Track minimum altitude after clearing the bow (ensure zero bow sink into sea)
    if (phase_ == Phase::BowClearance || phase_ == Phase::Climb) {
        minBowMslM_ = std::min(minBowMslM_, s.altitudeMslM);
    }

    // Phase transitions
    if (phase_ == Phase::Tension && relSpeedMs > (isStobar_ ? 6.0 : 12.0)) {
        phase_ = Phase::Stroke;
    }
    const double liftoffMinAirspeed = isStobar_ ? 44.0 : 48.0;
    if ((phase_ == Phase::Tension || phase_ == Phase::Stroke) &&
        ((!s.onGround && s.airspeedTrueMs > liftoffMinAirspeed) ||
         (pastCatEnd && s.airspeedTrueMs > liftoffMinAirspeed - 4.0))) {
        phase_ = Phase::BowClearance;
        pitchIntegral_ = 0.0;
        minBowMslM_ = s.altitudeMslM;
    }
    if (phase_ == Phase::BowClearance && s.altitudeMslM > lipHeightM_ + 22.0 && -s.velocityNedMs[2] > 2.0) {
        phase_ = Phase::Climb;
    }

    // Cleanup schedule: gear up once positive rate + 14 m above lip; flaps up above +90 m
    if ((phase_ == Phase::BowClearance || phase_ == Phase::Climb) &&
        !gearUp_ && s.altitudeMslM > lipHeightM_ + 14.0 && -s.velocityNedMs[2] > 1.5) {
        gearUp_ = true;
    }
    if (phase_ == Phase::Climb && !flapsUp_ && s.altitudeMslM > lipHeightM_ + 90.0) {
        flapsUp_ = true;
    }
    if (phase_ == Phase::Climb && s.altitudeMslM >= climbAltM_ - 12.0 && gearUp_ && flapsUp_) {
        phase_ = Phase::Done;
    }

    // Commands per phase:
    // During Tension, Stroke, BowClearance, and Climb we issue ActuatorCommand directly
    // (same pattern as LaunchBehavior::roll/climb) so gear, flaps, and full AB throttle are
    // controlled cleanly even when dispatched through LaunchBehavior (which does not override configures()).
    const double phi = s.eulerRad[0], theta = s.eulerRad[1], psi = s.eulerRad[2];
    const double p = s.angularRateBodyRadS[0], q = s.angularRateBodyRadS[1], r = s.angularRateBodyRadS[2];

    if (phase_ == Phase::Tension || phase_ == Phase::Stroke) {
        ActuatorCommand a{};
        a.throttle = 1.0; // MIL / MAX AB on catapult shot or STOBAR ski-jump run
        a.gearDown = 1.0;
        a.flaps = 0.5;    // HALF / takeoff flaps
        a.brakeLeft = a.brakeRight = 0.0;
        // Static on deck holdback/chocks (Tension or low rollout speed): hold clean static launch
        // trim instead of fighting sea-state deck roll/pitch waves with aerodynamic control surfaces.
        const double aeroBlend = (phase_ == Phase::Tension)
                                     ? 0.0
                                     : std::clamp((relSpeedMs - 6.0) / 22.0, 0.0, 1.0);
        a.aileron = aeroBlend * clamp1(-2.0 * phi - 0.5 * p);
        if (isStobar_) {
            // STOBAR unguided deck run: steer nose wheel / rudder cleanly along Spot C1/C2/C3 lane
            // once actually rolling (relSpeedMs > 3 m/s), quiet while static on wheel chocks.
            const double steerBlend = (phase_ == Phase::Tension)
                                          ? 0.0
                                          : std::clamp((relSpeedMs - 2.0) / 8.0, 0.0, 1.0);
            const double steerCorrRad = std::clamp(-0.025 * laneCrossErrM, -0.08, 0.08);
            const double hdgErr = geo::wrapPi(launchHeadingRad_ + steerCorrRad - psi);
            const double rudderLim = relSpeedMs > 25.0 ? 0.28 : 0.45;
            a.rudder = steerBlend * std::clamp(-1.4 * hdgErr + 0.35 * r, -rudderLim, rudderLim);
            // Hold clean neutral/slight launch trim while static; engage ramp pitch authority as airspeed builds.
            const double targetPitch = localRampSlopeRad > 0.01 ? (localRampSlopeRad + 1.0 * kDeg) : (0.5 * kDeg);
            const double pErr = targetPitch - theta;
            const double trimElev = -0.06;
            a.elevator = trimElev * (1.0 - aeroBlend) + aeroBlend * clamp1(-2.6 * pErr + 0.7 * q);
        } else {
            const double hdgErr = geo::wrapPi(launchHeadingRad_ - psi);
            a.rudder = aeroBlend * clamp1(-2.0 * hdgErr + 0.5 * r);
            // Hands-off catapult trim: hold clean fixed takeoff trim on tension & early stroke,
            // then blend pitch rotation authority near end of stroke for clean bow fly-away!
            const double trimElev = -0.14;
            const double targetPitch = (phase_ == Phase::Stroke && s.airspeedTrueMs > 55.0) ? (12.0 * kDeg) : (1.5 * kDeg);
            const double pErr = targetPitch - theta;
            a.elevator = trimElev * (1.0 - aeroBlend) + aeroBlend * clamp1(-3.5 * pErr + 0.8 * q);
        }
        return a;
    }

    if (phase_ == Phase::BowClearance) {
        // Positive fly-away pitch (+12 deg CATOBAR, +14 deg STOBAR off ramp) with wings strictly level
        ActuatorCommand a{};
        a.throttle = 1.0;
        a.gearDown = gearUp_ ? 0.0 : 1.0;
        a.flaps = flapsUp_ ? 0.0 : 0.5;
        a.brakeLeft = a.brakeRight = 0.0;
        const double flyawayPitch = isStobar_ ? (14.0 * kDeg) : (12.0 * kDeg);
        const double pErr = flyawayPitch - theta;
        pitchIntegral_ = std::clamp(pitchIntegral_ + 1.2 * pErr * dt, -0.5, 0.5);
        a.elevator = clamp1(-4.5 * pErr - pitchIntegral_ + 1.0 * q);
        a.aileron = clamp1(-2.5 * phi - 0.6 * p);
        a.rudder = clamp1(-2.0 * s.betaRad + 0.5 * r);
        return a;
    }

    if (phase_ == Phase::Climb) {
        ActuatorCommand a{};
        a.throttle = 1.0;
        a.gearDown = gearUp_ ? 0.0 : 1.0;
        a.flaps = flapsUp_ ? 0.0 : 0.5;
        a.brakeLeft = a.brakeRight = 0.0;
        // Hold healthy climb attitude (8..14 deg) modulating gently as we approach clearing altitude
        const double altRem = std::max(climbAltM_ - s.altitudeMslM, 0.0);
        const double targetPitch = std::clamp((4.0 + 0.08 * altRem) * kDeg, 4.0 * kDeg, 13.0 * kDeg);
        const double pErr = targetPitch - theta;
        pitchIntegral_ = std::clamp(pitchIntegral_ + 1.0 * pErr * dt, -0.5, 0.5);
        a.elevator = clamp1(-4.0 * pErr - pitchIntegral_ + 1.0 * q);
        const double hdgErr = geo::wrapPi(launchHeadingRad_ - psi);
        const double bank = std::clamp(1.2 * hdgErr, -15.0 * kDeg, 15.0 * kDeg);
        a.aileron = clamp1(2.2 * (bank - phi) - 0.6 * p);
        a.rudder = clamp1(-2.0 * s.betaRad + 0.5 * r);
        return a;
    }

    // Done: smooth velocity hold on launch heading at clearing altitude
    VelocityCommand v{};
    v.airspeedMs = targetSpeedMs_;
    v.headingRad = launchHeadingRad_;
    v.verticalSpeedMs = std::clamp(0.25 * (climbAltM_ - s.altitudeMslM), -5.0, 10.0);
    return v;
}

void CarrierCatapultBehavior::configure(ActuatorCommand& out) const noexcept {
    out.gearDown = gearUp_ ? 0.0 : 1.0;
    out.flaps = flapsUp_ ? 0.0 : 0.5;
    out.brakeLeft = out.brakeRight = 0.0;
}

bool CarrierCatapultBehavior::progress(ActivityProgress& out) const noexcept {
    out.courseRad = out.headingRad = launchHeadingRad_;
    out.altitudeMslM = climbAltM_;
    switch (phase_) {
    case Phase::Tension: out.percent = 5.0; break;
    case Phase::Stroke: out.percent = 30.0; break;
    case Phase::BowClearance: out.percent = 60.0; break;
    case Phase::Climb: out.percent = 80.0; break;
    case Phase::Done: out.percent = 100.0; break;
    }
    return true;
}

// ============================================================================
// CarrierProceedBehavior (fsim.guidance.launch/carrier_proceed)
// ============================================================================

void CarrierProceedBehavior::reset() {
    carrierId_ = effects::kNoCarrier;
    caseMode_ = 1;
    radialRad_ = kHold;
    clearingAltM_ = 152.4;
    departureAltM_ = 1500.0;
    speedMs_ = 154.0;
    clearRangeM_ = 12964.0;
    distFromCarrierM_ = 0.0;
    done_ = false;
}

void CarrierProceedBehavior::start(const ControlContext& ctx, const BehaviorCommand& command) {
    reset();
    carrierId_ = static_cast<effects::CarrierId>(std::max(0.0, command.param("carrier_id", 0.0)));
    caseMode_ = static_cast<int>(std::lround(command.param("case_mode", 1.0)));
    const double radialDeg = command.param("radial_deg", kHold);
    radialRad_ = isHold(radialDeg) ? kHold : geo::wrapTwoPi(radialDeg * kDeg);
    clearingAltM_ = std::max(command.param("clearing_alt_m", 152.4), 90.0);
    departureAltM_ = std::max(command.param("altitude_m", 1500.0), clearingAltM_);
    speedMs_ = std::max(command.param("airspeed_ms", 154.0), 90.0);
    clearRangeM_ = std::max(command.param("clear_range_m", 12964.0), 2000.0);
    setArresterHookCommand(ctx.world, ctx.vehicleId, false);
}

Command CarrierProceedBehavior::update(const ControlContext& ctx, const Command&) {
    const auto& s = ctx.sensed;
    effects::CarrierState carrier{};
    const bool haveCarrier = resolveCarrier(ctx, carrierId_, carrier);
    double brc = haveCarrier ? carrier.brcRad() : s.eulerRad[2];
    double targetHeading = isHold(radialRad_) ? brc : radialRad_;
    double targetAlt = departureAltM_;

    if (haveCarrier) {
        distFromCarrierM_ = geo::distanceM(carrier.latitudeRad, carrier.longitudeRad, s.latitudeRad, s.longitudeRad);
        if (caseMode_ == 1) {
            // Case I clearing turn: stay at 500 ft (152.4 m) and offset 20 deg port until 7 nm clear of BRC
            if (distFromCarrierM_ < clearRangeM_) {
                targetHeading = geo::wrapTwoPi(brc - 20.0 * kDeg);
                targetAlt = clearingAltM_;
            } else {
                done_ = true;
            }
        } else {
            // Case III departure: straight ahead on BRC/assigned radial climbing to departure altitude
            if (distFromCarrierM_ >= clearRangeM_ && std::abs(s.altitudeMslM - departureAltM_) < 60.0) {
                done_ = true;
            }
        }
    } else {
        done_ = true;
    }

    VelocityCommand v{};
    v.airspeedMs = speedMs_;
    v.headingRad = targetHeading;
    v.verticalSpeedMs = std::clamp(0.2 * (targetAlt - s.altitudeMslM), -8.0, 20.0);
    return v;
}

bool CarrierProceedBehavior::progress(ActivityProgress& out) const noexcept {
    out.altitudeMslM = caseMode_ == 1 && !done_ ? clearingAltM_ : departureAltM_;
    out.speedMs = speedMs_;
    out.distanceToGoM = std::max(clearRangeM_ - distFromCarrierM_, 0.0);
    out.percent = done_ ? 100.0 : std::clamp(100.0 * distFromCarrierM_ / std::max(clearRangeM_, 1.0), 0.0, 99.0);
    return true;
}

// ============================================================================
// CarrierJoinUpBehavior (fsim.guidance.launch/carrier_join_up)
// ============================================================================

void CarrierJoinUpBehavior::reset() {
    carrierId_ = effects::kNoCarrier;
    leadTarget_ = 0;
    orbitRadiusM_ = 4500.0;
    altitudeM_ = 762.0;
    speedMs_ = 135.0;
    settledS_ = 0.0;
    lastS_ = -1.0;
    distErrM_ = 1e9;
    joined_ = false;
}

void CarrierJoinUpBehavior::start(const ControlContext& ctx, const BehaviorCommand& command) {
    reset();
    carrierId_ = static_cast<effects::CarrierId>(std::max(0.0, command.param("carrier_id", 0.0)));
    leadTarget_ = command.target;
    orbitRadiusM_ = std::max(command.param("radius_m", 4500.0), 1500.0);
    altitudeM_ = std::max(command.param("altitude_m", 762.0), 300.0);
    speedMs_ = std::max(command.param("airspeed_ms", 135.0), 85.0);
    setArresterHookCommand(ctx.world, ctx.vehicleId, false);
}

Command CarrierJoinUpBehavior::update(const ControlContext& ctx, const Command&) {
    const auto& s = ctx.sensed;
    const double dt = lastS_ < 0.0 ? 0.0 : std::max(s.simTime - lastS_, 0.0);
    lastS_ = s.simTime;

    // If a lead aircraft is specified and exists, rejoin on its starboard wing slot
    if (leadTarget_ != 0 && ctx.world) {
        if (const sim::VehicleState* lead = ctx.world->vehicleState(leadTarget_)) {
            const double psi = lead->eulerRad[2];
            const double slotN = -80.0 * std::cos(psi) - 50.0 * std::sin(psi);
            const double slotE = -80.0 * std::sin(psi) + 50.0 * std::cos(psi);
            double meN = 0.0, meE = 0.0;
            geo::localNorthEastM(lead->latitudeRad, lead->longitudeRad, s.latitudeRad, s.longitudeRad, meN, meE);
            const double errN = slotN - meN, errE = slotE - meE;
            distErrM_ = std::hypot(errN, errE);
            if (distErrM_ < 150.0 && std::abs(s.altitudeMslM - lead->altitudeMslM) < 40.0) {
                settledS_ += dt;
                if (settledS_ >= 3.0) joined_ = true;
            } else {
                settledS_ = 0.0;
            }
            PositionCommand pos{};
            geo::offsetLatLon(lead->latitudeRad, lead->longitudeRad, slotN, slotE, pos.latitudeRad, pos.longitudeRad);
            pos.altitudeMslM = lead->altitudeMslM;
            pos.airspeedMs = std::clamp(lead->airspeedTrueMs + std::clamp(0.05 * distErrM_, -15.0, 25.0), 85.0, 220.0);
            pos.captureRadiusM = 50.0;
            return pos;
        }
    }

    // Otherwise orbit overhead / port-side Case I rendezvous circle relative to carrier
    effects::CarrierState carrier{};
    if (resolveCarrier(ctx, carrierId_, carrier)) {
        double cLat = carrier.latitudeRad, cLon = carrier.longitudeRad;
        // Port-side Case I rendezvous center 2 nm port of ship bow
        const double portBearing = carrier.brcRad() - 0.5 * kPi;
        geo::offsetLatLon(carrier.latitudeRad, carrier.longitudeRad,
                          2000.0 * std::cos(portBearing), 2000.0 * std::sin(portBearing), cLat, cLon);
        double dN = 0.0, dE = 0.0;
        geo::localNorthEastM(cLat, cLon, s.latitudeRad, s.longitudeRad, dN, dE);
        const double r = std::hypot(dN, dE);
        distErrM_ = std::abs(r - orbitRadiusM_);
        if (distErrM_ < 350.0 && std::abs(s.altitudeMslM - altitudeM_) < 60.0) {
            settledS_ += dt;
            if (settledS_ >= 4.0) joined_ = true;
        } else {
            settledS_ = 0.0;
        }
        const double theta = std::atan2(dE, dN);
        const double lead = r > 1.8 * orbitRadiusM_ ? 0.2 : 0.55;
        const double aim = theta - lead; // left-hand Navy rendezvous orbit
        PositionCommand pos{};
        geo::offsetLatLon(cLat, cLon, orbitRadiusM_ * std::cos(aim), orbitRadiusM_ * std::sin(aim),
                          pos.latitudeRad, pos.longitudeRad);
        pos.altitudeMslM = altitudeM_;
        pos.airspeedMs = speedMs_;
        pos.captureRadiusM = 50.0;
        return pos;
    }

    VelocityCommand hold{};
    hold.airspeedMs = speedMs_;
    hold.headingRad = s.eulerRad[2];
    hold.verticalSpeedMs = std::clamp(0.2 * (altitudeM_ - s.altitudeMslM), -8.0, 8.0);
    return hold;
}

bool CarrierJoinUpBehavior::progress(ActivityProgress& out) const noexcept {
    out.altitudeMslM = altitudeM_;
    out.speedMs = speedMs_;
    out.distanceToGoM = std::isfinite(distErrM_) ? distErrM_ : 0.0;
    out.percent = joined_ ? 100.0 : std::clamp(100.0 * std::min(settledS_ / 4.0, 0.9), 0.0, 99.0);
    return true;
}

// ============================================================================
// CarrierDeltaBehavior (fsim.guidance.recovery/carrier_delta)
// ============================================================================

void CarrierDeltaBehavior::reset() {
    carrierId_ = effects::kNoCarrier;
    altitudeM_ = 610.0;
    radiusM_ = 3700.0;
    speedMs_ = 128.0;
    clockwise_ = false;
    lastCourseRad_ = 0.0;
}

void CarrierDeltaBehavior::start(const ControlContext& ctx, const BehaviorCommand& command) {
    reset();
    carrierId_ = static_cast<effects::CarrierId>(std::max(0.0, command.param("carrier_id", 0.0)));
    altitudeM_ = std::max(command.param("altitude_m", 610.0), 250.0);
    radiusM_ = std::max(command.param("radius_m", 3700.0), 1200.0);
    speedMs_ = std::max(command.param("airspeed_ms", 128.0), 80.0);
    clockwise_ = command.param("clockwise", 0.0) != 0.0;
    lastCourseRad_ = ctx.sensed.eulerRad[2];
}

Command CarrierDeltaBehavior::update(const ControlContext& ctx, const Command&) {
    const auto& s = ctx.sensed;
    effects::CarrierState carrier{};
    if (!resolveCarrier(ctx, carrierId_, carrier)) {
        VelocityCommand hold{};
        hold.airspeedMs = speedMs_;
        hold.headingRad = s.eulerRad[2];
        hold.verticalSpeedMs = std::clamp(0.2 * (altitudeM_ - s.altitudeMslM), -6.0, 6.0);
        return hold;
    }

    // Moving carrier overhead left-hand Delta pattern (shifts center forward with ship motion)
    double dN = 0.0, dE = 0.0;
    geo::localNorthEastM(carrier.latitudeRad, carrier.longitudeRad, s.latitudeRad, s.longitudeRad, dN, dE);
    const double r = std::hypot(dN, dE);
    const double theta = std::atan2(dE, dN);
    const double lead = r > 1.8 * radiusM_ ? 0.2 : 0.55;
    const double aim = theta + (clockwise_ ? lead : -lead);

    PositionCommand pos{};
    geo::offsetLatLon(carrier.latitudeRad, carrier.longitudeRad,
                      radiusM_ * std::cos(aim), radiusM_ * std::sin(aim),
                      pos.latitudeRad, pos.longitudeRad);
    pos.altitudeMslM = altitudeM_;
    pos.airspeedMs = speedMs_;
    pos.captureRadiusM = 50.0;
    lastCourseRad_ = geo::bearingRad(s.latitudeRad, s.longitudeRad, pos.latitudeRad, pos.longitudeRad);
    return pos;
}

bool CarrierDeltaBehavior::progress(ActivityProgress& out) const noexcept {
    out.altitudeMslM = altitudeM_;
    out.speedMs = speedMs_;
    out.courseRad = lastCourseRad_;
    out.percent = 50.0;
    return true;
}

// ============================================================================
// CarrierRecoveryBehavior (fsim.guidance.recovery/carrier + calls/hook/overrides)
// ============================================================================

void CarrierRecoveryBehavior::reset() {
    phase_ = Phase::Final;
    carrierId_ = effects::kNoCarrier;
    approachCasMs_ = 69.0;
    glideslopeRad_ = 3.5 * kDeg;
    bolterAltM_ = 366.0;
    bolterSpeedMs_ = 118.0;
    hookToEyeM_ = 3.10;
    hookDown_ = true;
    gearUp_ = false;
    wireCaughtSeen_ = false;
    lastS_ = -1.0;
    lastRelSpeedMs_ = 0.0;
    relAccelMs2_ = 0.0;
    stoppedS_ = 0.0;
    touchdownS_ = -1.0;
    waveOffStartS_ = -1.0;
    bolterCount_ = 0;
    waveOffCount_ = 0;
    lastLso_ = LsoReport{};
    delta_.reset();
}

void CarrierRecoveryBehavior::start(const ControlContext& ctx, const BehaviorCommand& command) {
    reset();
    carrierId_ = static_cast<effects::CarrierId>(std::max(0.0, command.param("carrier_id", 0.0)));
    approachCasMs_ = std::clamp(command.param("approach_speed_ms", 69.0), 50.0, 95.0);
    glideslopeRad_ = std::clamp(command.param("glideslope_deg", 3.5), 2.5, 5.0) * kDeg;
    bolterAltM_ = std::max(command.param("bolter_alt_m", 366.0), 180.0);
    bolterSpeedMs_ = std::max(command.param("bolter_speed_ms", 118.0), approachCasMs_ + 20.0);
    hookToEyeM_ = std::clamp(command.param("hook_to_eye_m", 3.10), 1.5, 4.5);
    hookDown_ = command.param("hook_down", 1.0) != 0.0;
    setArresterHookCommand(ctx.world, ctx.vehicleId, hookDown_);

    const int mode = static_cast<int>(std::lround(command.param("carrier_mode", 1.0)));
    if (mode == static_cast<int>(CarrierRecoveryMode::Delta)) {
        phase_ = Phase::DeltaHold;
        delta_.start(ctx, command);
    }
    const int ovr = static_cast<int>(std::lround(command.param("carrier_override", 0.0)));
    if (ovr > 0 && ovr <= static_cast<int>(CarrierOverrideKind::HookBypass)) {
        setCarrierOverride(ctx.world, ctx.vehicleId, static_cast<CarrierOverrideKind>(ovr));
    }
}

Command CarrierRecoveryBehavior::update(const ControlContext& ctx, const Command& in) {
    const auto& s = ctx.sensed;
    const double dt = lastS_ < 0.0 ? 0.0 : std::max(s.simTime - lastS_, 0.0);
    lastS_ = s.simTime;

    effects::CarrierState carrier{};
    if (!resolveCarrier(ctx, carrierId_, carrier)) {
        VelocityCommand hold{};
        hold.airspeedMs = approachCasMs_;
        hold.headingRad = s.eulerRad[2];
        hold.verticalSpeedMs = 0.0;
        return hold;
    }

    // 1. Live LSO optical glideslope & lineup grading
    lastLso_ = evaluateLsoCall(s, carrier, approachCasMs_, hookToEyeM_);
    if (phase_ == Phase::WaveOff) {
        lastLso_.call = LsoCallKind::WaveOff;
        lastLso_.text = lsoCallText(LsoCallKind::WaveOff);
        lastLso_.waveOffMandatory = true;
    } else if (phase_ == Phase::Bolter) {
        lastLso_.call = LsoCallKind::Bolter;
        lastLso_.text = lsoCallText(LsoCallKind::Bolter);
    }
    storeLsoReport(ctx.world, ctx.vehicleId, lastLso_);

    // 2. Check carrier overrides (fsim.guidance.recovery/carrier_overrides)
    const CarrierOverrideKind ovr = carrierOverride(ctx.world, ctx.vehicleId);
    if (ovr == CarrierOverrideKind::HookBypass) {
        hookDown_ = false;
        setArresterHookCommand(ctx.world, ctx.vehicleId, false);
    } else if (ovr == CarrierOverrideKind::DeltaHold && phase_ != Phase::DeltaHold && phase_ != Phase::Trapped) {
        phase_ = Phase::DeltaHold;
        BehaviorCommand dcmd{};
        dcmd.params["carrier_id"] = static_cast<double>(carrier.id);
        delta_.start(ctx, dcmd);
    } else if (ovr == CarrierOverrideKind::BolterGoAround &&
               (phase_ == Phase::Final || phase_ == Phase::TouchdownTrap)) {
        phase_ = Phase::Bolter;
        ++bolterCount_;
        lastLso_.call = LsoCallKind::Bolter;
        lastLso_.text = lsoCallText(LsoCallKind::Bolter);
        storeLsoReport(ctx.world, ctx.vehicleId, lastLso_);
    } else if ((ovr == CarrierOverrideKind::WaveOff || ovr == CarrierOverrideKind::FoulDeck ||
                (lastLso_.waveOffMandatory && phase_ == Phase::Final &&
                 lastLso_.rangeToTouchdownM > 0.0 && lastLso_.rangeToTouchdownM < 650.0)) &&
               phase_ == Phase::Final) {
        phase_ = Phase::WaveOff;
        ++waveOffCount_;
        waveOffStartS_ = s.simTime;
        lastLso_.call = LsoCallKind::WaveOff;
        lastLso_.text = lsoCallText(LsoCallKind::WaveOff);
        storeLsoReport(ctx.world, ctx.vehicleId, lastLso_);
    }

    if (phase_ == Phase::DeltaHold) {
        return delta_.update(ctx, in);
    }

    // Compute ship-frame position and relative velocity wrt carrier deck
    double shipLocal[3] = {0.0, 0.0, 0.0};
    effects::carrier_math::geodeticToShipLocal(carrier, s.latitudeRad, s.longitudeRad, s.altitudeMslM, shipLocal);
    double alongM = 0.0, crossM = 0.0;
    carrier.geometry.shipToAngled(shipLocal[0], shipLocal[1], alongM, crossM);

    const double finalCourse = carrier.finalApproachCourseRad();
    const double uFwdN = std::cos(finalCourse), uFwdE = std::sin(finalCourse);
    const double uRgtN = -std::sin(finalCourse), uRgtE = std::cos(finalCourse);

    const double relN = s.velocityNedMs[0] - carrier.velocityNedMs[0];
    const double relE = s.velocityNedMs[1] - carrier.velocityNedMs[1];
    const double relSpeedMs = std::hypot(relN, relE);
    const double relFwdMs = relN * uFwdN + relE * uFwdE;
    const double relRgtMs = relN * uRgtN + relE * uRgtE;

    if (dt > 1e-4) {
        const double instAccel = (relSpeedMs - lastRelSpeedMs_) / dt;
        const double alpha = std::min(dt / 0.15, 1.0);
        relAccelMs2_ += alpha * (instAccel - relAccelMs2_);
    }
    lastRelSpeedMs_ = relSpeedMs;

    const double phi = s.eulerRad[0], theta = s.eulerRad[1], psi = s.eulerRad[2];
    const double p = s.angularRateBodyRadS[0], q = s.angularRateBodyRadS[1], r = s.angularRateBodyRadS[2];

    // --- Phase::Trapped: fully arrested on the moving carrier deck ---
    if (phase_ == Phase::Trapped) {
        ActuatorCommand a{};
        a.throttle = 0.0;
        a.gearDown = 1.0;
        a.flaps = 1.0;
        a.brakeLeft = a.brakeRight = 1.0;
        a.aileron = 0.0;
        a.rudder = 0.0;
        a.elevator = 0.0;
        return a;
    }

    // --- Phase::WaveOff or Phase::Bolter: full-power go-around climb-out ---
    if (phase_ == Phase::WaveOff || phase_ == Phase::Bolter) {
        if (!gearUp_ && s.altitudeMslM > carrier.geometry.deckHeightMslM + 16.0 && -s.velocityNedMs[2] > 1.5) {
            gearUp_ = true;
        }
        // Use direct ActuatorCommand while on or just leaving the deck (bolter rotation off angled bow),
        // then smoothly hand to VelocityCommand once safely climbing above +30 m over deck.
        if (s.onGround || s.altitudeMslM < carrier.geometry.deckHeightMslM + 32.0) {
            ActuatorCommand a{};
            a.throttle = 1.0; // MAX AB bolter / wave-off power!
            a.gearDown = gearUp_ ? 0.0 : 1.0;
            a.flaps = 0.5;
            a.brakeLeft = a.brakeRight = 0.0;
            const double targetPitch = s.onGround ? (8.0 * kDeg) : (12.0 * kDeg);
            a.elevator = clamp1(-4.5 * (targetPitch - theta) + 1.0 * q);
            const double hdgErr = geo::wrapPi(finalCourse - psi);
            const double bank = s.onGround ? 0.0 : std::clamp(1.2 * hdgErr, -15.0 * kDeg, 15.0 * kDeg);
            a.aileron = clamp1(2.2 * (bank - phi) - 0.6 * p);
            a.rudder = clamp1(-2.0 * s.betaRad + 0.5 * r);
            return a;
        }
        VelocityCommand v{};
        v.airspeedMs = bolterSpeedMs_;
        v.headingRad = finalCourse;
        v.verticalSpeedMs = std::clamp(0.25 * (bolterAltM_ - s.altitudeMslM), -4.0, 18.0);
        return v;
    }

    // --- Check touchdown / deck contact transition ---
    // Fly the 3.5 deg glideslope all the way onto the steel deck (NO premature level-off in the air!).
    const std::size_t targetWireIdx = carrier.geometry.targetWireIdx();
    const std::size_t lastWireIdx = carrier.geometry.activeWireCount() - 1;
    const double lastWireAlong = carrier.geometry.wireStationAlongM(lastWireIdx);

    if (phase_ == Phase::Final && s.onGround) {
        phase_ = Phase::TouchdownTrap;
        touchdownS_ = s.simTime;
        stoppedS_ = 0.0;
        wireCaughtSeen_ = false;
    }

    // --- Phase::TouchdownTrap: MIL power at touchdown, detect wire arrestment vs. Bolter ---
    if (phase_ == Phase::TouchdownTrap) {
        // Strong arresting pull (> 0.60 g deceleration) or rapid speed decay -> wire caught!
        if (relAccelMs2_ < -6.0 || relSpeedMs < 24.0) wireCaughtSeen_ = true;
        const bool wireDecelerating = wireCaughtSeen_;
        // Missed all wires (past last wire + 10 m with no arrest deceleration, or hook stowed past target wire) -> BOLTER!
        const bool missedWires = (!wireDecelerating && relSpeedMs > 30.0) &&
                                 ((alongM > lastWireAlong + 10.0) ||
                                  (!hookDown_ && alongM > carrier.geometry.wireStationAlongM(targetWireIdx) + 8.0));
        if (missedWires) {
            phase_ = Phase::Bolter;
            ++bolterCount_;
            lastLso_.call = LsoCallKind::Bolter;
            lastLso_.text = lsoCallText(LsoCallKind::Bolter);
            storeLsoReport(ctx.world, ctx.vehicleId, lastLso_);
            ActuatorCommand a{};
            a.throttle = 1.0;
            a.gearDown = 1.0;
            a.flaps = 0.5;
            a.brakeLeft = a.brakeRight = 0.0;
            a.elevator = clamp1(-4.5 * (10.0 * kDeg - theta) + 1.0 * q);
            a.aileron = clamp1(-2.5 * phi - 0.6 * p);
            a.rudder = clamp1(-2.0 * geo::wrapPi(finalCourse - psi) + 0.5 * r);
            return a;
        }

        if (relSpeedMs < 1.5) {
            stoppedS_ += dt;
            if (stoppedS_ >= 0.5) phase_ = Phase::Trapped;
        } else {
            stoppedS_ = 0.0;
        }

        ActuatorCommand a{};
        // Navy/PLAN SOP: MIL power immediately on touchdown until wire arrestment is clearly established,
        // then cut to idle and apply wheel brakes so native JSBSim FGLGear tires hold on the moving deck!
        a.throttle = wireDecelerating ? 0.0 : 0.85;
        a.gearDown = 1.0;
        a.flaps = 1.0;
        a.brakeLeft = a.brakeRight = (relSpeedMs < 18.0 && wireDecelerating) ? 1.0 : 0.0;
        const double surfScale = std::clamp((relSpeedMs - 4.0) / 18.0, 0.0, 1.0);
        a.aileron = surfScale * clamp1(-2.0 * phi - 0.5 * p);
        a.rudder = surfScale * clamp1(-2.2 * geo::wrapPi(finalCourse - psi) + 0.5 * r);
        a.elevator = surfScale * clamp1(2.2 * (theta - 0.02) + 0.6 * q);
        return a;
    }

    // --- Phase::Final: Moving-carrier 3.5 deg optical glideslope with exact angled-deck lead ---
    const double aimAlong = carrier.geometry.wireStationAlongM(targetWireIdx); // #3 on 4-wire, #2 on 3-wire
    const double rangeToAim = aimAlong - alongM;

    // Exact moving-carrier lineup vector: steer relative-to-carrier velocity along angled centerline
    // with cross-track & cross-rate damping, then add ship NED velocity and subtract ambient wind!
    const double lookaheadM = std::clamp(0.25 * std::max(rangeToAim, 120.0), 80.0, 420.0);
    const double crossGain = -std::atan2(crossM + 1.5 * relRgtMs, lookaheadM);
    const double deltaTrack = std::clamp(crossGain, -0.45, 0.45);
    const double uDesN = std::cos(deltaTrack) * uFwdN + std::sin(deltaTrack) * uRgtN;
    const double uDesE = std::cos(deltaTrack) * uFwdE + std::sin(deltaTrack) * uRgtE;

    double windN = 0.0, windE = 0.0;
    estimateWindNed(s, windN, windE);
    const double tasPerCas = s.airspeedTrueMs / std::max(s.airspeedCalibratedMs, 1.0);
    const double targetTasMs = approachCasMs_ * std::clamp(tasPerCas, 0.95, 1.15);

    const double shipMinusWindN = carrier.velocityNedMs[0] - windN;
    const double shipMinusWindE = carrier.velocityNedMs[1] - windE;
    const double proj = shipMinusWindN * uDesN + shipMinusWindE * uDesE;
    const double relMagDes = std::max(targetTasMs - proj, 25.0);
    const double airDesN = shipMinusWindN + relMagDes * uDesN;
    const double airDesE = shipMinusWindE + relMagDes * uDesE;
    const double headingDes = geo::wrapTwoPi(std::atan2(airDesE, airDesN));

    // Exact 3.5 deg IFLOLS optical glideslope vertical speed (NO FLARE!)
    // Matches evaluateLsoCall's optical datum exactly so the amber meatball stays centered,
    // stern ramp clearance stays >= 3 m, and the tailhook sweeps cleanly across Wire #3 (61.1 m).
    double aimLocal[3] = {0.0, 0.0, 0.0};
    carrier.geometry.touchdownAimLocal(aimLocal[0], aimLocal[1], aimLocal[2]);
    double aimLat = 0.0, aimLon = 0.0, aimDeckMsl = carrier.geometry.deckHeightMslM;
    effects::carrier_math::shipLocalToGeodetic(carrier, aimLocal, aimLat, aimLon, aimDeckMsl);

    const double closingFwd = std::max(relFwdMs, 35.0);
    const double vzFeedforward = -closingFwd * std::tan(glideslopeRad_);
    // Continue the 3.5 deg glideslope straight through Wire #3 onto the steel deck (no flare, no flat float!).
    // Critically damped outer loop gain (0.24/s << 1/tau_vz) + bounded correction eliminates vertical phugoid
    // and stern-burble ballooning, planting the Hornet smoothly at ~-3.3 m/s right onto Wire #3.
    const double targetMsl = aimDeckMsl + 2.65 + std::max(rangeToAim, -40.0) * std::tan(glideslopeRad_);
    const double altErr = targetMsl - s.altitudeMslM;
    const double maxCorr = (rangeToAim < 250.0) ? 2.0 : 3.0;
    const double vzCmd = std::clamp(vzFeedforward + 0.24 * altErr,
                                    std::max(vzFeedforward - maxCorr, -5.5),
                                    std::min(vzFeedforward + maxCorr, -0.8));

    VelocityCommand v{};
    v.airspeedMs = targetTasMs;
    v.headingRad = headingDes;
    v.verticalSpeedMs = vzCmd;
    return v;
}

void CarrierRecoveryBehavior::configure(ActuatorCommand& out) const noexcept {
    if (phase_ == Phase::DeltaHold) {
        out.gearDown = 0.0;
        out.flaps = 0.0;
        return;
    }
    if (phase_ == Phase::Bolter || phase_ == Phase::WaveOff) {
        out.gearDown = gearUp_ ? 0.0 : 1.0;
        out.flaps = gearUp_ ? 0.0 : 0.5;
        out.brakeLeft = out.brakeRight = 0.0;
        return;
    }
    out.gearDown = 1.0;
    out.flaps = 1.0;
}

bool CarrierRecoveryBehavior::progress(ActivityProgress& out) const noexcept {
    out.distanceToGoM = std::max(lastLso_.rangeToTouchdownM, 0.0);
    out.crossTrackM = lastLso_.lineupErrorM;
    switch (phase_) {
    case Phase::DeltaHold: out.percent = 10.0; break;
    case Phase::Final: out.percent = std::clamp(85.0 - 0.03 * std::max(lastLso_.rangeToTouchdownM, 0.0), 15.0, 85.0); break;
    case Phase::TouchdownTrap: out.percent = 92.0; break;
    case Phase::Trapped: out.percent = 100.0; break;
    case Phase::Bolter: out.percent = 40.0; break;
    case Phase::WaveOff: out.percent = 30.0; break;
    }
    return true;
}

// ============================================================================
// Zero-ABI-change dispatch hooks for LaunchBehavior & RecoveryBehavior
// ============================================================================

namespace detail {

namespace {

struct LaunchSlot {
    std::unique_ptr<Behavior> impl;
};

struct RecoverySlot {
    std::unique_ptr<Behavior> impl;
};

struct SideTables {
    std::mutex mutex;
    std::unordered_map<const LaunchBehavior*, LaunchSlot> launches;
    std::unordered_map<const RecoveryBehavior*, RecoverySlot> recoveries;
};

SideTables& sideTables() {
    static SideTables t;
    return t;
}

} // namespace

void attachCarrierLaunch(const LaunchBehavior* owner, CarrierLaunchMode mode,
                         const ControlContext& ctx, const BehaviorCommand& command) {
    std::unique_ptr<Behavior> b;
    switch (mode) {
    case CarrierLaunchMode::Catapult: b = std::make_unique<CarrierCatapultBehavior>(); break;
    case CarrierLaunchMode::Proceed: b = std::make_unique<CarrierProceedBehavior>(); break;
    case CarrierLaunchMode::JoinUp: b = std::make_unique<CarrierJoinUpBehavior>(); break;
    case CarrierLaunchMode::Runway: return;
    }
    b->start(ctx, command);
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    if (st.launches.size() > 64) st.launches.clear();
    st.launches[owner] = LaunchSlot{std::move(b)};
}

bool updateCarrierLaunch(const LaunchBehavior* owner, const ControlContext& ctx,
                         const Command& in, Command& out) {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.launches.find(owner);
    if (it == st.launches.end() || !it->second.impl) return false;
    out = it->second.impl->update(ctx, in);
    return true;
}

bool finishedCarrierLaunch(const LaunchBehavior* owner) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.launches.find(owner);
    return it != st.launches.end() && it->second.impl && it->second.impl->finished();
}

bool progressCarrierLaunch(const LaunchBehavior* owner, ActivityProgress& out) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.launches.find(owner);
    if (it == st.launches.end() || !it->second.impl) return false;
    return it->second.impl->progress(out);
}

void configureCarrierLaunch(const LaunchBehavior* owner, ActuatorCommand& out) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.launches.find(owner);
    if (it != st.launches.end() && it->second.impl && it->second.impl->configures()) {
        it->second.impl->configure(out);
    }
}

void releaseCarrierLaunch(const LaunchBehavior* owner) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    st.launches.erase(owner);
}

void attachCarrierRecovery(const RecoveryBehavior* owner, CarrierRecoveryMode mode,
                           const ControlContext& ctx, const BehaviorCommand& command) {
    std::unique_ptr<Behavior> b;
    switch (mode) {
    case CarrierRecoveryMode::Carrier: b = std::make_unique<CarrierRecoveryBehavior>(); break;
    case CarrierRecoveryMode::Delta: b = std::make_unique<CarrierDeltaBehavior>(); break;
    case CarrierRecoveryMode::Runway: return;
    }
    b->start(ctx, command);
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    if (st.recoveries.size() > 64) st.recoveries.clear();
    st.recoveries[owner] = RecoverySlot{std::move(b)};
}

bool updateCarrierRecovery(const RecoveryBehavior* owner, const ControlContext& ctx,
                           const Command& in, Command& out) {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.recoveries.find(owner);
    if (it == st.recoveries.end() || !it->second.impl) return false;
    out = it->second.impl->update(ctx, in);
    return true;
}

bool finishedCarrierRecovery(const RecoveryBehavior* owner) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.recoveries.find(owner);
    return it != st.recoveries.end() && it->second.impl && it->second.impl->finished();
}

bool progressCarrierRecovery(const RecoveryBehavior* owner, ActivityProgress& out) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.recoveries.find(owner);
    if (it == st.recoveries.end() || !it->second.impl) return false;
    return it->second.impl->progress(out);
}

void configureCarrierRecovery(const RecoveryBehavior* owner, ActuatorCommand& out) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    auto it = st.recoveries.find(owner);
    if (it != st.recoveries.end() && it->second.impl && it->second.impl->configures()) {
        it->second.impl->configure(out);
    }
}

void releaseCarrierRecovery(const RecoveryBehavior* owner) noexcept {
    auto& st = sideTables();
    std::lock_guard<std::mutex> lock(st.mutex);
    st.recoveries.erase(owner);
}

} // namespace detail

} // namespace fsim::control
