// Verification tests for Track 3:
//  - Dynamic 6-DOF sea-surface aircraft carrier physics (fsim.ship)
//  - Real JSBSim F/A-18C catapult launch off moving Sea-State 3 carrier
//  - Real JSBSim F/A-18C #3-wire hydraulic arrested trap to full stop relative to moving deck
//  - Missed-wire Bolter go-around, LSO calls & Wave-Off override, Case I Proceed/JoinUp/Delta
//  - AGCAS terrain avoidance pull-up before CFIT, Keep-In/Keep-Out geofence, 3-D CPA collision avoidance
//  - Formation templates/keep-in-zone/package lead succession, VehicleSettings, and VI Features closure

#include "mode_flights.h"

#include "fsim/Carrier.h"
#include "simulation/environment/Carrier.h"
#include "simulation/flight_control/CarrierOps.h"
#include "simulation/flight_control/Features.h"
#include "simulation/flight_control/FormationTemplates.h"
#include "simulation/flight_control/SafetyFa.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

using namespace fsim;
using namespace fsim::control;
using namespace fsim::effects;
using namespace fsim::modes;

namespace {

constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

struct ScopedCarrierBinding {
    explicit ScopedCarrierBinding(const ICarrierQuery* q) { bindCarrierQuery(nullptr, q, true); }
    ~ScopedCarrierBinding() {
        clearCarrierOverrides(nullptr);
        bindCarrierQuery(nullptr, nullptr, true);
    }
};

CarrierSpec makeSeaState3Carrier(double latDeg = 32.5, double lonDeg = -117.5, double speedMs = 12.0, int seaState = 3) {
    CarrierSpec spec = makeCarrierPreset("CVN-68");
    spec.latitudeRad = latDeg * kDeg2Rad;
    spec.longitudeRad = lonDeg * kDeg2Rad;
    spec.headingRad = 0.0; // Steaming due North into head seas/wind
    spec.speedMs = speedMs;
    spec.seaState = seaState;
    spec.waveDirectionRad = 0.0;
    spec.seed = 0x43564E3738ull;
    return spec;
}

const SupportInfo& requireSupport(const session::World& w, std::uint32_t v, std::string_view feat) {
    const SupportInfo* s = w.support(v, feat);
    REQUIRE(s != nullptr);
    return *s;
}

} // namespace

// ============================================================================
// 1. Dynamic 6-DOF Carrier Physics (Sea-State 0..6, WOD, Burble, Deck Contact)
// ============================================================================

TEST_CASE("carrier: 6-DOF sea-state 0..6 motion, WOD, stern burble, and moving-deck contact", "[carrier_vi]") {
    CarrierGeometry g{};
    CHECK(g.lengthM == Catch::Approx(332.8));
    CHECK(g.flightDeckWidthM == Catch::Approx(76.8));
    CHECK(g.deckHeightMslM == Catch::Approx(20.1));
    CHECK(g.angledDeckDeg == Catch::Approx(-9.15));
    CHECK(g.catapultStrokeM == Catch::Approx(94.5));
    CHECK(g.glideslopeDeg == Catch::Approx(3.5));
    // 4 Mk 7 Mod 3 wires spaced 12.2 m centered 55 m forward of ramp
    CHECK(g.wireStationAlongM(0) == Catch::Approx(36.7));
    CHECK(g.wireStationAlongM(1) == Catch::Approx(48.9));
    CHECK(g.wireStationAlongM(2) == Catch::Approx(61.1));
    CHECK(g.wireStationAlongM(3) == Catch::Approx(73.3));
    CHECK(0.5 * (g.wireStationAlongM(1) + g.wireStationAlongM(2)) == Catch::Approx(55.0));

    // Deterministic repeatability & monotonic wave amplitude across sea states 0, 3, 6
    CarrierFleet f0, f3a, f3b, f6;
    const auto id0 = f0.addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 0));
    const auto id3a = f3a.addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 3));
    const auto id3b = f3b.addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 3));
    const auto id6 = f6.addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 6));

    double maxPitch0 = 0.0, maxPitch3 = 0.0, maxPitch6 = 0.0;
    double maxHeave3 = 0.0, maxHeave6 = 0.0;
    for (int k = 0; k < 200; ++k) {
        f0.step(0.1);
        f3a.step(0.1);
        f3b.step(0.1);
        f6.step(0.1);
        CarrierState s0{}, s3a{}, s3b{}, s6{};
        REQUIRE(f0.carrierState(id0, s0));
        REQUIRE(f3a.carrierState(id3a, s3a));
        REQUIRE(f3b.carrierState(id3b, s3b));
        REQUIRE(f6.carrierState(id6, s6));

        // Exact determinism across identical seeds
        CHECK(s3a.heaveDownM == s3b.heaveDownM);
        CHECK(s3a.pitchRad == s3b.pitchRad);
        CHECK(s3a.rollRad == s3b.rollRad);
        CHECK(s3a.positionEcef[0] == s3b.positionEcef[0]);

        maxPitch0 = std::max(maxPitch0, std::abs(s0.pitchRad));
        maxPitch3 = std::max(maxPitch3, std::abs(s3a.pitchRad));
        maxPitch6 = std::max(maxPitch6, std::abs(s6.pitchRad));
        maxHeave3 = std::max(maxHeave3, std::abs(s3a.heaveDownM));
        maxHeave6 = std::max(maxHeave6, std::abs(s6.heaveDownM));
    }

    CHECK(maxPitch0 == Catch::Approx(0.0).margin(1e-12));
    CHECK(maxPitch3 > 0.0008);
    CHECK(maxPitch6 > maxPitch3 * 2.0);
    CHECK(maxHeave3 > 0.04);
    CHECK(maxHeave6 > maxHeave3 * 2.0);

    // Steady steaming distance over 20 s at 12 m/s = 240 m North
    CarrierState st0{};
    REQUIRE(f0.carrierState(id0, st0));
    const double dNorthM = (st0.latitudeRad - 32.5 * kDeg2Rad) * carrier_math::kEarthMeanR;
    CHECK(dNorthM == Catch::Approx(240.0).margin(2.0));

    // Wind-Over-Deck (WOD): ship steaming North at 12 m/s into 6 m/s northerly headwind -> 18 m/s axial headwind
    const double ambientWindNed[3] = {-6.0, 0.0, 0.0};
    double wodNed[3] = {0.0, 0.0, 0.0};
    double headwind = 0.0, crosswind = 0.0;
    REQUIRE(f0.windOverDeck(id0, ambientWindNed, wodNed, headwind, crosswind));
    CHECK(headwind == Catch::Approx(18.0).margin(0.1));
    CHECK(std::abs(crosswind) < 0.2);

    // Sample deck contact on Sea-State 6 pitching/rolling carrier (bow vs stern height & vertical velocity differ!)
    CarrierState st6{};
    REQUIRE(f6.carrierState(id6, st6));
    double bowLat = 0, bowLon = 0, bowAlt = 0;
    double sternLat = 0, sternLon = 0, sternAlt = 0;
    const double bowLocal[3] = {140.0, 0.0, -g.deckHeightMslM};
    const double sternLocal[3] = {-140.0, 0.0, -g.deckHeightMslM};
    carrier_math::shipLocalToGeodetic(st6, bowLocal, bowLat, bowLon, bowAlt);
    carrier_math::shipLocalToGeodetic(st6, sternLocal, sternLat, sternLon, sternAlt);

    DeckContactSample bowSample{}, sternSample{};
    REQUIRE(f6.sampleDeckContact(bowLat, bowLon, bowAlt + 1.0, bowSample));
    REQUIRE(f6.sampleDeckContact(sternLat, sternLon, sternAlt + 1.0, sternSample));
    CHECK(bowSample.isCarrierDeck);
    CHECK(sternSample.isCarrierDeck);
    CHECK(bowSample.deckHeightMslM == Catch::Approx(bowAlt).margin(0.05));
    CHECK(sternSample.deckHeightMslM == Catch::Approx(sternAlt).margin(0.05));
    CHECK(bowSample.deckVelocityNedMs[0] == Catch::Approx(12.0).margin(1.5));
    // Normal is unit length pointing upward (negative Down in NED)
    const double nMag = std::hypot(std::hypot(bowSample.deckNormalNed[0], bowSample.deckNormalNed[1]), bowSample.deckNormalNed[2]);
    CHECK(nMag == Catch::Approx(1.0).margin(1e-6));
    CHECK(bowSample.deckNormalNed[2] < -0.95);

    // Stern ramp burble downdraft peaks ~90 m behind the ramp and is near zero far forward
    double burbleLat = 0, burbleLon = 0, burbleAlt = 0;
    const double behindRampLocal[3] = {g.rampStartXM - 90.0, 4.0, -(g.deckHeightMslM + 10.0)};
    carrier_math::shipLocalToGeodetic(st0, behindRampLocal, burbleLat, burbleLon, burbleAlt);
    double burbleBehind[3] = {0.0, 0.0, 0.0};
    f0.sampleBurbleWindNed(burbleLat, burbleLon, burbleAlt, ambientWindNed, burbleBehind);
    CHECK(burbleBehind[2] > 1.2); // Real downdraft (+down in NED) behind stern ramp!

    double fwdLat = 0, fwdLon = 0, fwdAlt = 0;
    const double aheadBowLocal[3] = {250.0, 0.0, -(g.deckHeightMslM + 10.0)};
    carrier_math::shipLocalToGeodetic(st0, aheadBowLocal, fwdLat, fwdLon, fwdAlt);
    double burbleAhead[3] = {0.0, 0.0, 0.0};
    f0.sampleBurbleWindNed(fwdLat, fwdLon, fwdAlt, ambientWindNed, burbleAhead);
    CHECK(std::abs(burbleAhead[2]) < 1e-6);
}

// ============================================================================
// 2. Real JSBSim F/A-18C Catapult Launch off Moving Sea-State 3 Carrier
// ============================================================================

TEST_CASE("carrier: F/A-18C catapult launch off moving Sea-State 3 carrier clears bow and climbs out", "[carrier_vi]") {
    auto fleet = std::make_shared<CarrierFleet>();
    const auto cvn = fleet->addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 3));
    ScopedCarrierBinding bind(fleet.get());

    CarrierState st0{};
    REQUIRE(fleet->carrierState(cvn, st0));
    const auto cat0 = st0.geometry.catapultTrack(0);
    double startLat = 0, startLon = 0, startAlt = 0;
    const double catStartLocal[3] = {cat0.startX, cat0.startY, -st0.geometry.deckHeightMslM};
    carrier_math::shipLocalToGeodetic(st0, catStartLocal, startLat, startLon, startAlt);

    session::WorldOptions opts = modes::options("carrier-catapult-fa18c");
    opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
    session::World w(opts);
    // 5 m/s headwind from North + 12 m/s ship steaming North -> 17 m/s (~33 kt) Wind-Over-Deck!
    sim::EnvironmentState env = w.environment();
    env.windSpeedMs = 5.0;
    env.windDirectionDeg = 0.0;
    w.setEnvironment(env);

    session::VehicleSpec spec{};
    spec.name = "hornet-cat1";
    spec.type = "jsbsim:fa18c";
    spec.initial.latitudeDeg = startLat * kRad2Deg;
    spec.initial.longitudeDeg = startLon * kRad2Deg;
    spec.initial.altitudeMslM = startAlt + 2.1;
    spec.initial.headingDeg = (st0.steadyHeadingRad + cat0.headingOffsetRad) * kRad2Deg;
    spec.initial.airspeedTrueMs = 0.0;
    spec.initial.onGround = true;
    spec.initial.fuelFraction = 0.65;
    const auto id = w.createVehicle(spec);
    REQUIRE(id != 0);

    CarrierDeckEffectConfig dcfg{};
    dcfg.carrierId = cvn;
    dcfg.targetCatapultEndAirspeedMs = 76.0;
    auto deckEffPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
    CarrierDeckEffect* deckEff = deckEffPtr.get();
    REQUIRE(w.addEffect(id, std::move(deckEffPtr)));

    // Engage launch bar on Cat #1 & submit A-GRA carrier catapult launch behavior
    deckEff->armCatapult(0, 76.0);
    BehaviorCommand launchCmd{};
    launchCmd.id = "launch";
    launchCmd.params["carrier_mode"] = static_cast<double>(CarrierLaunchMode::Catapult);
    launchCmd.params["carrier_id"] = static_cast<double>(cvn);
    launchCmd.params["catapult"] = 0.0;
    launchCmd.params["complete_agl_m"] = 140.0;
    const CommandResult accepted = w.submit(id, launchCmd);
    REQUIRE(accepted.accepted());

    const double stepDt = w.dt() * w.frameSkip();
    bool fired = false;
    bool released = false;
    double minMslAfterRelease = 1e9;
    double maxMsl = 0.0;
    double endAirspeedMs = 0.0;
    double peakG = 0.0;
    double strokeDurS = 0.0;

    // 14 seconds total (< 2 s wall-clock): 0.8 s tension spool + ~2.4 s catapult stroke + 10.8 s bow clearance & climb
    const unsigned totalSteps = stepsFor(w, 14.0);
    for (unsigned step = 0; step < totalSteps; ++step) {
        const double t = step * stepDt;
        if (!fired && t >= 0.8) {
            deckEff->fireCatapult();
            fired = true;
        }
        fleet->step(stepDt);
        w.step();

        const sim::VehicleState* vs = w.vehicleState(id);
        REQUIRE(vs != nullptr);
        const CarrierDeckTelemetry tel = deckEff->telemetry();

        if (tel.catapultPhase == CatapultPhase::Released) {
            if (!released) {
                released = true;
                endAirspeedMs = tel.catapultEndAirspeedMs;
                peakG = tel.catapultPeakG;
                strokeDurS = tel.catapultStrokeDurationS;
            }
            minMslAfterRelease = std::min(minMslAfterRelease, vs->altitudeMslM);
        }
        maxMsl = std::max(maxMsl, vs->altitudeMslM);
    }

    const sim::VehicleState* finalVs = w.vehicleState(id);
    REQUIRE(finalVs != nullptr);
    INFO("endAirspeed=" << endAirspeedMs << " m/s, peakG=" << peakG << " g, strokeDur=" << strokeDurS
                        << " s, minBowMsl=" << minMslAfterRelease << " m, finalAlt=" << finalVs->altitudeMslM
                        << " m, finalVz=" << -finalVs->velocityNedMs[2] << " m/s, gear=" << finalVs->gearPosition);

    CHECK(released);
    CHECK(endAirspeedMs >= 70.0);
    CHECK(peakG >= 1.8);
    CHECK(peakG <= 6.0);
    CHECK(strokeDurS >= 1.2);
    CHECK(strokeDurS <= 4.0);
    // Must clear the bow without dropping into the sea (deck is 20.1 m MSL)
    CHECK(minMslAfterRelease >= 14.0);
    CHECK(!finalVs->onGround);
    CHECK(maxMsl >= 100.0);
    CHECK(finalVs->altitudeMslM >= 95.0);
    CHECK(finalVs->gearPosition < 0.25); // Gear cleaned up during climbout!
}

// ============================================================================
// 3. Real JSBSim F/A-18C #3-Wire Arrested Trap on Moving Sea-State 3 Carrier
// ============================================================================

TEST_CASE("carrier: F/A-18C #3-wire hydraulic arrested trap to full stop on moving Sea-State 3 carrier", "[carrier_vi]") {
    auto fleet = std::make_shared<CarrierFleet>();
    const auto cvn = fleet->addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 3));
    ScopedCarrierBinding bind(fleet.get());

    CarrierState st0{};
    REQUIRE(fleet->carrierState(cvn, st0));

    // Place F/A-18C at the canonical US Navy "3/4-mile Ball" (~1,350 m aft of Wire #3) on 3.5 deg IFLOLS glideslope
    const double aimAlong = st0.geometry.wireStationAlongM(2); // Wire #3 = 61.1 m
    const double rangeAftM = 1350.0;
    const double startAlong = aimAlong - rangeAftM;
    double sx = 0, sy = 0;
    st0.geometry.angledToShipXY(startAlong, 0.0, sx, sy);
    const double startHAboveDeck = 2.65 + rangeAftM * std::tan(3.5 * kDeg2Rad);
    const double startLocal[3] = {sx, sy, -(st0.geometry.deckHeightMslM + startHAboveDeck)};
    double startLat = 0, startLon = 0, startAlt = 0;
    carrier_math::shipLocalToGeodetic(st0, startLocal, startLat, startLon, startAlt);

    session::WorldOptions opts = modes::options("carrier-trap-fa18c");
    opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
    session::World w(opts);
    sim::EnvironmentState env = w.environment();
    env.windSpeedMs = 5.0;
    env.windDirectionDeg = 0.0;
    w.setEnvironment(env); // 5 m/s headwind from North

    // Compute exact crabbed initial heading so aircraft starts lined up with moving angled deck
    const double finalCourse = st0.finalApproachCourseRad();
    const double initTas = 69.0;
    const double uN = std::cos(finalCourse), uE = std::sin(finalCourse);
    const double shipMinusWindN = st0.velocityNedMs[0] - (-5.0);
    const double shipMinusWindE = st0.velocityNedMs[1] - 0.0;
    const double relMag = initTas - (shipMinusWindN * uN + shipMinusWindE * uE);
    const double initHdgDeg = std::atan2(shipMinusWindE + relMag * uE, shipMinusWindN + relMag * uN) * kRad2Deg;

    session::VehicleSpec spec{};
    spec.name = "hornet-trap";
    spec.type = "jsbsim:fa18c";
    spec.initial.latitudeDeg = startLat * kRad2Deg;
    spec.initial.longitudeDeg = startLon * kRad2Deg;
    spec.initial.altitudeMslM = startAlt;
    spec.initial.headingDeg = initHdgDeg;
    spec.initial.airspeedTrueMs = initTas;
    spec.initial.onGround = false;
    spec.initial.fuelFraction = 0.35; // Typical carrier recovery weight (~16,500-18,000 kg)
    const auto id = w.createVehicle(spec);
    REQUIRE(id != 0);

    CarrierDeckEffectConfig dcfg{};
    dcfg.carrierId = cvn;
    dcfg.targetWireRunoutM = 92.0;
    auto deckEffPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
    CarrierDeckEffect* deckEff = deckEffPtr.get();
    deckEff->setHookCommand(true, true); // Tailhook down for arrested recovery
    REQUIRE(w.addEffect(id, std::move(deckEffPtr)));

    BehaviorCommand recCmd{};
    recCmd.id = "recovery";
    recCmd.params["carrier_mode"] = static_cast<double>(CarrierRecoveryMode::Carrier);
    recCmd.params["carrier_id"] = static_cast<double>(cvn);
    recCmd.params["hook_down"] = 1.0;
    recCmd.params["approach_speed_ms"] = 69.0;
    recCmd.params["glideslope_deg"] = 3.5;
    REQUIRE(w.submit(id, recCmd).accepted());

    const double stepDt = w.dt() * w.frameSkip();
    bool sawLsoReport = false;
    bool caughtWire = false;
    int wireCaught = 0;
    double maxRunoutM = 0.0;
    double peakWireG = 0.0;
    double minRelSpeedAfterTrap = 1e9;
    bool sawVisualWireDeflect = false;

    const unsigned totalSteps = stepsFor(w, 34.0);
    for (unsigned step = 0; step < totalSteps; ++step) {
        fleet->step(stepDt);
        w.step();

        LsoReport lso{};
        if (lastLsoReport(nullptr, id, lso) && lso.call != LsoCallKind::None) {
            sawLsoReport = true;
        }

        const CarrierDeckTelemetry tel = deckEff->telemetry();
        if (tel.wireCaught >= 1 && tel.wireCaught <= 4) {
            caughtWire = true;
            wireCaught = tel.wireCaught;
            maxRunoutM = std::max(maxRunoutM, tel.wireRunoutM);
            peakWireG = std::max(peakWireG, tel.wirePeakG);
            minRelSpeedAfterTrap = std::min(minRelSpeedAfterTrap, tel.relativeDeckSpeedMs);
            const auto ov = fleet->visualOverlay(cvn);
            if (ov.wireEngaged[static_cast<std::size_t>(wireCaught - 1)]) {
                sawVisualWireDeflect = true;
            }
            if (tel.arrestPhase == ArrestPhase::Arrested && tel.relativeDeckSpeedMs < 1.0) {
                break;
            }
        }
    }

    // Hold 3 additional seconds AFTER Arrested strictly via native JSBSim FGLGear wheel brakes
    // (ZERO artificial hold force in CarrierDeckEffect!) on the moving Sea-State 3 carrier!
    double maxDriftAfterStopMs = 0.0;
    if (caughtWire) {
        for (unsigned holdStep = 0; holdStep < stepsFor(w, 3.0); ++holdStep) {
            fleet->step(stepDt);
            w.step();
            maxDriftAfterStopMs = std::max(maxDriftAfterStopMs, deckEff->telemetry().relativeDeckSpeedMs);
        }
    }

    const CarrierDeckTelemetry finalTel = deckEff->telemetry();
    const sim::VehicleState* finalVs = w.vehicleState(id);
    REQUIRE(finalVs != nullptr);
    CarrierState stEnd{};
    REQUIRE(fleet->carrierState(cvn, stEnd));
    DeckContactSample finalDeck{};
    const bool stillOnDeck = fleet->sampleDeckContact(finalVs->latitudeRad, finalVs->longitudeRad,
                                                      finalVs->altitudeMslM, finalDeck);

    INFO("wireCaught=#" << wireCaught << ", maxRunout=" << maxRunoutM << " m, peakWireG=" << peakWireG
                        << " g, minRelSpeed=" << minRelSpeedAfterTrap << " m/s, finalRelSpeed="
                        << finalTel.relativeDeckSpeedMs << " m/s, maxDriftAfterStop=" << maxDriftAfterStopMs
                        << " m/s, arrestPhase=" << static_cast<int>(finalTel.arrestPhase)
                        << ", alongM=" << finalDeck.angledAlongM);

    CHECK(sawLsoReport);
    CHECK(caughtWire);
    CHECK(wireCaught >= 1);
    CHECK(wireCaught <= 4);
    CHECK(sawVisualWireDeflect);
    CHECK(maxRunoutM > 15.0);
    CHECK(maxRunoutM < 130.0); // Stopped within deck runout without running off angled bow!
    CHECK(peakWireG >= 1.2);
    CHECK(finalTel.arrestPhase == ArrestPhase::Arrested);
    CHECK(minRelSpeedAfterTrap < 1.5);
    CHECK(maxDriftAfterStopMs < 1.5); // Native JSBSim wheel brakes hold aircraft stationary on moving deck!
    CHECK(finalTel.wireCableTensionN == Catch::Approx(0.0)); // Cable retracted / unhooked after arrestment!
    CHECK(stillOnDeck);
    CHECK(finalDeck.angledAlongM < stEnd.geometry.angledDeckLengthM);
}

// ============================================================================
// 4. Missed-Wire Bolter Go-Around, LSO Wave-Off Override & Carrier Sub-Modes
// ============================================================================

TEST_CASE("carrier: missed-wire Bolter go-around, LSO Wave-Off override, Delta hold, and F-16C R3 refusal", "[carrier_vi]") {
    auto fleet = std::make_shared<CarrierFleet>();
    const auto cvn = fleet->addCarrier(makeSeaState3Carrier(32.5, -117.5, 12.0, 3));
    ScopedCarrierBinding bind(fleet.get());

    CarrierState st0{};
    REQUIRE(fleet->carrierState(cvn, st0));

    // --- Part A: Missed-wire Bolter (hook stowed -> touchdowns on angled deck, full-power go-around off bow) ---
    {
        const double aimAlong = st0.geometry.wireStationAlongM(2);
        const double rangeAftM = 1250.0;
        double sx = 0, sy = 0;
        st0.geometry.angledToShipXY(aimAlong - rangeAftM, 0.0, sx, sy);
        const double startH = 2.65 + rangeAftM * std::tan(3.5 * kDeg2Rad);
        const double startLocal[3] = {sx, sy, -(st0.geometry.deckHeightMslM + startH)};
        double startLat = 0, startLon = 0, startAlt = 0;
        carrier_math::shipLocalToGeodetic(st0, startLocal, startLat, startLon, startAlt);

        session::WorldOptions opts = modes::options("carrier-bolter-fa18c");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.windSpeedMs = 5.0;
        env.windDirectionDeg = 0.0;
        w.setEnvironment(env);

        const double finalCourse = st0.finalApproachCourseRad();
        const double initTas = 69.0;
        const double uN = std::cos(finalCourse), uE = std::sin(finalCourse);
        const double shipMinusWindN = st0.velocityNedMs[0] - (-5.0);
        const double shipMinusWindE = st0.velocityNedMs[1];
        const double relMag = initTas - (shipMinusWindN * uN + shipMinusWindE * uE);
        const double initHdgDeg = std::atan2(shipMinusWindE + relMag * uE, shipMinusWindN + relMag * uN) * kRad2Deg;

        session::VehicleSpec spec{};
        spec.name = "hornet-bolter";
        spec.type = "jsbsim:fa18c";
        spec.initial.latitudeDeg = startLat * kRad2Deg;
        spec.initial.longitudeDeg = startLon * kRad2Deg;
        spec.initial.altitudeMslM = startAlt;
        spec.initial.headingDeg = initHdgDeg;
        spec.initial.airspeedTrueMs = initTas;
        spec.initial.fuelFraction = 0.35;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);

        CarrierDeckEffectConfig dcfg{};
        dcfg.carrierId = cvn;
        auto deckEffPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
        CarrierDeckEffect* deckEff = deckEffPtr.get();
        deckEff->setHookCommand(false, true); // Hook stowed -> guaranteed missed wires / Bolter!
        REQUIRE(w.addEffect(id, std::move(deckEffPtr)));

        BehaviorCommand recCmd{};
        recCmd.id = "recovery";
        recCmd.params["carrier_mode"] = static_cast<double>(CarrierRecoveryMode::Carrier);
        recCmd.params["carrier_id"] = static_cast<double>(cvn);
        recCmd.params["hook_down"] = 0.0;
        recCmd.params["approach_speed_ms"] = 69.0;
        REQUIRE(w.submit(id, recCmd).accepted());

        const double stepDt = w.dt() * w.frameSkip();
        bool sawBolter = false;
        double minAltM = 1e9;
        double maxAltAfterTouchdown = 0.0;
        bool touchedDeck = false;

        for (unsigned step = 0; step < stepsFor(w, 36.0); ++step) {
            fleet->step(stepDt);
            w.step();
            const sim::VehicleState* vs = w.vehicleState(id);
            REQUIRE(vs != nullptr);
            minAltM = std::min(minAltM, vs->altitudeMslM);
            if (vs->onGround) touchedDeck = true;
            if (touchedDeck) maxAltAfterTouchdown = std::max(maxAltAfterTouchdown, vs->altitudeMslM);

            const CarrierDeckTelemetry tel = deckEff->telemetry();
            LsoReport lso{};
            if (tel.bolterDetected || (lastLsoReport(nullptr, id, lso) && lso.call == LsoCallKind::Bolter)) {
                sawBolter = true;
            }
        }

        const sim::VehicleState* finalVs = w.vehicleState(id);
        REQUIRE(finalVs != nullptr);
        INFO("touchedDeck=" << touchedDeck << ", sawBolter=" << sawBolter << ", minAlt=" << minAltM
                            << ", maxAltAfter=" << maxAltAfterTouchdown << ", finalAlt=" << finalVs->altitudeMslM);
        CHECK(deckEff->telemetry().wireCaught == 0);
        CHECK(sawBolter);
        CHECK(minAltM >= 15.0);                // Never fell into the sea off the angled bow
        CHECK(finalVs->altitudeMslM >= 110.0); // Climbed safely away on Bolter go-around!
        CHECK(!finalVs->onGround);
    }

    // --- Part B: LSO Wave-Off Override, Delta Hold, Proceed, JoinUp, and F-16C R3 refusal ---
    {
        fleet->reset();
        REQUIRE(fleet->carrierState(cvn, st0));

        session::WorldOptions opts = modes::options("carrier-overrides-and-modes");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);

        const double aimAlong = st0.geometry.wireStationAlongM(2);
        double sx = 0, sy = 0;
        st0.geometry.angledToShipXY(aimAlong - 900.0, 0.0, sx, sy);
        const double startLocal[3] = {sx, sy, -(st0.geometry.deckHeightMslM + 65.0)};
        double startLat = 0, startLon = 0, startAlt = 0;
        carrier_math::shipLocalToGeodetic(st0, startLocal, startLat, startLon, startAlt);

        session::VehicleSpec spec{};
        spec.name = "hornet-waveoff";
        spec.type = "jsbsim:fa18c";
        spec.initial.latitudeDeg = startLat * kRad2Deg;
        spec.initial.longitudeDeg = startLon * kRad2Deg;
        spec.initial.altitudeMslM = startAlt;
        spec.initial.headingDeg = st0.finalApproachCourseRad() * kRad2Deg;
        spec.initial.airspeedTrueMs = 72.0;
        const auto hornet = w.createVehicle(spec);
        REQUIRE(hornet != 0);

        BehaviorCommand recCmd{};
        recCmd.id = "recovery";
        recCmd.params["carrier_mode"] = static_cast<double>(CarrierRecoveryMode::Carrier);
        recCmd.params["carrier_id"] = static_cast<double>(cvn);
        REQUIRE(w.submit(hornet, recCmd).accepted());

        // Trigger mandatory LSO Wave-Off override!
        setCarrierOverride(nullptr, hornet, CarrierOverrideKind::WaveOff);
        const double stepDt = w.dt() * w.frameSkip();
        bool sawWaveOffCall = false;
        for (unsigned step = 0; step < stepsFor(w, 10.0); ++step) {
            fleet->step(stepDt);
            w.step();
            LsoReport lso{};
            if (lastLsoReport(nullptr, hornet, lso) && lso.call == LsoCallKind::WaveOff) {
                sawWaveOffCall = true;
            }
        }
        const sim::VehicleState* vs = w.vehicleState(hornet);
        REQUIRE(vs != nullptr);
        CHECK(sawWaveOffCall);
        CHECK(vs->altitudeMslM > startAlt + 40.0); // Climbed away cleanly on Wave-Off!
        clearCarrierOverrides(nullptr);

        // Verify Case I Delta Hold, Proceed, and JoinUp commands are accepted on F/A-18C
        BehaviorCommand deltaCmd{};
        deltaCmd.id = "recovery";
        deltaCmd.params["carrier_mode"] = static_cast<double>(CarrierRecoveryMode::Delta);
        deltaCmd.params["carrier_id"] = static_cast<double>(cvn);
        deltaCmd.params["altitude_m"] = 610.0;
        CHECK(w.submit(hornet, deltaCmd).accepted());

        BehaviorCommand proceedCmd{};
        proceedCmd.id = "launch";
        proceedCmd.params["carrier_mode"] = static_cast<double>(CarrierLaunchMode::Proceed);
        proceedCmd.params["carrier_id"] = static_cast<double>(cvn);
        proceedCmd.params["case_mode"] = 1.0;
        CHECK(w.submit(hornet, proceedCmd).accepted());

        BehaviorCommand joinCmd{};
        joinCmd.id = "launch";
        joinCmd.params["carrier_mode"] = static_cast<double>(CarrierLaunchMode::JoinUp);
        joinCmd.params["carrier_id"] = static_cast<double>(cvn);
        CHECK(w.submit(hornet, joinCmd).accepted());

        // Non-carrier aircraft (F-16C, carrier = none) MUST be refused by rule R3!
        const auto viper = wing(w, "f16c", 2000.0, 150.0, 2);
        BehaviorCommand catRefuse{};
        catRefuse.id = "launch";
        catRefuse.params["carrier_mode"] = static_cast<double>(CarrierLaunchMode::Catapult);
        catRefuse.params["carrier_id"] = static_cast<double>(cvn);
        const CommandResult rLaunch = w.submit(viper, catRefuse);
        CHECK(!rLaunch.accepted());
        CHECK(rLaunch.reason == Reason::NotSupported);

        BehaviorCommand recRefuse{};
        recRefuse.id = "recovery";
        recRefuse.params["carrier_mode"] = static_cast<double>(CarrierRecoveryMode::Carrier);
        recRefuse.params["carrier_id"] = static_cast<double>(cvn);
        const CommandResult rRec = w.submit(viper, recRefuse);
        CHECK(!rRec.accepted());
        CHECK(rRec.reason == Reason::NotSupported);
    }
}

// ============================================================================
// 5. AGCAS Terrain Avoidance, Keep-In / Keep-Out Geofence & Collision Avoidance
// ============================================================================

TEST_CASE("safety_fa: real F/A-18C AGCAS terrain pull-up before CFIT, geofence turnback, and 3-D CPA collision avoidance", "[carrier_vi]") {
    // --- Part A: Real JSBSim F/A-18C diving toward ground -> AGCAS prevents CFIT ---
    {
        session::World w(modes::options("agcas-fa18c"));
        session::VehicleSpec spec{};
        spec.name = "hornet-agcas";
        spec.type = "jsbsim:fa18c";
        spec.initial.latitudeDeg = 35.0;
        spec.initial.longitudeDeg = -118.0;
        spec.initial.altitudeMslM = 550.0;
        spec.initial.headingDeg = 90.0;
        spec.initial.pitchDeg = -22.0; // Steep dive toward ground!
        spec.initial.airspeedTrueMs = 195.0;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);

        SafetySupervisor sup{};
        sup.agcas.minClearanceAglM = 60.0;
        sup.agcas.pullUpLoadFactorG = 5.5;
        sup.enableGeofence = false;
        sup.enableCollisionAvoidance = false;

        // Nominal pilot command keeps diving hard toward ground (-55 m/s)
        const VelocityCommand diveCmd{195.0, -55.0, 90.0 * kDeg2Rad, kHold, kHold, kHold};
        const TerrainElevationFn flatGround = [](double, double) { return 0.0; };

        bool agcasTriggered = false;
        double minAltM = 1e9;
        double finalVzUp = -100.0;

        for (unsigned step = 0; step < stepsFor(w, 10.5); ++step) {
            const sim::VehicleState* vs = w.vehicleState(id);
            REQUIRE(vs != nullptr);
            minAltM = std::min(minAltM, vs->altitudeMslM);
            finalVzUp = -vs->velocityNedMs[2];

            const SafetyIntervention iv = sup.filter(id, *vs, diveCmd, {}, flatGround);
            if (iv.agcasActive) agcasTriggered = true;
            REQUIRE(w.submit(id, iv.output).accepted());
            w.step();
        }

        const sim::VehicleState* endVs = w.vehicleState(id);
        REQUIRE(endVs != nullptr);
        INFO("agcasTriggered=" << agcasTriggered << ", minAlt=" << minAltM << " m, finalAlt=" << endVs->altitudeMslM
                               << " m, finalVzUp=" << finalVzUp << " m/s");
        CHECK(agcasTriggered);
        CHECK(minAltM > 25.0);      // Recovered safely BEFORE ground impact!
        CHECK(!endVs->onGround);
        CHECK(finalVzUp > 5.0);     // Climbing away safely after pull-up!
    }

    // --- Part B: Geofence Keep-In (cylinder & polygon) and Keep-Out turnback ---
    {
        const double cLat = 35.0 * kDeg2Rad;
        const double cLon = -118.0 * kDeg2Rad;

        GeofenceZone keepIn{};
        keepIn.id = 10;
        keepIn.kind = GeofenceKind::KeepIn;
        keepIn.shape = GeofenceShape::Cylinder;
        keepIn.centerLatRad = cLat;
        keepIn.centerLonRad = cLon;
        keepIn.radiusM = 5000.0;
        keepIn.minAltitudeMslM = 300.0;
        keepIn.maxAltitudeMslM = 8000.0;
        keepIn.bufferM = 200.0;

        GeofenceConfig gcfg{};
        gcfg.zones.push_back(keepIn);

        // Aircraft approaching northern edge of Keep-In cylinder flying due North
        sim::VehicleState s{};
        s.latitudeRad = cLat + 4500.0 / carrier_math::kEarthMeanR;
        s.longitudeRad = cLon;
        s.altitudeMslM = 1500.0;
        s.eulerRad[2] = 0.0; // North
        s.airspeedTrueMs = 160.0;
        s.velocityNedMs[0] = 160.0;

        const GeofenceStatus gs = evaluateGeofence(s, gcfg);
        CHECK(gs.active);
        CHECK(!gs.breached); // Triggered BEFORE crossing hard boundary!
        CHECK(gs.zoneId == 10u);
        // Escape heading should point South (~180 deg = pi rad) back toward Keep-In center
        const double errSouth = std::abs(std::atan2(std::sin(gs.escapeHeadingRad - 3.14159265358979323846),
                                                    std::cos(gs.escapeHeadingRad - 3.14159265358979323846)));
        CHECK(errSouth < 0.15);

        // Keep-Out zone ahead -> steers away radially
        GeofenceZone keepOut{};
        keepOut.id = 20;
        keepOut.kind = GeofenceKind::KeepOut;
        keepOut.shape = GeofenceShape::Cylinder;
        keepOut.centerLatRad = cLat + 1500.0 / carrier_math::kEarthMeanR;
        keepOut.centerLonRad = cLon;
        keepOut.radiusM = 1000.0;
        keepOut.bufferM = 150.0;

        GeofenceConfig koCfg{};
        koCfg.zones.push_back(keepOut);
        sim::VehicleState s2{};
        s2.latitudeRad = cLat;
        s2.longitudeRad = cLon;
        s2.altitudeMslM = 1500.0;
        s2.eulerRad[2] = 0.0;
        s2.airspeedTrueMs = 150.0;
        s2.velocityNedMs[0] = 150.0;
        const GeofenceStatus ko = evaluateGeofence(s2, koCfg);
        CHECK(ko.active);
        CHECK(ko.zoneId == 20u);
        CHECK(ko.triggeredKind == GeofenceKind::KeepOut);
    }

    // --- Part C: Air-to-Air 3-D CPA Collision Avoidance ---
    {
        sim::VehicleState a{}, b{};
        a.latitudeRad = 35.0 * kDeg2Rad;
        a.longitudeRad = -118.0 * kDeg2Rad;
        a.altitudeMslM = 3000.0;
        a.altitudeAglM = 3000.0;
        a.eulerRad[2] = 0.0; // Flying North at 180 m/s
        a.airspeedTrueMs = 180.0;
        a.velocityNedMs[0] = 180.0;

        b.latitudeRad = a.latitudeRad + 3000.0 / carrier_math::kEarthMeanR; // 3 km directly North
        b.longitudeRad = a.longitudeRad;
        b.altitudeMslM = 3000.0;
        b.altitudeAglM = 3000.0;
        b.eulerRad[2] = 3.14159265358979323846; // Head-on flying South at 180 m/s (CPA in ~8.3 s!)
        b.airspeedTrueMs = 180.0;
        b.velocityNedMs[0] = -180.0;

        CollisionAvoidanceConfig ccfg{};
        const auto caA = evaluateCollisionAvoidance(101, a, {{102, b}}, ccfg);
        const auto caB = evaluateCollisionAvoidance(102, b, {{101, a}}, ccfg);
        CHECK(caA.active);
        CHECK(caB.active);
        CHECK(caA.intruderId == 102u);
        CHECK(caA.timeToCpaS == Catch::Approx(8.333).margin(0.3));
        CHECK(caA.cpaHorizontalM < 5.0);
        // Complementary vertical separation: one climbs, the other descends!
        CHECK(caA.commandedVerticalSpeedMs * caB.commandedVerticalSpeedMs < 0.0);
        // ICAO head-on right-of-way: both turn right relative to own heading!
        CHECK(std::sin(caA.commandedHeadingRad - a.eulerRad[2]) > 0.3);
        CHECK(std::sin(caB.commandedHeadingRad - b.eulerRad[2]) > 0.3);
    }
}

// ============================================================================
// 6. Formation Templates, Keep-In Zone, Package Succession, Settings & VI Closure
// ============================================================================

TEST_CASE("vi_closure: formation templates, keep-in-zone, package succession, settings, and VI Features support", "[carrier_vi]") {
    // --- Formation Templates & Keep-In Zone & Package Lead Succession ---
    const auto f4Slot2 = resolveFormationSlot(FormationTemplate::FingerFour, 2, 200.0);
    const auto f4Slot3 = resolveFormationSlot(FormationTemplate::FingerFour, 3, 200.0);
    const auto f4Slot4 = resolveFormationSlot(FormationTemplate::FingerFour, 4, 200.0);
    CHECK(f4Slot2.aheadM == Catch::Approx(-120.0));
    CHECK(f4Slot2.rightM == Catch::Approx(+200.0));
    CHECK(f4Slot3.rightM == Catch::Approx(-200.0));
    CHECK(f4Slot4.rightM == Catch::Approx(-400.0));

    const auto spread2 = resolveFormationSlot(FormationTemplate::CombatSpread, 2, 300.0);
    CHECK(spread2.aheadM == Catch::Approx(0.0));
    CHECK(spread2.rightM == Catch::Approx(300.0));

    const auto ech3 = resolveFormationSlot(FormationTemplate::EchelonRight, 3, 150.0);
    CHECK(ech3.rightM == Catch::Approx(300.0));
    CHECK(ech3.aheadM == Catch::Approx(-210.0));

    const auto wedge3 = resolveFormationSlot(FormationTemplate::Wedge, 3, 100.0);
    CHECK(wedge3.aheadM < 0.0);
    CHECK(wedge3.rightM < 0.0);

    FormationPackage pkg{};
    pkg.tmpl = FormationTemplate::FingerFour;
    pkg.spacingM = 200.0;
    pkg.members = {10, 20, 30, 40};
    pkg.anchor.useVirtualAnchor = false;
    pkg.anchor.leaderVehicleId = 10;
    CHECK(pkg.activeLeadId() == 10u);
    CHECK(pkg.slotIndexOf(30) == 3u);

    // Lead #10 lost -> automatic succession promotes #20 to Lead (#1)!
    const bool succeeded = pkg.reconcileLiveMembers({20, 30, 40});
    CHECK(succeeded);
    CHECK(pkg.activeLeadId() == 20u);
    CHECK(pkg.slotIndexOf(20) == 1u);
    CHECK(pkg.slotIndexOf(30) == 2u);

    // Keep-In Zone: follower lagging 300 m behind slot triggers rejoin speed boost
    FormationAnchor vAnchor{};
    vAnchor.useVirtualAnchor = true;
    vAnchor.latitudeRad = 35.0 * kDeg2Rad;
    vAnchor.longitudeRad = -118.0 * kDeg2Rad;
    vAnchor.altitudeMslM = 3000.0;
    vAnchor.headingRad = 0.0;
    vAnchor.speedMs = 150.0;
    vAnchor.stepVirtual(2.0); // Advances 300 m North
    CHECK(vAnchor.latitudeRad > 35.0 * kDeg2Rad);

    sim::VehicleState lagging{};
    lagging.latitudeRad = vAnchor.latitudeRad - 500.0 / carrier_math::kEarthMeanR;
    lagging.longitudeRad = vAnchor.longitudeRad;
    lagging.altitudeMslM = 3000.0;
    lagging.airspeedTrueMs = 150.0;
    const auto zst = evaluateFormationKeepInZone(lagging, vAnchor, f4Slot2, pkg.keepInZone);
    CHECK(!zst.inside);
    CHECK(zst.rejoinSpeedBiasMs > 0.0); // Speed up to rejoin!

    // --- Vehicle Settings (lights, transponder, rf_transmit, iff, lost_comm) ---
    VehicleSettings vs{};
    std::string err;
    CHECK(validateVehicleSettings(vs, &err));
    vs.transponder.squawkOctal = 7700;
    CHECK(validateVehicleSettings(vs, &err));
    vs.transponder.squawkOctal = 7890; // Non-octal digits!
    CHECK(!validateVehicleSettings(vs, &err));
    vs.transponder.squawkOctal = 2000;

    vs.rfTransmit.emcon = EmconLevel::Silent;
    CHECK(!vs.rfTransmit.radarAllowed());
    CHECK(!vs.rfTransmit.datalinkAllowed());
    CHECK(!vs.iff.effectiveReply(vs.rfTransmit)); // EMCON inhibits IFF reply
    vs.rfTransmit.emcon = EmconLevel::Unrestricted;
    CHECK(vs.rfTransmit.radarAllowed());
    CHECK(vs.iff.effectiveReply(vs.rfTransmit));

    vs.lostComm.timeoutS = 45.0;
    CHECK(!vs.lostComm.isTriggered(100.0, 130.0));
    CHECK(vs.lostComm.isTriggered(100.0, 146.0));

    // --- A-GRA VI Features Support Table Closure ---
    session::World w(modes::options("vi-features-closure"));
    const auto hornet = wing(w, "fa18c", 2000.0, 150.0, 0);
    const auto viper = wing(w, "f16c", 2000.0, 150.0, 1);

    // All 9 carrier VI features Supported on F/A-18C!
    const char* carrierFeatures[] = {
        "fsim.ship",
        "fsim.guidance.launch/carrier_catapult",
        "fsim.guidance.launch/carrier_proceed",
        "fsim.guidance.launch/carrier_join_up",
        "fsim.guidance.recovery/carrier",
        "fsim.guidance.recovery/carrier_delta",
        "fsim.guidance.recovery/carrier_calls",
        "fsim.guidance.recovery/arrester_hook",
        "fsim.guidance.recovery/carrier_overrides",
    };
    for (const char* feat : carrierFeatures) {
        INFO("F/A-18C carrier feature: " << feat);
        CHECK(requireSupport(w, hornet, feat).support == Support::Supported);
    }

    // On F-16C (carrier = none), fsim.ship is Supported while aircraft-specific carrier features stay NotSupported (R3/R5)!
    CHECK(requireSupport(w, viper, "fsim.ship").support == Support::Supported);
    CHECK(requireSupport(w, viper, "fsim.guidance.launch/carrier_catapult").support == Support::NotSupported);
    CHECK(requireSupport(w, viper, "fsim.guidance.recovery/carrier").support == Support::NotSupported);
    CHECK(requireSupport(w, viper, "fsim.guidance.recovery/arrester_hook").support == Support::NotSupported);

    // Flight-Safety, Formation, and Settings VI features Supported on BOTH aircraft!
    const char* commonClosedFeatures[] = {
        "fsim.fa/geofence",
        "fsim.fa/terrain_avoidance",
        "fsim.fa/collision_avoidance",
        "fsim.guidance.formation/anchor",
        "fsim.guidance.formation/templates",
        "fsim.guidance.formation/keep_in_zone",
        "fsim.guidance.formation/package",
        "fsim.setting/lights",
        "fsim.setting/transponder",
        "fsim.setting/rf_transmit",
        "fsim.setting/iff",
        "fsim.setting/lost_comm",
    };
    for (const char* feat : commonClosedFeatures) {
        INFO("Closed VI feature: " << feat);
        CHECK(requireSupport(w, hornet, feat).support == Support::Supported);
        CHECK(requireSupport(w, viper, feat).support == Support::Supported);
    }
}

// ============================================================================
// 7. All Operational USN & PLAN Carrier Class Presets, Planforms & Ski-Jump
// ============================================================================

TEST_CASE("carrier: USN and PLAN fleet presets, exact wire/catapult/elevator counts, and 3-D curved ski-jump ramp", "[carrier_vi]") {
    // USN Nimitz early/mid (CVN-68..CVN-75): 4 C-13 steam cats, 4 Mk 7 Mod 3 wires, 4 elevators
    const auto nimitz = makeCarrierPreset("CVN-68");
    CHECK(nimitz.name == "CVN-68");
    CHECK(nimitz.geometry.carrierClass == CarrierClass::NimitzCvn68);
    CHECK(nimitz.geometry.launchSystem == LaunchSystemKind::SteamCatapult);
    CHECK(nimitz.geometry.lengthM == Catch::Approx(332.8));
    CHECK(nimitz.geometry.flightDeckWidthM == Catch::Approx(76.8));
    CHECK(nimitz.geometry.catapultCount == 4u);
    CHECK(nimitz.geometry.wireCount == 4u);
    CHECK(nimitz.geometry.elevatorCount == 4u);
    CHECK(nimitz.geometry.jbdCount == 4u);
    CHECK(!nimitz.geometry.hasSkiJump());
    CHECK(makeCarrierPreset("CVN-75").geometry.carrierClass == CarrierClass::NimitzCvn68);

    // USN Nimitz modernized (CVN-76 Ronald Reagan / CVN-77 George H.W. Bush): 4 steam cats, 3 wires, 4 elevators
    const auto reagan = makeCarrierPreset("CVN-76");
    CHECK(reagan.name == "CVN-76");
    CHECK(reagan.geometry.carrierClass == CarrierClass::NimitzReaganCvn76);
    CHECK(reagan.geometry.launchSystem == LaunchSystemKind::SteamCatapult);
    CHECK(reagan.geometry.catapultCount == 4u);
    CHECK(reagan.geometry.wireCount == 3u);
    CHECK(reagan.geometry.targetWireIdx() == 1u);
    CHECK(reagan.geometry.elevatorCount == 4u);
    CHECK(makeCarrierPreset("CVN-77").geometry.carrierClass == CarrierClass::NimitzReaganCvn76);

    // USN Gerald R. Ford-class (CVN-78 / CVN-79): 337 m x 78 m, 4 EMALS, 3 AAG wires, 3 elevators (0 stbd aft)
    const auto ford = makeCarrierPreset("CVN-78");
    CHECK(ford.name == "CVN-78");
    CHECK(ford.geometry.carrierClass == CarrierClass::FordCvn78);
    CHECK(ford.geometry.launchSystem == LaunchSystemKind::EmalsCatapult);
    CHECK(ford.geometry.lengthM == Catch::Approx(337.0));
    CHECK(ford.geometry.flightDeckWidthM == Catch::Approx(78.0));
    CHECK(ford.geometry.catapultCount == 4u);
    CHECK(ford.geometry.wireCount == 3u);
    CHECK(ford.geometry.elevatorCount == 3u);
    CHECK(ford.geometry.maxLaunchEnergyJ == Catch::Approx(122.0e6));
    CHECK(makeCarrierPreset("CVN-79").geometry.carrierClass == CarrierClass::FordCvn78);
    CHECK(makeCarrierPreset("ford").geometry.carrierClass == CarrierClass::FordCvn78);

    // PLAN Type 001 Liaoning (CV-16): 304.5 m x 75.0 m, 14.0 deg STOBAR ski-jump, 3 spots (105/105/195 m), 4 wires, 2 elevators
    const auto liaoning = makeCarrierPreset("CV-16");
    CHECK(liaoning.name == "CV-16");
    CHECK(liaoning.geometry.carrierClass == CarrierClass::Type001LiaoningCv16);
    CHECK(liaoning.geometry.launchSystem == LaunchSystemKind::StobarSkiJump);
    CHECK(liaoning.geometry.lengthM == Catch::Approx(304.5));
    CHECK(liaoning.geometry.flightDeckWidthM == Catch::Approx(75.0));
    CHECK(liaoning.geometry.catapultCount == 0u);
    CHECK(liaoning.geometry.stobarSpotCount == 3u);
    CHECK(liaoning.geometry.wireCount == 4u);
    CHECK(liaoning.geometry.wireSpacingM == Catch::Approx(12.0));
    CHECK(liaoning.geometry.elevatorCount == 2u);
    CHECK(liaoning.geometry.hasSkiJump());
    CHECK(liaoning.geometry.skiJumpExitAngleDeg == Catch::Approx(14.0));
    CHECK(liaoning.geometry.stobarSpot(0).runLengthM == Catch::Approx(105.0));
    CHECK(liaoning.geometry.stobarSpot(1).runLengthM == Catch::Approx(105.0));
    CHECK(liaoning.geometry.stobarSpot(2).runLengthM == Catch::Approx(195.0));
    CHECK(makeCarrierPreset("001").geometry.carrierClass == CarrierClass::Type001LiaoningCv16);
    CHECK(makeCarrierPreset("liaoning").geometry.carrierClass == CarrierClass::Type001LiaoningCv16);

    // Smooth curved 14.0 deg ski-jump profile: flat aft of ramp start, smooth monotonic rise to 14.0 deg at bow lip
    const double bowX16 = 0.5 * liaoning.geometry.lengthM;
    CHECK(liaoning.geometry.deckSurfaceHeightLocalM(0.0, 0.0) == Catch::Approx(17.5));
    CHECK(liaoning.geometry.deckSurfaceSlopePitchRad(0.0, 0.0) == Catch::Approx(0.0));
    CHECK(liaoning.geometry.deckSurfaceSlopePitchRad(liaoning.geometry.skiJumpStartXM, 0.0) == Catch::Approx(0.0));
    CHECK(liaoning.geometry.deckSurfaceHeightLocalM(bowX16, 0.0) > 22.5);
    CHECK(liaoning.geometry.deckSurfaceSlopePitchRad(bowX16, 0.0) * kRad2Deg == Catch::Approx(14.0).margin(1e-6));
    // All 3 STOBAR launch spots stay 100% inside the flight-deck planform
    for (std::size_t sp = 0; sp < 3; ++sp) {
        const auto s = liaoning.geometry.stobarSpot(sp);
        CHECK(liaoning.geometry.isPointOnDeck(s.startX, s.startY));
        CHECK(liaoning.geometry.isPointOnDeck(0.5 * (s.startX + s.endX), 0.5 * (s.startY + s.endY)));
        CHECK(liaoning.geometry.isPointOnDeck(s.endX - 0.5, s.endY));
    }

    // Verify 3-D tilted ski-jump normal in sampleDeckContactGeodetic
    CarrierFleet fleet16;
    CarrierSpec spec16 = liaoning;
    spec16.latitudeRad = 22.0 * kDeg2Rad;
    spec16.longitudeRad = 115.0 * kDeg2Rad;
    spec16.seaState = 0;
    const auto id16 = fleet16.addCarrier(spec16);
    CarrierState st16{};
    REQUIRE(fleet16.carrierState(id16, st16));
    const double lipLocal[3] = {bowX16 - 0.1, 0.0, -st16.geometry.deckSurfaceHeightLocalM(bowX16 - 0.1, 0.0)};
    double lipLat = 0, lipLon = 0, lipAlt = 0;
    carrier_math::shipLocalToGeodetic(st16, lipLocal, lipLat, lipLon, lipAlt);
    DeckContactSample lipSample{};
    REQUIRE(fleet16.sampleDeckContact(lipLat, lipLon, lipAlt + 1.0, lipSample));
    CHECK(lipSample.isCarrierDeck);
    CHECK(lipSample.deckHeightMslM == Catch::Approx(lipAlt).margin(0.05));
    CHECK(lipSample.deckSlopePitchRad * kRad2Deg == Catch::Approx(14.0).margin(0.2));
    // Upward normal on North-heading 14 deg ski-jump tilts aft (-North) by sin(14 deg)
    CHECK(lipSample.deckNormalNed[0] == Catch::Approx(-std::sin(14.0 * kDeg2Rad)).margin(0.01));
    CHECK(lipSample.deckNormalNed[2] == Catch::Approx(-std::cos(14.0 * kDeg2Rad)).margin(0.01));

    // PLAN Type 002 Shandong (CV-17): 12.0 deg optimized curved ski-jump ramp
    const auto shandong = makeCarrierPreset("CV-17");
    CHECK(shandong.name == "CV-17");
    CHECK(shandong.geometry.carrierClass == CarrierClass::Type002ShandongCv17);
    CHECK(shandong.geometry.launchSystem == LaunchSystemKind::StobarSkiJump);
    CHECK(shandong.geometry.catapultCount == 0u);
    CHECK(shandong.geometry.stobarSpotCount == 3u);
    CHECK(shandong.geometry.skiJumpExitAngleDeg == Catch::Approx(12.0));
    CHECK(shandong.geometry.deckSurfaceSlopePitchRad(0.5 * shandong.geometry.lengthM, 0.0) * kRad2Deg ==
          Catch::Approx(12.0).margin(1e-6));
    CHECK(makeCarrierPreset("002").geometry.carrierClass == CarrierClass::Type002ShandongCv17);
    CHECK(makeCarrierPreset("shandong").geometry.carrierClass == CarrierClass::Type002ShandongCv17);

    // PLAN Type 003 Fujian (CV-18): 316 m x 76.5 m flat CATOBAR, EXACTLY 3 EMALS (never 4!), 4 EM wires, 2 elevators
    const auto fujian = makeCarrierPreset("CV-18");
    CHECK(fujian.name == "CV-18");
    CHECK(fujian.geometry.carrierClass == CarrierClass::Type003FujianCv18);
    CHECK(fujian.geometry.launchSystem == LaunchSystemKind::EmalsCatapult);
    CHECK(fujian.geometry.lengthM == Catch::Approx(316.0));
    CHECK(fujian.geometry.catapultCount == 3u);
    CHECK(fujian.geometry.activeCatapultCount() == 3u);
    CHECK(fujian.geometry.wireCount == 4u);
    CHECK(fujian.geometry.elevatorCount == 2u);
    CHECK(fujian.geometry.jbdCount == 3u);
    CHECK(!fujian.geometry.hasSkiJump());
    CHECK(makeCarrierPreset("003").geometry.carrierClass == CarrierClass::Type003FujianCv18);
    CHECK(makeCarrierPreset("fujian").geometry.carrierClass == CarrierClass::Type003FujianCv18);
    for (std::size_t c = 0; c < 3; ++c) {
        const auto tr = fujian.geometry.catapultTrack(c);
        CHECK(fujian.geometry.isPointOnDeck(tr.startX, tr.startY));
    }

    // CarrierFleet::addCarrier auto-resolves class geometry from default CarrierSpec + hull name
    CarrierFleet autoFleet;
    CarrierSpec rawFujian{};
    rawFujian.name = "CV-18";
    const auto autoId = autoFleet.addCarrier(rawFujian);
    CarrierState autoSt{};
    REQUIRE(autoFleet.carrierState(autoId, autoSt));
    CHECK(autoSt.geometry.carrierClass == CarrierClass::Type003FujianCv18);
    CHECK(autoSt.geometry.catapultCount == 3u);
}

// ============================================================================
// 8. Native Moving-Deck Brake Hold, Steam vs. EMALS Launch, & 3-Wire AAG Trap
// ============================================================================

TEST_CASE("carrier: native FGLGear 30-kt moving-deck brake hold, Steam vs EMALS holdback/profiles, Fujian 3-EMALS, and Ford 3-wire AAG trap", "[carrier_vi]") {
    // --- Part A: Stationary aircraft held on 30-kt (15.4 m/s) Sea-State 4 pitching carrier
    //     strictly via MovingGroundProviderV1 + JSBSim FGLGear brakes (ZERO CarrierDeckEffect!) ---
    {
        auto fleet = std::make_shared<CarrierFleet>();
        CarrierSpec spec = makeCarrierPreset("CVN-78");
        spec.latitudeRad = 32.5 * kDeg2Rad;
        spec.longitudeRad = -117.5 * kDeg2Rad;
        spec.speedMs = 15.4; // ~30 knots!
        spec.seaState = 4;
        const auto cvn = fleet->addCarrier(spec);

        CarrierState st0{};
        REQUIRE(fleet->carrierState(cvn, st0));
        const double parkLocal[3] = {15.0, -5.0, -st0.geometry.deckHeightMslM};
        double lat0 = 0, lon0 = 0, alt0 = 0;
        carrier_math::shipLocalToGeodetic(st0, parkLocal, lat0, lon0, alt0);

        session::WorldOptions opts = modes::options("carrier-native-brake-hold");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);

        session::VehicleSpec vspec{};
        vspec.name = "hornet-parked";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = lat0 * kRad2Deg;
        vspec.initial.longitudeDeg = lon0 * kRad2Deg;
        vspec.initial.altitudeMslM = alt0 + 2.1;
        vspec.initial.headingDeg = 0.0;
        vspec.initial.airspeedTrueMs = 0.0;
        vspec.initial.onGround = true;
        vspec.initial.fuelFraction = 0.5;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);
        // NOTE: Intentionally NO CarrierDeckEffect added! Pure MovingGroundProviderV1 + FGLGear!

        ActuatorCommand parkCmd{};
        parkCmd.throttle = 0.0;
        parkCmd.gearDown = 1.0;
        parkCmd.brakeLeft = 1.0;
        parkCmd.brakeRight = 1.0;
        REQUIRE(w.submit(id, parkCmd).accepted());

        const double stepDt = w.dt() * w.frameSkip();
        double maxSurfDeflRad = 0.0;
        double maxParkedWheelSpd = 0.0;
        for (unsigned step = 0; step < stepsFor(w, 5.0); ++step) {
            fleet->step(stepDt);
            w.step();
            if (step >= stepsFor(w, 1.0)) {
                const sim::VehicleState* cur = w.vehicleState(id);
                REQUIRE(cur != nullptr);
                maxSurfDeflRad = std::max(maxSurfDeflRad, std::abs(cur->aileronRad));
                maxSurfDeflRad = std::max(maxSurfDeflRad, std::abs(cur->elevatorRad));
                maxSurfDeflRad = std::max(maxSurfDeflRad, std::abs(cur->rudderRad));
                maxSurfDeflRad = std::max(maxSurfDeflRad, std::abs(cur->leadingEdgeFlapRad));
                for (int k = 0; k < cur->wheelCount; ++k) {
                    maxParkedWheelSpd = std::max(maxParkedWheelSpd, std::abs(cur->wheelSpeedMs[k]));
                }
            }
        }

        const sim::VehicleState* vs = w.vehicleState(id);
        REQUIRE(vs != nullptr);
        CarrierState stEnd{};
        REQUIRE(fleet->carrierState(cvn, stEnd));
        double endLocal[3] = {0, 0, 0};
        carrier_math::geodeticToShipLocal(stEnd, vs->latitudeRad, vs->longitudeRad, vs->altitudeMslM, endLocal);
        const double driftM = std::hypot(endLocal[0] - parkLocal[0], endLocal[1] - parkLocal[1]);
        const double relSpd = std::hypot(vs->velocityNedMs[0] - stEnd.velocityNedMs[0],
                                         vs->velocityNedMs[1] - stEnd.velocityNedMs[1]);
        INFO("30-kt Sea-State 4 native brake hold: shipTraveled~77m, deckDrift=" << driftM
             << " m, relSpd=" << relSpd << " m/s, maxSurfDeflRad=" << maxSurfDeflRad
             << ", maxParkedWheelSpd=" << maxParkedWheelSpd);
        CHECK(vs->onGround);
        CHECK(!vs->crashed);
        CHECK(driftM < 2.0);
        CHECK(relSpd < 0.8);
        CHECK(maxSurfDeflRad < 0.02);
        CHECK(maxParkedWheelSpd < 0.5);
    }

    // --- Part B: Open-loop physical Steam C-13 (CVN-68) vs EMALS (CVN-78) vs Fujian 3-EMALS Waist (CV-18) ---
    auto runCatapultShot = [&](std::string_view hull, int catIdx, double& outPeakG,
                               double& outHoldbackN, double& outEndAirspeedMs, double& outFinalAltM) {
        auto fleet = std::make_shared<CarrierFleet>();
        CarrierSpec spec = makeCarrierPreset(hull);
        spec.latitudeRad = 30.0 * kDeg2Rad;
        spec.longitudeRad = 125.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 12.0;
        spec.seaState = 3;
        const auto cid = fleet->addCarrier(spec);
        ScopedCarrierBinding bind(fleet.get());

        CarrierState st0{};
        REQUIRE(fleet->carrierState(cid, st0));
        const auto cat = st0.geometry.catapultTrack(static_cast<std::size_t>(catIdx));
        double sLat = 0, sLon = 0, sAlt = 0;
        const double catStart[3] = {cat.startX, cat.startY, -st0.geometry.deckHeightMslM};
        carrier_math::shipLocalToGeodetic(st0, catStart, sLat, sLon, sAlt);

        const std::string wname = std::string("cat-") + std::string(hull);
        session::WorldOptions opts = modes::options(wname.c_str());
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.windSpeedMs = 5.0;
        env.windDirectionDeg = 0.0;
        w.setEnvironment(env);

        session::VehicleSpec vspec{};
        vspec.name = "hornet-shot";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = sLat * kRad2Deg;
        vspec.initial.longitudeDeg = sLon * kRad2Deg;
        vspec.initial.altitudeMslM = sAlt + 2.1;
        vspec.initial.headingDeg = (st0.steadyHeadingRad + cat.headingOffsetRad) * kRad2Deg;
        vspec.initial.airspeedTrueMs = 0.0;
        vspec.initial.onGround = true;
        vspec.initial.fuelFraction = 0.65;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        CarrierDeckEffectConfig dcfg{};
        dcfg.carrierId = cid;
        dcfg.targetCatapultEndAirspeedMs = 76.0;
        auto fxPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
        CarrierDeckEffect* fx = fxPtr.get();
        REQUIRE(w.addEffect(id, std::move(fxPtr)));
        fx->armCatapult(catIdx, 76.0);

        BehaviorCommand cmd{};
        cmd.id = "launch";
        cmd.params["carrier_mode"] = static_cast<double>(CarrierLaunchMode::Catapult);
        cmd.params["carrier_id"] = static_cast<double>(cid);
        cmd.params["catapult"] = static_cast<double>(catIdx);
        cmd.params["complete_agl_m"] = 120.0;
        REQUIRE(w.submit(id, cmd).accepted());

        const double stepDt = w.dt() * w.frameSkip();
        outPeakG = 0.0;
        outHoldbackN = 0.0;
        outEndAirspeedMs = 0.0;
        bool fired = false;
        bool released = false;
        for (unsigned step = 0; step < stepsFor(w, 12.0); ++step) {
            if (!fired && step * stepDt >= 0.6) {
                fx->fireCatapult();
                fired = true;
            }
            fleet->step(stepDt);
            w.step();
            const CarrierDeckTelemetry tel = fx->telemetry();
            outHoldbackN = std::max(outHoldbackN, tel.holdbackTensionN);
            outPeakG = std::max(outPeakG, tel.catapultPeakG);
            if (tel.catapultPhase == CatapultPhase::Released && !released) {
                released = true;
                outEndAirspeedMs = tel.catapultEndAirspeedMs;
            }
        }
        const sim::VehicleState* vs = w.vehicleState(id);
        REQUIRE(vs != nullptr);
        outFinalAltM = vs->altitudeMslM;
        CHECK(released);
        CHECK(!vs->onGround);
        CHECK(!vs->crashed);
    };

    double steamPeakG = 0, steamHbN = 0, steamEndTas = 0, steamAlt = 0;
    double fordPeakG = 0, fordHbN = 0, fordEndTas = 0, fordAlt = 0;
    double fujianPeakG = 0, fujianHbN = 0, fujianEndTas = 0, fujianAlt = 0;
    runCatapultShot("CVN-68", 0, steamPeakG, steamHbN, steamEndTas, steamAlt);
    runCatapultShot("CVN-78", 0, fordPeakG, fordHbN, fordEndTas, fordAlt);
    runCatapultShot("CV-18", 2, fujianPeakG, fujianHbN, fujianEndTas, fujianAlt); // Fujian Cat #3 angled waist!

    INFO("Steam CVN-68: peakG=" << steamPeakG << " hbN=" << steamHbN << " tas=" << steamEndTas << " alt=" << steamAlt);
    INFO("EMALS CVN-78: peakG=" << fordPeakG << " hbN=" << fordHbN << " tas=" << fordEndTas << " alt=" << fordAlt);
    INFO("EMALS CV-18 Cat3: peakG=" << fujianPeakG << " hbN=" << fujianHbN << " tas=" << fujianEndTas << " alt=" << fujianAlt);

    CHECK(steamHbN > 120000.0);
    CHECK(fordHbN > 120000.0);
    CHECK(fujianHbN > 120000.0);
    // Real adiabatic steam C-13 peak exceeds flat-plateau EMALS peak for identical aircraft!
    CHECK(steamPeakG > fordPeakG);
    CHECK(steamEndTas >= 68.0);
    CHECK(fordEndTas >= 68.0);
    CHECK(fujianEndTas >= 68.0);
    CHECK(steamAlt >= 80.0);
    CHECK(fordAlt >= 80.0);
    CHECK(fujianAlt >= 80.0);

    // --- Part C: 3-Wire AAG Arrested Trap on Gerald R. Ford (CVN-78) ---
    {
        auto fleet = std::make_shared<CarrierFleet>();
        CarrierSpec spec = makeCarrierPreset("CVN-78");
        spec.latitudeRad = 32.5 * kDeg2Rad;
        spec.longitudeRad = -117.5 * kDeg2Rad;
        spec.speedMs = 12.0;
        spec.seaState = 3;
        const auto cvn = fleet->addCarrier(spec);
        ScopedCarrierBinding bind(fleet.get());

        CarrierState st0{};
        REQUIRE(fleet->carrierState(cvn, st0));
        REQUIRE(st0.geometry.activeWireCount() == 3u);
        const double aimAlong = st0.geometry.wireStationAlongM(st0.geometry.targetWireIdx()); // Wire #2 (55.0 m)
        const double rangeAftM = 1350.0;
        double sx = 0, sy = 0;
        st0.geometry.angledToShipXY(aimAlong - rangeAftM, 0.0, sx, sy);
        const double startH = 2.65 + rangeAftM * std::tan(3.5 * kDeg2Rad);
        const double startLocal[3] = {sx, sy, -(st0.geometry.deckHeightMslM + startH)};
        double sLat = 0, sLon = 0, sAlt = 0;
        carrier_math::shipLocalToGeodetic(st0, startLocal, sLat, sLon, sAlt);

        session::WorldOptions opts = modes::options("ford-3wire-aag-trap");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.windSpeedMs = 5.0;
        env.windDirectionDeg = 0.0;
        w.setEnvironment(env);

        const double finalCourse = st0.finalApproachCourseRad();
        const double initTas = 69.0;
        const double uN = std::cos(finalCourse), uE = std::sin(finalCourse);
        const double shipMinusWindN = st0.velocityNedMs[0] - (-5.0);
        const double shipMinusWindE = st0.velocityNedMs[1];
        const double relMag = initTas - (shipMinusWindN * uN + shipMinusWindE * uE);
        const double initHdgDeg = std::atan2(shipMinusWindE + relMag * uE, shipMinusWindN + relMag * uN) * kRad2Deg;

        session::VehicleSpec vspec{};
        vspec.name = "hornet-ford-trap";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = sLat * kRad2Deg;
        vspec.initial.longitudeDeg = sLon * kRad2Deg;
        vspec.initial.altitudeMslM = sAlt;
        vspec.initial.headingDeg = initHdgDeg;
        vspec.initial.airspeedTrueMs = initTas;
        vspec.initial.fuelFraction = 0.35;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        CarrierDeckEffectConfig dcfg{};
        dcfg.carrierId = cvn;
        auto fxPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
        CarrierDeckEffect* fx = fxPtr.get();
        fx->setHookCommand(true, true);
        REQUIRE(w.addEffect(id, std::move(fxPtr)));

        BehaviorCommand recCmd{};
        recCmd.id = "recovery";
        recCmd.params["carrier_mode"] = static_cast<double>(CarrierRecoveryMode::Carrier);
        recCmd.params["carrier_id"] = static_cast<double>(cvn);
        recCmd.params["hook_down"] = 1.0;
        recCmd.params["approach_speed_ms"] = 69.0;
        REQUIRE(w.submit(id, recCmd).accepted());

        const double stepDt = w.dt() * w.frameSkip();
        int wireCaught = 0;
        for (unsigned step = 0; step < stepsFor(w, 34.0); ++step) {
            fleet->step(stepDt);
            w.step();
            const CarrierDeckTelemetry tel = fx->telemetry();
            if (tel.wireCaught >= 1) wireCaught = tel.wireCaught;
            if (tel.arrestPhase == ArrestPhase::Arrested && tel.relativeDeckSpeedMs < 1.0) break;
        }
        const CarrierDeckTelemetry tel = fx->telemetry();
        INFO("Ford 3-wire AAG: wireCaught=#" << wireCaught << ", relSpd=" << tel.relativeDeckSpeedMs);
        CHECK(wireCaught >= 1);
        CHECK(wireCaught <= 3); // Ford has ONLY 3 AAG wires!
        CHECK(tel.arrestPhase == ArrestPhase::Arrested);
        CHECK(tel.relativeDeckSpeedMs < 1.5);
    }
}

// ============================================================================
// 9. Real JSBSim STOBAR Ski-Jump Launches on Liaoning (14 deg) & Shandong (12 deg)
// ============================================================================

TEST_CASE("carrier: STOBAR hydraulic wheel-chock holdbacks and 3-D curved ski-jump launches on Liaoning (CV-16) and Shandong (CV-17)", "[carrier_vi]") {
    // --- Part A: Navalized Flanker (su27s) on Type 001 Liaoning (CV-16, 14.0 deg ramp, Spot C1 105 m) ---
    {
        auto fleet = std::make_shared<CarrierFleet>();
        CarrierSpec spec = makeCarrierPreset("CV-16");
        spec.latitudeRad = 22.0 * kDeg2Rad;
        spec.longitudeRad = 115.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 13.0; // ~25 kt into wind
        spec.seaState = 3;
        const auto cv16 = fleet->addCarrier(spec);
        ScopedCarrierBinding bind(fleet.get());

        CarrierState st0{};
        REQUIRE(fleet->carrierState(cv16, st0));
        const auto spotC1 = st0.geometry.stobarSpot(0); // Spot C1: 105 m short bow run
        double sLat = 0, sLon = 0, sAlt = 0;
        const double spotLocal[3] = {spotC1.startX, spotC1.startY, -st0.geometry.deckSurfaceHeightLocalM(spotC1.startX, spotC1.startY)};
        carrier_math::shipLocalToGeodetic(st0, spotLocal, sLat, sLon, sAlt);

        session::WorldOptions opts = modes::options("stobar-cv16-su27s");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.windSpeedMs = 6.0;
        env.windDirectionDeg = 0.0;
        w.setEnvironment(env); // 19 m/s (~37 kt) WOD

        session::VehicleSpec vspec{};
        vspec.name = "flanker-c1";
        vspec.type = "jsbsim:su27s";
        vspec.initial.latitudeDeg = sLat * kRad2Deg;
        vspec.initial.longitudeDeg = sLon * kRad2Deg;
        vspec.initial.altitudeMslM = sAlt + 2.2;
        vspec.initial.headingDeg = (st0.steadyHeadingRad + spotC1.headingOffsetRad) * kRad2Deg;
        vspec.initial.airspeedTrueMs = 0.0;
        vspec.initial.onGround = true;
        vspec.initial.fuelFraction = 0.35; // Typical C1 short-spot air-superiority fuel load (~20 t)
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        CarrierDeckEffectConfig dcfg{};
        dcfg.carrierId = cv16;
        dcfg.referenceMassKg = 20000.0;
        auto fxPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
        CarrierDeckEffect* fx = fxPtr.get();
        REQUIRE(w.addEffect(id, std::move(fxPtr)));
        fx->armStobarSpot(0); // Hydraulic wheel-chock holdbacks engaged on Spot C1

        // Drive CarrierCatapultBehavior (auto-detects STOBAR ski-jump mode!) for navalized Flanker
        CarrierCatapultBehavior stobarCtrl{};
        BehaviorCommand bcmd{};
        bcmd.id = "carrier_catapult";
        bcmd.params["carrier_id"] = static_cast<double>(cv16);
        bcmd.params["stobar_spot"] = 0.0;
        bcmd.params["complete_agl_m"] = 140.0;
        bool started = false;

        const double stepDt = w.dt() * w.frameSkip();
        bool sawChocksEngaged = false;
        bool chocksDropped = false;
        bool released = false;
        double maxCatForceN = 0.0;
        double maxHoldbackN = 0.0;
        double maxRampPitchDeg = 0.0;
        double liftoffVzUp = 0.0;
        double minAltAfterLip = 1e9;
        double endAirspeedMs = 0.0;

        for (unsigned step = 0; step < stepsFor(w, 16.0); ++step) {
            const double t = step * stepDt;
            const sim::VehicleState* vs = w.vehicleState(id);
            REQUIRE(vs != nullptr);
            ControlContext cctx{id, *vs, *vs, stepDt, nullptr, nullptr};
            if (!started) {
                stobarCtrl.start(cctx, bcmd);
                CHECK(stobarCtrl.isStobar());
                started = true;
            }
            const Command outCmd = stobarCtrl.update(cctx, Command{});
            REQUIRE(w.submit(id, outCmd).accepted());

            if (!chocksDropped && t >= 1.2) {
                fx->releaseWheelChocks();
                chocksDropped = true;
            }
            fleet->step(stepDt);
            w.step();

            vs = w.vehicleState(id);
            REQUIRE(vs != nullptr);
            const CarrierDeckTelemetry tel = fx->telemetry();
            if (tel.wheelChocksEngaged) sawChocksEngaged = true;
            maxHoldbackN = std::max(maxHoldbackN, tel.holdbackTensionN);
            maxCatForceN = std::max(maxCatForceN, std::abs(tel.catapultForceN));

            if (vs->onGround && tel.catapultPhase == CatapultPhase::Stroke) {
                maxRampPitchDeg = std::max(maxRampPitchDeg, vs->eulerRad[1] * kRad2Deg);
            }
            if (tel.catapultPhase == CatapultPhase::Released) {
                if (!released) {
                    released = true;
                    endAirspeedMs = tel.catapultEndAirspeedMs;
                    liftoffVzUp = -vs->velocityNedMs[2];
                }
                minAltAfterLip = std::min(minAltAfterLip, vs->altitudeMslM);
            }
        }

        const sim::VehicleState* finalVs = w.vehicleState(id);
        REQUIRE(finalVs != nullptr);
        INFO("Liaoning CV-16 su27s Spot C1 (105 m, 14 deg): maxCatForce=" << maxCatForceN
             << " N, maxHoldback=" << maxHoldbackN << " N, maxRampPitch=" << maxRampPitchDeg
             << " deg, endTas=" << endAirspeedMs << " m/s, liftoffVz=" << liftoffVzUp
             << " m/s, minAltAfterLip=" << minAltAfterLip << " m, finalAlt=" << finalVs->altitudeMslM << " m");

        CHECK(sawChocksEngaged);
        CHECK(maxHoldbackN > 50000.0);       // Wheel chocks genuinely held twin AL-31F AB thrust!
        CHECK(maxCatForceN == Catch::Approx(0.0)); // ZERO fake catapult force on STOBAR carrier!
        CHECK(released);
        CHECK(maxRampPitchDeg >= 8.0);       // Native JSBSim FGLGear compressed & pitched naturally up 14 deg ramp!
        CHECK(liftoffVzUp > 2.5);            // Real upward velocity vector launched off curved ski-jump!
        CHECK(minAltAfterLip >= 18.0);       // Cleared bow without dipping toward sea!
        CHECK(!finalVs->onGround);
        CHECK(!finalVs->crashed);
        CHECK(finalVs->altitudeMslM >= 100.0);
    }

    // --- Part B: F/A-18C on Type 002 Shandong (CV-17, 12.0 deg ramp, Spot C3 195 m heavy waist run) via World::submit ---
    {
        auto fleet = std::make_shared<CarrierFleet>();
        CarrierSpec spec = makeCarrierPreset("CV-17");
        spec.latitudeRad = 22.0 * kDeg2Rad;
        spec.longitudeRad = 115.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 13.0;
        spec.seaState = 3;
        const auto cv17 = fleet->addCarrier(spec);
        ScopedCarrierBinding bind(fleet.get());

        CarrierState st0{};
        REQUIRE(fleet->carrierState(cv17, st0));
        const auto spotC3 = st0.geometry.stobarSpot(2); // Spot C3: 195 m long heavy waist run
        double sLat = 0, sLon = 0, sAlt = 0;
        const double spotLocal[3] = {spotC3.startX, spotC3.startY, -st0.geometry.deckSurfaceHeightLocalM(spotC3.startX, spotC3.startY)};
        carrier_math::shipLocalToGeodetic(st0, spotLocal, sLat, sLon, sAlt);

        session::WorldOptions opts = modes::options("stobar-cv17-fa18c");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.windSpeedMs = 6.0;
        env.windDirectionDeg = 0.0;
        w.setEnvironment(env);

        session::VehicleSpec vspec{};
        vspec.name = "hornet-c3";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = sLat * kRad2Deg;
        vspec.initial.longitudeDeg = sLon * kRad2Deg;
        vspec.initial.altitudeMslM = sAlt + 2.1;
        vspec.initial.headingDeg = (st0.steadyHeadingRad + spotC3.headingOffsetRad) * kRad2Deg;
        vspec.initial.airspeedTrueMs = 0.0;
        vspec.initial.onGround = true;
        vspec.initial.fuelFraction = 0.65;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        CarrierDeckEffectConfig dcfg{};
        dcfg.carrierId = cv17;
        auto fxPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
        CarrierDeckEffect* fx = fxPtr.get();
        REQUIRE(w.addEffect(id, std::move(fxPtr)));
        fx->armStobarSpot(2); // Spot C3 (195 m run)

        BehaviorCommand launchCmd{};
        launchCmd.id = "launch";
        launchCmd.params["carrier_mode"] = static_cast<double>(CarrierLaunchMode::Catapult);
        launchCmd.params["carrier_id"] = static_cast<double>(cv17);
        launchCmd.params["stobar_spot"] = 2.0;
        launchCmd.params["complete_agl_m"] = 140.0;
        REQUIRE(w.submit(id, launchCmd).accepted());

        const double stepDt = w.dt() * w.frameSkip();
        bool released = false;
        double maxCatForceN = 0.0;
        double maxRampPitchDeg = 0.0;
        double liftoffVzUp = 0.0;
        double minAltAfterLip = 1e9;
        for (unsigned step = 0; step < stepsFor(w, 18.0); ++step) {
            if (step * stepDt >= 1.0) fx->releaseWheelChocks();
            fleet->step(stepDt);
            w.step();
            const sim::VehicleState* vs = w.vehicleState(id);
            REQUIRE(vs != nullptr);
            const CarrierDeckTelemetry tel = fx->telemetry();
            maxCatForceN = std::max(maxCatForceN, std::abs(tel.catapultForceN));
            if (vs->onGround && tel.catapultPhase == CatapultPhase::Stroke) {
                maxRampPitchDeg = std::max(maxRampPitchDeg, vs->eulerRad[1] * kRad2Deg);
            }
            if (tel.catapultPhase == CatapultPhase::Released) {
                if (!released) {
                    released = true;
                    liftoffVzUp = -vs->velocityNedMs[2];
                }
                minAltAfterLip = std::min(minAltAfterLip, vs->altitudeMslM);
            }
        }
        const sim::VehicleState* finalVs = w.vehicleState(id);
        REQUIRE(finalVs != nullptr);
        INFO("Shandong CV-17 fa18c Spot C3 (195 m, 12 deg): maxCatForce=" << maxCatForceN
             << " N, maxRampPitch=" << maxRampPitchDeg << " deg, liftoffVz=" << liftoffVzUp
             << " m/s, minAltAfterLip=" << minAltAfterLip << " m, finalAlt=" << finalVs->altitudeMslM << " m");

        CHECK(maxCatForceN == Catch::Approx(0.0)); // ZERO fake catapult force!
        CHECK(released);
        CHECK(maxRampPitchDeg >= 7.0);             // Natural FGLGear pitch-up along 12.0 deg ramp!
        CHECK(liftoffVzUp > 2.5);
        CHECK(minAltAfterLip >= 18.0);
        CHECK(!finalVs->onGround);
        CHECK(!finalVs->crashed);
        CHECK(finalVs->altitudeMslM >= 100.0);
    }

    // --- Part C: Navalized Flanker (su27s) 4-Wire Arrested Trap on Liaoning (CV-16, -7.0 deg angled deck) ---
    {
        auto fleet = std::make_shared<CarrierFleet>();
        CarrierSpec spec = makeCarrierPreset("CV-16");
        spec.latitudeRad = 22.0 * kDeg2Rad;
        spec.longitudeRad = 115.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 13.0;
        spec.seaState = 3;
        const auto cv16 = fleet->addCarrier(spec);
        ScopedCarrierBinding bind(fleet.get());

        CarrierState st0{};
        REQUIRE(fleet->carrierState(cv16, st0));
        REQUIRE(st0.geometry.angledDeckDeg == Catch::Approx(-7.0));
        REQUIRE(st0.geometry.activeWireCount() == 4u);
        const double aimAlong = st0.geometry.wireStationAlongM(st0.geometry.targetWireIdx());
        const double rangeAftM = 1300.0;
        double sx = 0, sy = 0;
        st0.geometry.angledToShipXY(aimAlong - rangeAftM, 0.0, sx, sy);
        const double startH = 2.65 + rangeAftM * std::tan(3.5 * kDeg2Rad);
        const double startLocal[3] = {sx, sy, -(st0.geometry.deckHeightMslM + startH)};
        double sLat = 0, sLon = 0, sAlt = 0;
        carrier_math::shipLocalToGeodetic(st0, startLocal, sLat, sLon, sAlt);

        session::WorldOptions opts = modes::options("stobar-cv16-su27s-trap");
        opts.ground = std::make_shared<CarrierGroundProvider>(fleet);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.windSpeedMs = 6.0;
        env.windDirectionDeg = 0.0;
        w.setEnvironment(env);

        const double finalCourse = st0.finalApproachCourseRad();
        const double initTas = 71.0;
        const double uN = std::cos(finalCourse), uE = std::sin(finalCourse);
        const double shipMinusWindN = st0.velocityNedMs[0] - (-6.0);
        const double shipMinusWindE = st0.velocityNedMs[1];
        const double relMag = initTas - (shipMinusWindN * uN + shipMinusWindE * uE);
        const double initHdgDeg = std::atan2(shipMinusWindE + relMag * uE, shipMinusWindN + relMag * uN) * kRad2Deg;

        session::VehicleSpec vspec{};
        vspec.name = "flanker-trap";
        vspec.type = "jsbsim:su27s";
        vspec.initial.latitudeDeg = sLat * kRad2Deg;
        vspec.initial.longitudeDeg = sLon * kRad2Deg;
        vspec.initial.altitudeMslM = sAlt;
        vspec.initial.headingDeg = initHdgDeg;
        vspec.initial.airspeedTrueMs = initTas;
        vspec.initial.fuelFraction = 0.25;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        CarrierDeckEffectConfig dcfg{};
        dcfg.carrierId = cv16;
        dcfg.hookPivotBodyM[0] = -5.6;
        dcfg.hookPivotBodyM[2] = 0.55;
        dcfg.hookLengthM = 2.8;
        dcfg.referenceMassKg = 19500.0;
        dcfg.targetWireRunoutM = 88.0;
        auto fxPtr = std::make_unique<CarrierDeckEffect>(fleet, dcfg);
        CarrierDeckEffect* fx = fxPtr.get();
        fx->setHookCommand(true, true);
        REQUIRE(w.addEffect(id, std::move(fxPtr)));

        // Lower landing gear and full landing flaps (as World's RecoveryBehavior does via configure()).
        REQUIRE(w.submit(id, SupportCommand{GearCommand{1.0}}).accepted());
        REQUIRE(w.submit(id, SupportCommand{FlapsCommand{1.0}}).accepted());

        CarrierRecoveryBehavior recCtrl{};
        BehaviorCommand rcmd{};
        rcmd.id = "carrier_recovery";
        rcmd.params["carrier_id"] = static_cast<double>(cv16);
        rcmd.params["hook_down"] = 1.0;
        rcmd.params["approach_speed_ms"] = 71.0;
        rcmd.params["glideslope_deg"] = 3.5;
        bool started = false;

        const double stepDt = w.dt() * w.frameSkip();
        int wireCaught = 0;
        double minHookHOverWires = 999.0;
        double atWirePitchDeg = 0.0, atWireCgH = 0.0, atWireCross = 0.0, atWireDep = 0.0;
        for (unsigned step = 0; step < stepsFor(w, 34.0); ++step) {
            const sim::VehicleState* vs = w.vehicleState(id);
            REQUIRE(vs != nullptr);
            ControlContext cctx{id, *vs, *vs, stepDt, nullptr, nullptr};
            if (!started) {
                recCtrl.start(cctx, rcmd);
                started = true;
            }
            const Command outCmd = recCtrl.update(cctx, Command{});
            REQUIRE(w.submit(id, outCmd).accepted());

            fleet->step(stepDt);
            w.step();
            const CarrierDeckTelemetry tel = fx->telemetry();
            CarrierState curSt{};
            fleet->carrierState(cv16, curSt);
            double hAlong = 0, hCross = 0;
            curSt.geometry.shipToAngled(tel.hookTipShipLocal[0], tel.hookTipShipLocal[1], hAlong, hCross);
            const double hH = -curSt.geometry.deckHeightMslM - tel.hookTipShipLocal[2];
            if (hAlong >= curSt.geometry.wireStationAlongM(0) - 5.0 &&
                hAlong <= curSt.geometry.wireStationAlongM(3) + 5.0) {
                if (hH < minHookHOverWires) {
                    minHookHOverWires = hH;
                    atWirePitchDeg = vs->eulerRad[1] * kRad2Deg;
                    atWireCgH = vs->altitudeMslM - curSt.geometry.deckHeightMslM;
                    atWireCross = hCross;
                    atWireDep = tel.hookDeployed01;
                }
            }
            if (tel.wireCaught >= 1) wireCaught = tel.wireCaught;
            if (tel.arrestPhase == ArrestPhase::Arrested && tel.relativeDeckSpeedMs < 1.2) break;
        }
        const CarrierDeckTelemetry tel = fx->telemetry();
        const sim::VehicleState* endVs = w.vehicleState(id);
        REQUIRE(endVs != nullptr);
        INFO("Liaoning CV-16 su27s trap: wireCaught=#" << wireCaught << ", runout=" << tel.wireRunoutM
             << " m, relSpd=" << tel.relativeDeckSpeedMs << " m/s, minHookH=" << minHookHOverWires
             << " m, cgH=" << atWireCgH << " m, pitch=" << atWirePitchDeg << " deg, cross=" << atWireCross
             << " m, dep=" << atWireDep);
        CHECK(wireCaught >= 1);
        CHECK(wireCaught <= 4);
        CHECK(tel.arrestPhase == ArrestPhase::Arrested);
        CHECK(tel.relativeDeckSpeedMs < 1.5);
        CHECK(!endVs->crashed);
    }
}

TEST_CASE("carrier: live Sea-State 3 -> 6 setEnvironment blends 6-DOF deck pose smoothly with zero discontinuity",
          "[carrier_vi][seastate_transition]") {
    CarrierFleet fleet;
    CarrierSpec spec = makeCarrierPreset("CV-16");
    spec.latitudeRad = 22.0 * kDeg2Rad;
    spec.longitudeRad = 115.0 * kDeg2Rad;
    spec.headingRad = 0.0;
    spec.speedMs = 13.0;
    spec.seaState = 3;
    spec.seed = 1417672635ull;
    const auto id = fleet.addCarrier(spec);

    CarrierState before{};
    REQUIRE(fleet.carrierState(id, before));
    CHECK(before.seaState == 3);

    // Jump instantaneously to Sea State 6 at t = 0 (mirrors Viewer restart env sync!)
    fleet.setEnvironment(0.0, 22.0, 4.0, 0.4, 0.0);
    CarrierState rightAfter{};
    REQUIRE(fleet.carrierState(id, rightAfter));
    CHECK(rightAfter.seaState == 6);
    CHECK(std::abs(rightAfter.heaveDownM - before.heaveDownM) < 1e-6);
    CHECK(std::abs(rightAfter.pitchRad - before.pitchRad) < 1e-6);
    CHECK(std::abs(rightAfter.rollRad - before.rollRad) < 1e-6);

    // Step across the full 3.5 s blend + a full Sea-State-6 wave period and verify zero deck teleportation spikes
    CarrierState prev = rightAfter;
    double maxStepHeaveJumpM = 0.0;
    double maxHeaveAbsM = 0.0;
    constexpr double kDt = 1.0 / 60.0;
    for (int i = 0; i < 900; ++i) {
        fleet.step(kDt);
        CarrierState cur{};
        REQUIRE(fleet.carrierState(id, cur));
        maxStepHeaveJumpM = std::max(maxStepHeaveJumpM, std::abs(cur.heaveDownM - prev.heaveDownM));
        maxHeaveAbsM = std::max(maxHeaveAbsM, std::abs(cur.heaveDownM));
        prev = cur;
        // Mid-run slider jump 6 -> 1 -> 6 also produces zero step discontinuity
        if (i == 90) fleet.setEnvironment(45.0, 2.0, 0.0, 0.0, 0.0);
        if (i == 120) fleet.setEnvironment(180.0, 24.0, 5.0, 0.5, 0.0);
    }
    CHECK(maxStepHeaveJumpM < 0.06); // < 3.6 m/s vertical heave rate at 60 Hz; zero teleport spike!
    CHECK(maxHeaveAbsM > 0.15);      // Real Sea State 6 carrier heave develops smoothly!
}

// ============================================================================
// 9. Exact Aircraft-vs-Carrier Physical Bump/Scrape & Moving-Deck Crash Coupling
// ============================================================================

TEST_CASE("carrier: graded physical bump/scrape against island, moving-deck wreck/scorch coupling, zero deck dirt dust, and overboard splash quench",
          "[carrier_vi][carrier_crash_physics]") {
    // --- Part A1: Low-speed deck taxi physical bump against CV-18 island superstructure (Regime 1: survives!) ---
    {
        session::WorldOptions opts = modes::options("carrier-island-lowspeed-bump");
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        CarrierSpec spec = makeCarrierPreset("CV-18");
        spec.latitudeRad = 22.0 * kDeg2Rad;
        spec.longitudeRad = 115.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 14.0;
        spec.seaState = 0;
        const auto cv18 = w.addCarrier(spec);
        REQUIRE(cv18 != kNoCarrier);

        CarrierState cs0{};
        REQUIRE(w.carrierFleet()->carrierState(cv18, cs0));
        // Slow airborne hover/pass at 18 m/s relative speed grazing the island port wall (yMin = 22.2 m):
        // closing ~ 3.2 m/s -> elastic-plastic physical bump with sparks & localized damage, ZERO wing shear, ZERO crash!
        const double acLocal[3] = {-58.0, 15.6, -cs0.geometry.deckHeightMslM - 9.0};
        double lat0 = 0.0, lon0 = 0.0, alt0 = 0.0;
        carrier_math::shipLocalToGeodetic(cs0, acLocal, lat0, lon0, alt0);

        session::VehicleSpec vspec{};
        vspec.name = "hornet-bump";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = lat0 * kRad2Deg;
        vspec.initial.longitudeDeg = lon0 * kRad2Deg;
        vspec.initial.altitudeMslM = alt0;
        vspec.initial.headingDeg = 6.0; // ~3.3 m/s East closing into island wall at 32 m/s total (18 m/s wrt ship)
        vspec.initial.airspeedTrueMs = 32.0;
        vspec.initial.fuelFraction = 0.45;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        bool sawDamage = false;
        bool sawSparks = false;
        bool survivedInitialBump = false;
        double minEastVelAfterHit = 1e9;
        for (unsigned step = 0; step < stepsFor(w, 0.75); ++step) {
            w.step();
            const sim::VehicleState* st = w.vehicleState(id);
            if (!st || st->crashed) break;
            if (const auto* ds = w.destructionState(id); ds && ds->overallDamage > 0.01) {
                sawDamage = true;
                survivedInitialBump = !st->crashed;
                minEastVelAfterHit = std::min(minEastVelAfterHit, st->velocityNedMs[1]);
            }
            for (const auto& b : w.debrisField().slots()) {
                if (b.alive && b.ownerVehicleId == id && b.archetype == ipc::DebrisArchetypeV1::SparkEmber) {
                    sawSparks = true;
                }
            }
        }
        const double initEastVelMs = 32.0 * std::sin(6.0 * kDeg2Rad); // +3.34 m/s East toward island
        INFO("Regime 1 low-speed island bump: survived=" << survivedInitialBump
             << ", sawDamage=" << sawDamage << ", sawSparks=" << sawSparks
             << ", initEastVel=" << initEastVelMs << ", minEastVelAfterHit=" << minEastVelAfterHit);
        CHECK(survivedInitialBump);
        CHECK(sawDamage);
        CHECK(sawSparks);
        CHECK(minEastVelAfterHit < initEastVelMs - 0.5); // Real portward (-East) physical rebound impulse away from steel island!
        if (const auto* dsEnd = w.destructionState(id)) {
            CHECK(dsEnd->tier == ms::damage::DestructionTier::Damaged); // Localized scrape damage, NOT whole-wing shear!
        }
    }

    // --- Part A2: High-speed wingtip clip on CV-18 island (Regime 2: right wing shears cleanly & parent kicks!) ---
    {
        session::WorldOptions opts = modes::options("carrier-island-wingshear");
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        CarrierSpec spec = makeCarrierPreset("CV-18");
        spec.latitudeRad = 22.0 * kDeg2Rad;
        spec.longitudeRad = 115.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 14.0;
        spec.seaState = 2;
        const auto cv18 = w.addCarrier(spec);
        REQUIRE(cv18 != kNoCarrier);

        CarrierState cs0{};
        REQUIRE(w.carrierFleet()->carrierState(cv18, cs0));
        const double zMid = -cs0.geometry.deckHeightMslM - 9.5;
        const double acLocal[3] = {-62.0, 15.8, zMid};
        double lat0 = 0.0, lon0 = 0.0, alt0 = 0.0;
        carrier_math::shipLocalToGeodetic(cs0, acLocal, lat0, lon0, alt0);

        session::VehicleSpec vspec{};
        vspec.name = "hornet-scrape";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = lat0 * kRad2Deg;
        vspec.initial.longitudeDeg = lon0 * kRad2Deg;
        vspec.initial.altitudeMslM = alt0;
        vspec.initial.headingDeg = 2.6;
        vspec.initial.airspeedTrueMs = 105.0;
        vspec.initial.fuelFraction = 0.45;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);
        const VelocityCommand levelCmd{105.0, 0.0, 2.6 * kDeg2Rad, kHold, kHold, kHold};
        REQUIRE(w.submit(id, levelCmd).accepted());

        bool wingShearedWhileAirborne = false;
        bool sawSparks = false;
        double minEastVelAfterHit = 1e9;
        for (unsigned step = 0; step < stepsFor(w, 0.8); ++step) {
            w.step();
            const sim::VehicleState* st = w.vehicleState(id);
            if (!st) break;
            if (!st->crashed) {
                if (const auto* ds = w.destructionState(id);
                    ds && ds->tier == ms::damage::DestructionTier::StructuralBreakup) {
                    wingShearedWhileAirborne = true;
                    minEastVelAfterHit = std::min(minEastVelAfterHit, st->velocityNedMs[1]);
                }
            }
            for (const auto& b : w.debrisField().slots()) {
                if (b.alive && b.ownerVehicleId == id && b.archetype == ipc::DebrisArchetypeV1::SparkEmber) {
                    sawSparks = true;
                }
            }
        }
        const double initEastVelMs = 105.0 * std::sin(2.6 * kDeg2Rad); // +4.76 m/s East toward island
        INFO("Regime 2 high-speed island wing shear: wingShearedWhileAirborne=" << wingShearedWhileAirborne
             << ", sawSparks=" << sawSparks << ", initEastVel=" << initEastVelMs
             << ", minEastVelAfterHit=" << minEastVelAfterHit);
        CHECK(wingShearedWhileAirborne);
        CHECK(sawSparks);
        CHECK(minEastVelAfterHit < initEastVelMs - 1.0); // Strong structural-fuse portward rebound impulse!
    }

    // --- Part B: High-energy flight-deck crash on steaming CV-18 (14 m/s) -> deck-locked scorch/fire cores,
    //     zero fake dirt DustPlume on steel deck, and overboard plunge splash + instant fire quench ---
    {
        session::WorldOptions opts = modes::options("carrier-deck-crash-coupling");
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        CarrierSpec spec = makeCarrierPreset("CV-18");
        spec.latitudeRad = 22.0 * kDeg2Rad;
        spec.longitudeRad = 115.0 * kDeg2Rad;
        spec.headingRad = 0.0;
        spec.speedMs = 14.0;
        spec.seaState = 3;
        const auto cv18 = w.addCarrier(spec);
        REQUIRE(cv18 != kNoCarrier);

        CarrierState cs0{};
        REQUIRE(w.carrierFleet()->carrierState(cv18, cs0));
        // Spawn an F/A-18C in a steep gear-up dive onto the mid-aft flight deck so it crashes cleanly on deck.
        const double hitLocal[3] = {-70.0, -4.0, -(cs0.geometry.deckHeightMslM + 18.0)};
        double lat0 = 0.0, lon0 = 0.0, alt0 = 0.0;
        carrier_math::shipLocalToGeodetic(cs0, hitLocal, lat0, lon0, alt0);

        session::VehicleSpec vspec{};
        vspec.name = "hornet-deck-crash";
        vspec.type = "jsbsim:fa18c";
        vspec.initial.latitudeDeg = lat0 * kRad2Deg;
        vspec.initial.longitudeDeg = lon0 * kRad2Deg;
        vspec.initial.altitudeMslM = alt0;
        vspec.initial.headingDeg = 0.0;
        vspec.initial.pitchDeg = -28.0;
        vspec.initial.airspeedTrueMs = 115.0;
        vspec.initial.fuelFraction = 0.65;
        const auto id = w.createVehicle(vspec);
        REQUIRE(id != 0);

        bool crashed = false;
        double impactTimeS = -1.0;
        int dustPlumesSeen = 0;
        int burningChunksOnWater = 0;
        double maxScorchDriftFromDeckM = 0.0;
        int deckScorchSamples = 0;
        int deckBurnCoreSamples = 0;

        for (unsigned step = 0; step < stepsFor(w, 10.0); ++step) {
            w.step();
            const sim::VehicleState* st = w.vehicleState(id);
            CarrierState csNow{};
            REQUIRE(w.carrierFleet()->carrierState(cv18, csNow));

            if (!crashed && ((st && st->crashed) || !st)) {
                crashed = true;
                impactTimeS = w.simTime();
            }
            if (crashed && w.simTime() >= impactTimeS + 0.5) {
                for (const auto& b : w.debrisField().slots()) {
                    if (!b.alive || b.ownerVehicleId != id) continue;
                    if (b.partTag == ipc::DebrisPartTagV1::DustPlume) ++dustPlumesSeen;

                    const double relEcef[3] = {
                        b.positionEcef[0] - csNow.positionEcef[0],
                        b.positionEcef[1] - csNow.positionEcef[1],
                        b.positionEcef[2] - csNow.positionEcef[2]
                    };
                    double bLoc[3] = {};
                    carrier_math::mulMat3TVec(csNow.rotationShipToEcef, relEcef, bLoc);
                    const bool onDeckFootprint = csNow.geometry.isPointOnDeck(bLoc[0], bLoc[1]);
                    const double deckZ = -csNow.geometry.deckSurfaceHeightLocalM(bLoc[0], bLoc[1]);
                    const double approxAltM = -bLoc[2] + csNow.altitudeMslM;

                    if (b.partTag == ipc::DebrisPartTagV1::ScorchMark) {
                        ++deckScorchSamples;
                        const double zErr = std::abs(bLoc[2] - deckZ);
                        maxScorchDriftFromDeckM = std::max(maxScorchDriftFromDeckM, onDeckFootprint ? zErr : 999.0);
                    }
                    if (b.archetype == ipc::DebrisArchetypeV1::BurningChunk && b.burning) {
                        if (onDeckFootprint && std::abs(bLoc[2] - deckZ) < 3.0) {
                            ++deckBurnCoreSamples;
                        } else if (approxAltM <= 0.65) {
                            ++burningChunksOnWater;
                        }
                    }
                }
            }
        }
        CarrierState csEnd{};
        REQUIRE(w.carrierFleet()->carrierState(cv18, csEnd));
        const double shipTravelM = std::hypot(
            (csEnd.latitudeRad - cs0.latitudeRad) * carrier_math::kEarthMeanR,
            (csEnd.longitudeRad - cs0.longitudeRad) * carrier_math::kEarthMeanR * std::cos(cs0.latitudeRad));

        INFO("Deck crash after carrier steamed " << shipTravelM << " m: crashed=" << crashed
             << ", dustPlumesSeen=" << dustPlumesSeen << ", deckScorchSamples=" << deckScorchSamples
             << ", maxScorchDriftFromDeckM=" << maxScorchDriftFromDeckM
             << ", deckBurnCoreSamples=" << deckBurnCoreSamples
             << ", burningChunksOnWater=" << burningChunksOnWater);
        CHECK(crashed);
        CHECK(shipTravelM > 120.0);
        CHECK(dustPlumesSeen == 0);               // ZERO fake granite/soil dirt dust on HY-100 steel flight deck!
        CHECK(deckScorchSamples > 0);             // Charred deck scorch marks exist...
        CHECK(maxScorchDriftFromDeckM < 1.5);     // ...and ride 100% locked to the moving 6-DOF deck!
        CHECK(deckBurnCoreSamples > 0);           // Deck JP-5 fire cores ride 100% locked to the moving deck!
        CHECK(burningChunksOnWater == 0);         // ZERO unquenched burning chunks sitting on open ocean water!
    }
}
