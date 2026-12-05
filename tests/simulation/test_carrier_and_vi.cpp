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
    CarrierSpec spec{};
    spec.name = "CVN-78";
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
                        << finalTel.relativeDeckSpeedMs << " m/s, arrestPhase="
                        << static_cast<int>(finalTel.arrestPhase) << ", alongM=" << finalDeck.angledAlongM);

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
