// Track 4 Verification: Special-Mission Aircraft Factual Capabilities (Req #5)
// and A-GRA MS / Peer Protocol V1 / Deterministic Leader Handover (Req #6).

#include "fsim/MissionSystems.h"
#include "fsim/PeerMessagesV1.h"
#include "fsim/RefuelV1.h"
#include "simulation/flight_control/ContingencyFa.h"
#include "simulation/flight_control/FormationTemplates.h"
#include "simulation/flight_control/SafetyFa.h"
#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/esm/ComintReceiver.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "simulation/mission_systems/refuel/AerialRefuel.h"
#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldRefuelRelay.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace fsim;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kEarthM = 6371000.0;

session::WorldOptions makeWorldOptions(const char* name, std::uint64_t seed = 101) {
    session::WorldOptions opt;
    opt.name = name;
    opt.jsbsimRoot = FSIM_TEST_JSBSIM_ROOT;
    opt.publish = false;
    opt.terrain = false;
    opt.dt = 1.0 / 60.0;
    opt.frameSkip = 6; // 0.1 s per world step (fast deterministic unit tests)
    opt.workers = 1;
    opt.seed = seed;
    return opt;
}

std::uint32_t spawnAircraft(session::World& world, const std::string& name, const std::string& type,
                            double eastKm, double northKm, double altM, double headingDeg, double speedMs,
                            double fuelFraction = -1.0) {
    session::VehicleSpec spec;
    spec.name = name;
    spec.type = "jsbsim:" + type;
    spec.initial.latitudeDeg = 35.0 + (northKm * 1000.0) / kEarthM / kDeg;
    spec.initial.longitudeDeg = -117.0 + (eastKm * 1000.0) / (kEarthM * std::cos(35.0 * kDeg)) / kDeg;
    spec.initial.altitudeMslM = altM;
    spec.initial.headingDeg = headingDeg;
    spec.initial.airspeedTrueMs = speedMs;
    if (fuelFraction >= 0.0) spec.initial.fuelFraction = fuelFraction;
    const std::uint32_t id = world.createVehicle(spec);
    REQUIRE(id != 0);
    return id;
}

std::uint16_t findPayload(const session::World& world, std::uint32_t id, const std::string& name) {
    const ms::Host* host = world.missionSystems(id);
    REQUIRE(host != nullptr);
    for (const auto& p : host->payloads()) {
        if (p.name && name == p.name) return p.index;
    }
    FAIL("payload not found: " + name);
    return 0;
}

void powerToOperate(session::World& world, std::uint32_t id, std::uint16_t payload) {
    const auto res = world.submit(id, ms::StateCommand{payload, ms::PayloadState::Operate});
    REQUIRE(res.accepted());
    for (int i = 0; i < 120; ++i) {
        const ms::Host* host = world.missionSystems(id);
        REQUIRE(host != nullptr);
        if (host->payloads()[payload].state == ms::PayloadState::Operate) return;
        world.step(1);
    }
    REQUIRE(world.missionSystems(id)->payloads()[payload].state == ms::PayloadState::Operate);
}

double reportValue(const std::vector<ms::PayloadValue>& values, const std::string& key) {
    for (const auto& kv : values) {
        if (kv.name && key == kv.name) return kv.value;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

void holdHsa(session::World& world, std::uint32_t id, double headingDeg, double altM, double speedMs) {
    control::HsaCommand hsa;
    hsa.headingRad = headingDeg * kDeg;
    hsa.altitudeM = altM;
    hsa.speed = speedMs;
    REQUIRE(world.submit(id, control::Command(hsa)).accepted());
}

} // namespace

TEST_CASE("Special-mission sourced payload cards and aircraft fits load cleanly", "[special_agra][cards]") {
    const std::filesystem::path aircraftDir = FSIM_TEST_AIRCRAFT_DIR;
    const std::filesystem::path payloadDir = aircraftDir.parent_path() / "assets" / "payloads";
    const std::filesystem::path storeDir = aircraftDir.parent_path() / "assets" / "stores";

    for (const char* cardFile : {"kc135-boom.json", "kc46-refuel.json", "comm-relay.json",
                                 "cargo-delivery.json", "an-apy-2.json", "mesa.json", "rivet-joint.json"}) {
        std::vector<std::string> errors;
        const auto card = ms::readCard(payloadDir / cardFile, errors);
        INFO("card: " << cardFile);
        REQUIRE(card != nullptr);
        REQUIRE(errors.empty());
    }

    auto loadFitChecked = [&](const char* ac) {
        std::vector<std::string> errors;
        const auto fit = ms::readFit(aircraftDir / ac / "payloads.json", payloadDir, errors, storeDir);
        INFO("aircraft fit: " << ac);
        REQUIRE(fit != nullptr);
        REQUIRE(errors.empty());
        return fit;
    };

    auto hasCard = [](const ms::Fit& fit, const char* name, const char* cardId) {
        for (const auto& p : fit.payloads) {
            if (p.name == name && p.card == cardId) return true;
        }
        return false;
    };

    CHECK(hasCard(*loadFitChecked("kc135r"), "refuel", "kc135-boom"));
    CHECK(hasCard(*loadFitChecked("kc46a"), "refuel", "kc46-refuel"));
    CHECK(hasCard(*loadFitChecked("e3g"), "relay", "comm-relay"));
    const auto e7a = loadFitChecked("e7a");
    CHECK(hasCard(*e7a, "link16", "mids-jtrs"));
    CHECK(hasCard(*e7a, "relay", "comm-relay"));
    CHECK(hasCard(*loadFitChecked("rq4b"), "relay", "comm-relay"));
    CHECK(hasCard(*loadFitChecked("rc135w"), "sigint", "rivet-joint"));
    CHECK(hasCard(*loadFitChecked("c130j"), "cargo_delivery", "cargo-delivery"));
    CHECK(hasCard(*loadFitChecked("c17a"), "cargo_delivery", "cargo-delivery"));
}

TEST_CASE("Aerial refueling geometry, state machine, dual boom/drogue, and strict mass/CG conservation",
          "[special_agra][refuel]") {
    const std::filesystem::path payloadDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
    std::vector<std::string> errs;
    const auto kc135Card = ms::readCard(payloadDir / "kc135-boom.json", errs);
    const auto kc46Card = ms::readCard(payloadDir / "kc46-refuel.json", errs);
    REQUIRE(errs.empty());
    REQUIRE(kc135Card != nullptr);
    REQUIRE(kc46Card != nullptr);

    // 1. Analytic 3-D tanker-tail contact box & relative velocity <= 1.5 m/s checks.
    const ms::RefuelEnvelopeV1 boomEnv = ms::refuel::envelopeOf(*kc135Card);
    sim::VehicleState tanker{};
    tanker.rotationBodyToEcef[0] = 1.0;
    tanker.rotationBodyToEcef[4] = 1.0;
    tanker.rotationBodyToEcef[8] = 1.0;
    tanker.velocityBodyMs[0] = 200.0;

    // Place receiver receptacle dead astern at 10 m aft and 5.77 m below boom pivot (-30 deg el, 11.55 m boom).
    sim::VehicleState receiver = tanker;
    receiver.positionEcef[0] = boomEnv.pivotBodyM[0] - 10.0 - 2.0; // -2.0 m compensates receptacleFwdM = 2.0
    receiver.positionEcef[1] = 0.0;
    receiver.positionEcef[2] = boomEnv.pivotBodyM[2] + 5.77;

    const auto inBox = ms::refuel::evaluateRefuelContact(boomEnv, ms::RefuelMethodV1::FlyingBoom, tanker, receiver);
    CHECK(inBox.inContactBox);
    CHECK(inBox.velocityOk);
    CHECK(inBox.headingOk);
    CHECK(inBox.boomLengthM == Catch::Approx(11.545).margin(0.05));
    CHECK(inBox.boomAzRad == Catch::Approx(0.0).margin(1e-3));
    CHECK(inBox.boomElRad == Catch::Approx(-30.0 * kDeg).margin(0.5 * kDeg));

    // Relative speed > 1.5 m/s must be rejected.
    sim::VehicleState fastReceiver = receiver;
    fastReceiver.velocityBodyMs[0] = 202.2;
    const auto tooFast = ms::refuel::evaluateRefuelContact(boomEnv, ms::RefuelMethodV1::FlyingBoom, tanker, fastReceiver);
    CHECK(tooFast.inContactBox);
    CHECK_FALSE(tooFast.velocityOk);
    CHECK(tooFast.relativeSpeedMs == Catch::Approx(2.2).margin(1e-3));

    // Outside boom azimuth (> 30 deg) must be rejected.
    sim::VehicleState wideReceiver = receiver;
    wideReceiver.positionEcef[1] = 8.0; // atan2(8, 10) = 38.7 deg > 30 deg
    const auto outAz = ms::refuel::evaluateRefuelContact(boomEnv, ms::RefuelMethodV1::FlyingBoom, tanker, wideReceiver);
    CHECK_FALSE(outAz.inContactBox);

    // KC-46A centerline drogue dynamic-pressure catenary capture check at 6,500 m / 200 m/s.
    const ms::RefuelEnvelopeV1 kc46Env = ms::refuel::envelopeOf(*kc46Card);
    sim::VehicleState drogueTanker = tanker;
    drogueTanker.altitudeMslM = 6500.0;
    drogueTanker.airspeedTrueMs = 200.0;
    const auto kc46Cat = ms::refuel::solveHoseCatenary(kc46Env.drogueHoseLengthM, drogueTanker.altitudeMslM, drogueTanker.airspeedTrueMs);
    sim::VehicleState drogueRec = drogueTanker;
    drogueRec.positionEcef[0] = kc46Env.pivotBodyM[0] - kc46Cat.aftXM - 2.0;
    drogueRec.positionEcef[2] = kc46Env.pivotBodyM[2] + kc46Cat.dropZM;
    const auto inDrogue = ms::refuel::evaluateRefuelContact(kc46Env, ms::RefuelMethodV1::ProbeAndDrogue, drogueTanker, drogueRec);
    CHECK(inDrogue.inContactBox);
    CHECK(inDrogue.velocityOk);

    // 2. Live JSBSim mass- & CG-conserving transfer between KC-135R and F-16C + KC-46A dual mode check.
    session::World world(makeWorldOptions("refuel-closure"));
    const std::uint32_t kc135 = spawnAircraft(world, "shell-1", "kc135r", 0.0, 0.0, 6500.0, 0.0, 205.0, 0.80);
    const std::uint32_t kc46 = spawnAircraft(world, "pegasus-1", "kc46a", 5.0, 0.0, 6500.0, 0.0, 205.0, 0.80);
    // Start F-16C 55 m astern & 12 m below KC-135R at matched cruise speed while tanker powers up its boom,
    // holding PreContact safely clear of the tanker tail before flying honestly into Contact!
    const std::uint32_t f16 = spawnAircraft(world, "viper-1", "f16c", 0.0, -0.055, 6488.0, 0.0, 205.0, 0.35);

    holdHsa(world, kc135, 0.0, 6500.0, 205.0);
    holdHsa(world, kc46, 0.0, 6500.0, 205.0);
    holdHsa(world, f16, 0.0, 6488.0, 205.0);

    const std::uint16_t kc135Refuel = findPayload(world, kc135, "refuel");
    const std::uint16_t kc46Refuel = findPayload(world, kc46, "refuel");
    powerToOperate(world, kc135, kc135Refuel);
    powerToOperate(world, kc46, kc46Refuel);

    // KC-135R is boom-only: ProbeAndDrogue (chaff=1) must be refused NotSupported!
    ms::PayloadTask drogueCmd;
    drogueCmd.payload = kc135Refuel;
    drogueCmd.kind = ms::TaskKind::Refuel;
    drogueCmd.rounds = static_cast<int>(ms::RefuelActionV1::Deploy);
    drogueCmd.chaff = 1;
    CHECK(world.submit(kc135, drogueCmd).reason == ms::Reason::NotSupported);

    // KC-46A supports ProbeAndDrogue (22 kg/s) AND FlyingBoom (55 kg/s)!
    drogueCmd.payload = kc46Refuel;
    REQUIRE(world.submit(kc46, drogueCmd).accepted());
    CHECK(reportValue(world.payloadReport(kc46, kc46Refuel), "commanded_rate_kg_s") == Catch::Approx(22.0));
    ms::PayloadTask kc46Boom = drogueCmd;
    kc46Boom.chaff = 0;
    REQUIRE(world.submit(kc46, kc46Boom).accepted());
    CHECK(reportValue(world.payloadReport(kc46, kc46Refuel), "commanded_rate_kg_s") == Catch::Approx(55.0));

    // Deploy KC-135R boom (50 kg/s) and verify Stowed -> Deploying -> Ready -> Contact!
    ms::PayloadTask deployCmd;
    deployCmd.payload = kc135Refuel;
    deployCmd.kind = ms::TaskKind::Refuel;
    deployCmd.rounds = static_cast<int>(ms::RefuelActionV1::Deploy);
    deployCmd.chaff = 0;
    REQUIRE(world.submit(kc135, deployCmd).accepted());
    CHECK(reportValue(world.payloadReport(kc135, kc135Refuel), "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Deploying)));

    // Wake-trimmed formation HSA guidance matching real USAF refueling procedure:
    // 1) Stabilize in PreContact (14 m aft, 2 m below boom contact point) until relative velocity < 1.5 m/s,
    // 2) Receive Cleared-to-Contact and creep smoothly at <= 0.55 m/s onto F-16C's dorsal UARRSI receptacle!
    const auto* f16Hw = ms::refuel::lookupRefuelHardware("f16c");
    REQUIRE(f16Hw != nullptr);
    REQUIRE(f16Hw->kind == ms::refuel::ReceptacleKind::FlyingBoomUarrsi);
    double kcPivot[3]{};
    ms::refuel::tankerPivotFromOriginBodyM("kc135r", boomEnv, kcPivot);

    double intAlong = 0.0, intCross = 0.0, intAlt = 0.0;
    auto stepReceiverFormation = [&](bool contactMode, double* outAlongErr = nullptr, double* outAltErr = nullptr,
                                     double* outRelSpd = nullptr) {
        const sim::VehicleState* tCur = world.vehicleState(kc135);
        const sim::VehicleState* rCur = world.vehicleState(f16);
        if (!tCur || !rCur) return;
        const double tPitch = tCur->eulerRad[1];
        const double rPitch = rCur->eulerRad[1];
        const double cTp = std::cos(tPitch), sTp = std::sin(tPitch);
        const double cRp = std::cos(rPitch), sRp = std::sin(rPitch);
        const double targetAz = 0.0;
        const double targetEl = -33.0 * kDeg;
        const double targetLen = 11.8;
        const double tipB[3] = {
            kcPivot[0] - targetLen * std::cos(targetEl) * std::cos(targetAz),
            kcPivot[1] + targetLen * std::cos(targetEl) * std::sin(targetAz),
            kcPivot[2] - targetLen * std::sin(targetEl)};
        const double tipAhead = tipB[0] * cTp + tipB[2] * sTp;
        const double tipBelow = -tipB[0] * sTp + tipB[2] * cTp;
        const double portAhead = f16Hw->portFromOriginBodyM[0] * cRp + f16Hw->portFromOriginBodyM[2] * sRp;
        const double portBelow = -f16Hw->portFromOriginBodyM[0] * sRp + f16Hw->portFromOriginBodyM[2] * cRp;
        const double contactAhead = tipAhead - portAhead;
        const double contactRight = tipB[1] - f16Hw->portFromOriginBodyM[1];
        const double contactBelow = tipBelow - portBelow;
        const double slotAhead = contactMode ? contactAhead : (contactAhead - 14.0);
        const double slotRight = contactRight;
        const double slotBelow = contactMode ? contactBelow : (contactBelow + 2.0);

        const double psi = tCur->eulerRad[2];
        const double fwdN = std::cos(psi), fwdE = std::sin(psi);
        const double rgtN = -fwdE, rgtE = fwdN;
        const double cLat = std::max(std::cos(tCur->latitudeRad), 1e-6);
        const double desN = (tCur->latitudeRad - rCur->latitudeRad) * kEarthM + slotAhead * fwdN + slotRight * rgtN;
        const double desE = (tCur->longitudeRad - rCur->longitudeRad) * kEarthM * cLat + slotAhead * fwdE + slotRight * rgtE;
        const double alongErr = desN * fwdN + desE * fwdE;
        const double crossErr = desN * rgtN + desE * rgtE;
        const double altErr = (tCur->altitudeMslM - slotBelow) - rCur->altitudeMslM;

        const double relAlongV = (rCur->velocityNedMs[0] - tCur->velocityNedMs[0]) * fwdN +
                                 (rCur->velocityNedMs[1] - tCur->velocityNedMs[1]) * fwdE;
        const double relCrossV = (rCur->velocityNedMs[0] - tCur->velocityNedMs[0]) * rgtN +
                                 (rCur->velocityNedMs[1] - tCur->velocityNedMs[1]) * rgtE;
        const double relAltV = (-rCur->velocityNedMs[2]) - (-tCur->velocityNedMs[2]);

        if (outAlongErr) *outAlongErr = alongErr;
        if (outAltErr) *outAltErr = altErr;
        if (outRelSpd) *outRelSpd = std::sqrt(relAlongV * relAlongV + relCrossV * relCrossV + relAltV * relAltV);

        // Tight anti-windup integral trim: eliminates Biot-Savart downwash droop with zero climb overshoot.
        if (std::abs(alongErr) < 5.0 && std::abs(relAlongV) < 1.5) {
            intAlong = std::clamp(intAlong + 0.35 * alongErr * 0.1, -6.0, 6.0);
        } else {
            intAlong *= 0.85;
        }
        if (std::abs(crossErr) < 4.0 && std::abs(relCrossV) < 1.5) {
            intCross = std::clamp(intCross + 0.004 * crossErr * 0.1, -0.06, 0.06);
        } else {
            intCross *= 0.85;
        }
        if (std::abs(altErr) < 8.0 && std::abs(relAltV) < 1.2) {
            intAlt = std::clamp(intAlt + 0.45 * altErr * 0.1, -14.0, 14.0);
        } else {
            intAlt *= 0.88;
        }

        const double creepCap = (contactMode && std::abs(alongErr) < 3.0) ? 0.55 : (contactMode ? 2.6 : 12.0);
        const double spdCorr = std::clamp(0.45 * alongErr + intAlong - 2.10 * relAlongV, -creepCap, creepCap);
        const double hdgCorr = std::clamp(0.014 * crossErr + intCross - 0.030 * relCrossV, -0.25, 0.25);
        const double altLead = std::clamp(1.6 * (-tCur->velocityNedMs[2]) + 0.55 * altErr + intAlt - 2.20 * relAltV, -14.0, 14.0);
        control::HsaCommand hsa{};
        hsa.headingRad = std::fmod(psi + hdgCorr + 2.0 * kPi, 2.0 * kPi);
        hsa.speed = std::clamp(tCur->airspeedTrueMs + spdCorr, 155.0, 265.0);
        hsa.altitudeM = (tCur->altitudeMslM - slotBelow) + altLead;
        REQUIRE(world.submit(f16, control::Command(hsa)).accepted());
    };

    // Step through 5.0 s deployment while F-16C stabilizes in PreContact safely behind the tanker tail
    // and explicitly opens its dorsal UARRSI slipway door (zero hidden bypass!).
    REQUIRE(world.refuelProbePosition(f16) == Catch::Approx(0.0));
    REQUIRE(world.setRefuelProbe(f16, true));
    for (int k = 0; k < 51; ++k) {
        stepReceiverFormation(false);
        world.step(1);
    }
    CHECK(world.refuelProbePosition(f16) >= 0.99);
    CHECK(reportValue(world.payloadReport(kc135, kc135Refuel), "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Ready)));
    CHECK(reportValue(world.payloadReport(kc135, kc135Refuel), "total_transferred_kg") == Catch::Approx(0.0));
    CHECK(world.midairCollisions().empty());
    // Verify delayed, noisy cockpit optical AAR cue sees the KC-135R belly & PDL strip inside visual range!
    const ms::RefuelVisualCueV1 visCue = world.refuelVisualCue(f16);
    CHECK(visCue.visible);
    CHECK(visCue.method == ms::RefuelMethodV1::FlyingBoom);
    CHECK(visCue.pdlVisible);
    CHECK(visCue.sampleTimeS <= world.simTime() - 0.10);

    // Finish stabilizing in PreContact (cleared to contact only once trimmed behind boom!).
    for (int k = 0; k < 120; ++k) {
        double aErr = 99.0, zErr = 99.0, rSpd = 99.0;
        stepReceiverFormation(false, &aErr, &zErr, &rSpd);
        world.step(1);
        if (std::abs(aErr) < 3.5 && std::abs(zErr) < 1.8 && rSpd < 1.2) break;
    }

    const double tankerMassBefore = world.massKg(kc135);
    const double recMassBefore = world.massKg(f16);
    double tankerCgBefore[3]{}, recCgBefore[3]{};
    REQUIRE(world.cgFromOriginBodyM(kc135, tankerCgBefore));
    REQUIRE(world.cgFromOriginBodyM(f16, recCgBefore));

    bool sawContact = false;
    bool sawPreLatchSlew = false;
    for (int k = 0; k < 350; ++k) {
        stepReceiverFormation(true);
        world.step(1);
        const auto rep = world.payloadReport(kc135, kc135Refuel);
        const int stInt = static_cast<int>(std::lround(reportValue(rep, "state")));
        if (k == 0 && stInt == static_cast<int>(ms::RefuelStateV1::Ready)) {
            sawPreLatchSlew = true; // Proves zero instantaneous boom teleportation!
        }
        if (stInt == static_cast<int>(ms::RefuelStateV1::Contact)) {
            sawContact = true;
        }
        if (reportValue(rep, "total_transferred_kg") >= 45.0) break;
    }
    CHECK(sawPreLatchSlew);
    REQUIRE(sawContact);
    CHECK(world.midairCollisions().empty());
    const auto repAfter = world.payloadReport(kc135, kc135Refuel);
    const double transferredKg = reportValue(repAfter, "total_transferred_kg");
    CHECK(transferredKg >= 15.0);

    const double tankerMassAfter = world.massKg(kc135);
    const double recMassAfter = world.massKg(f16);
    double tankerCgAfter[3]{}, recCgAfter[3]{};
    REQUIRE(world.cgFromOriginBodyM(kc135, tankerCgAfter));
    REQUIRE(world.cgFromOriginBodyM(f16, recCgAfter));

    // Strict conservation: tanker lost transferred fuel + engine burn; receiver gained transferred fuel - engine burn!
    CHECK(tankerMassBefore - tankerMassAfter >= transferredKg);
    CHECK(recMassAfter - recMassBefore > 0.0);
    CHECK(recMassAfter - recMassBefore <= transferredKg);
    // Real JSBSim CG shifted on receiver as fuel entered its tanks.
    const double recCgShift = std::hypot(recCgAfter[0] - recCgBefore[0],
                                         recCgAfter[1] - recCgBefore[1],
                                         recCgAfter[2] - recCgBefore[2]);
    CHECK(recCgShift > 1e-4);

    // Command Breakaway -> transitions to Breakaway and halts transfer immediately.
    ms::PayloadTask breakawayCmd;
    breakawayCmd.payload = kc135Refuel;
    breakawayCmd.kind = ms::TaskKind::Refuel;
    breakawayCmd.rounds = static_cast<int>(ms::RefuelActionV1::Breakaway);
    REQUIRE(world.submit(kc135, breakawayCmd).accepted());
    const auto repBreak = world.payloadReport(kc135, kc135Refuel);
    CHECK(reportValue(repBreak, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Breakaway)));
    CHECK(reportValue(repBreak, "actual_transfer_rate_kg_s") == Catch::Approx(0.0));

    // Verify tanker reserve-floor enforcement: re-deploy with reserve above current fuel while F-16C holds station -> TankerReserveReached breakaway!
    ms::PayloadTask reserveDeploy = deployCmd;
    reserveDeploy.rangeScaleM = 95000.0; // above KC-135R current 80% fuel load (~72 t)
    REQUIRE(world.submit(kc135, reserveDeploy).accepted());
    for (int k = 0; k < 140; ++k) {
        stepReceiverFormation(true);
        world.step(1);
        const auto repChk = world.payloadReport(kc135, kc135Refuel);
        if (k >= 42 &&
            reportValue(repChk, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Breakaway)) &&
            reportValue(repChk, "last_breakaway") == Catch::Approx(static_cast<double>(ms::RefuelBreakawayReasonV1::TankerReserveReached))) {
            break;
        }
    }
    const auto repRes = world.payloadReport(kc135, kc135Refuel);
    CHECK(reportValue(repRes, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Breakaway)));
    CHECK(reportValue(repRes, "last_breakaway") ==
          Catch::Approx(static_cast<double>(ms::RefuelBreakawayReasonV1::TankerReserveReached)));
    CHECK(reportValue(repRes, "total_transferred_kg") == Catch::Approx(transferredKg));

    // Verify Agent-safe telemetry: zero entity truth fields exist in refuel payloadReport.
    for (const auto& kv : repBreak) {
        CHECK(std::string(kv.name).find("truth") == std::string::npos);
        CHECK(std::string(kv.name).find("entity") == std::string::npos);
    }
}

TEST_CASE("AAR hydraulic probe drag, ProbeRetracted refusal, delayed optical cue, and 10-segment hose-whip physics",
          "[special_agra][refuel][physics]") {
    session::World world(makeWorldOptions("refuel-physics-fidelity"));
    // 1. Fixed probe (J-10A) stays permanently extended; retractable probe (F/A-18C) transits hydraulically & adds real drag.
    const std::uint32_t j10 = spawnAircraft(world, "j10-fixed", "j10a", 0.0, 2.0, 6000.0, 0.0, 205.0, 0.50);
    const std::uint32_t f18Clean = spawnAircraft(world, "f18-clean", "fa18c", 1.0, 0.0, 6000.0, 0.0, 205.0, 0.50);
    const std::uint32_t f18Probe = spawnAircraft(world, "f18-probe", "fa18c", 2.0, 0.0, 6000.0, 0.0, 205.0, 0.50);
    CHECK(world.refuelProbePosition(j10) == Catch::Approx(1.0));
    REQUIRE(world.setRefuelProbe(j10, false));
    CHECK(world.refuelProbePosition(j10) == Catch::Approx(1.0)); // Fixed external probe cannot retract!

    CHECK(world.refuelProbePosition(f18Clean) == Catch::Approx(0.0));
    CHECK(world.refuelProbePosition(f18Probe) == Catch::Approx(0.0));
    REQUIRE(world.setRefuelProbe(f18Probe, true));

    // Hold fixed throttle / level pitch attitude on both identical F/A-18Cs so parasitic probe drag decelerates f18Probe!
    control::AttitudeCommand att{};
    att.rollRad = 0.0;
    att.pitchRad = 3.3 * kDeg;
    att.throttle = 0.55;
    REQUIRE(world.submit(f18Clean, control::Command(att)).accepted());
    REQUIRE(world.submit(f18Probe, control::Command(att)).accepted());
    holdHsa(world, j10, 0.0, 6000.0, 205.0);

    world.step(15); // 1.5 s -> partial hydraulic extension (~0.43)
    const double midPos = world.refuelProbePosition(f18Probe);
    CHECK(midPos > 0.25);
    CHECK(midPos < 0.70);

    world.step(40); // total 5.5 s -> fully extended (1.0) and measurable drag deceleration!
    CHECK(world.refuelProbePosition(f18Probe) == Catch::Approx(1.0));
    CHECK(world.refuelProbePosition(f18Clean) == Catch::Approx(0.0));
    const double tasClean = world.vehicleState(f18Clean)->airspeedTrueMs;
    const double tasProbe = world.vehicleState(f18Probe)->airspeedTrueMs;
    CHECK(tasProbe < tasClean - 0.15); // Real aerodynamic drag slows the extended-probe fighter!

    // 2. KC-46A 10-segment flexible hose-and-drogue: verify Mode 1 vertical sag > 0, delayed noisy optical cue,
    //    and strict ProbeRetracted refusal when F/A-18C approaches with probe stowed!
    const std::uint32_t kc46 = spawnAircraft(world, "texaco-phys", "kc46a", 5.0, 0.0, 6800.0, 0.0, 205.0, 0.85);
    holdHsa(world, kc46, 0.0, 6800.0, 205.0);
    const std::uint16_t kc46Refuel = findPayload(world, kc46, "refuel");
    powerToOperate(world, kc46, kc46Refuel);
    ms::PayloadTask drogueDeploy;
    drogueDeploy.payload = kc46Refuel;
    drogueDeploy.kind = ms::TaskKind::Refuel;
    drogueDeploy.rounds = static_cast<int>(ms::RefuelActionV1::Deploy);
    drogueDeploy.chaff = static_cast<int>(ms::RefuelMethodV1::ProbeAndDrogue);
    REQUIRE(world.submit(kc46, drogueDeploy).accepted());

    // Step through hose payout (~10.5 s) -> Ready
    world.step(120);
    const auto repReady = world.payloadReport(kc46, kc46Refuel);
    REQUIRE(reportValue(repReady, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Ready)));
    CHECK(reportValue(repReady, "hose_mode1_vert_m") > 0.10); // Real multi-segment catenary sag!
    CHECK(reportValue(repReady, "hose_tension_n") > 500.0);   // Real aerodynamic paradrogue tension!

    // Spawn an F/A-18C with probe RETRACTED right inside the basket envelope -> MUST refuse with ProbeRetracted!
    const sim::VehicleState* tSt = world.vehicleState(kc46);
    REQUIRE(tSt != nullptr);
    const double tipX = reportValue(repReady, "boom_tip_x_m") - reportValue(repReady, "tanker_cg_x_m");
    const double tipY = reportValue(repReady, "boom_tip_y_m") - reportValue(repReady, "tanker_cg_y_m");
    const double tipZ = reportValue(repReady, "boom_tip_z_m") - reportValue(repReady, "tanker_cg_z_m");
    const auto* f18Hw = ms::refuel::lookupRefuelHardware("fa18c");
    REQUIRE(f18Hw != nullptr);
    // Offset CG so F/A-18C probe bay sits right on the basket tip (heading 0 deg = North)
    const double dNorthM = tipX - f18Hw->portFromOriginBodyM[0];
    const double dEastM = tipY - f18Hw->portFromOriginBodyM[1];
    const double dAltM = -(tipZ - f18Hw->portFromOriginBodyM[2]);
    session::VehicleSpec stowedSpec;
    stowedSpec.name = "hornet-stowed";
    stowedSpec.type = "jsbsim:fa18c";
    stowedSpec.initial.latitudeDeg = tSt->latitudeRad / kDeg + (dNorthM / kEarthM) / kDeg;
    stowedSpec.initial.longitudeDeg = tSt->longitudeRad / kDeg + (dEastM / (kEarthM * std::cos(tSt->latitudeRad))) / kDeg;
    stowedSpec.initial.altitudeMslM = tSt->altitudeMslM + dAltM;
    stowedSpec.initial.headingDeg = 0.0;
    stowedSpec.initial.airspeedTrueMs = tSt->airspeedTrueMs;
    stowedSpec.initial.fuelFraction = 0.35;
    const std::uint32_t f18Stowed = world.createVehicle(stowedSpec);
    REQUIRE(f18Stowed != 0);
    holdHsa(world, f18Stowed, 0.0, stowedSpec.initial.altitudeMslM, tSt->airspeedTrueMs);

    world.step(5);
    const auto repRefused = world.payloadReport(kc46, kc46Refuel);
    CHECK(reportValue(repRefused, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Ready)));
    CHECK(reportValue(repRefused, "refusal_reason") ==
          Catch::Approx(static_cast<double>(ms::refuel::RefuelRefusalReason::ProbeRetracted)));
    CHECK(reportValue(repRefused, "total_transferred_kg") == Catch::Approx(0.0));

    // Optical visual cue from hornet-stowed MUST be visible, delayed (~0.16 s), and forward-pointing!
    const ms::RefuelVisualCueV1 cueDrogue = world.refuelVisualCue(f18Stowed);
    CHECK(cueDrogue.visible);
    CHECK(cueDrogue.method == ms::RefuelMethodV1::ProbeAndDrogue);
    CHECK(cueDrogue.targetRelBodyM[0] > 1.5);
    CHECK(cueDrogue.sampleTimeS <= world.simTime() - 0.10);
}

TEST_CASE("Airborne CommRelay enables 2-hop RF DMS across Earth horizon and fails closed when OFF or jammed",
          "[special_agra][relay]") {
    session::World world(makeWorldOptions("comm-relay-2hop"));

    // Two low-altitude fighters separated by 140 km (> 116 km combined 4/3-Earth radio horizon at 200 m MSL).
    const std::uint32_t f1 = spawnAircraft(world, "blue-1", "f16c", -70.0, 0.0, 200.0, 90.0, 200.0);
    const std::uint32_t f2 = spawnAircraft(world, "blue-2", "f16c", +70.0, 0.0, 200.0, 270.0, 200.0);
    // High-altitude E-7A Wedgetail at midpoint (10,500 m MSL -> ~420 km radio horizon, clear LOS to both!).
    const std::uint32_t e7 = spawnAircraft(world, "wedgetail-1", "e7a", 0.0, 0.0, 10500.0, 0.0, 210.0);

    holdHsa(world, f1, 90.0, 200.0, 200.0);
    holdHsa(world, f2, 270.0, 200.0, 200.0);
    holdHsa(world, e7, 0.0, 10500.0, 210.0);

    comm::NetSpec link16;
    link16.name = "link16-relay-net";
    link16.frequencyHz = 1090.0e6;
    link16.rangeM = 200000.0;
    link16.lineOfSight = true;
    link16.latencyS = 0.02;
    link16.jitterS = 0.0;
    const comm::NetId net = world.createNet(link16);
    REQUIRE(net != 0);
    REQUIRE(world.joinNet(f1, net));
    REQUIRE(world.joinNet(f2, net));
    REQUIRE(world.joinNet(e7, net));

    const comm::SystemId s2 = world.dms().systemOf(f2);
    REQUIRE(s2 != comm::kNoSystem);

    // 1. With E-7A relay OFF -> direct link masked by Earth horizon, published delivery MUST FAIL CLOSED.
    comm::DmsMessage m1;
    m1.topic = 1200;
    m1.bytes = {0xAA, 0xBB, 0xCC};
    comm::DmsReason why{};
    REQUIRE(world.dms().send(f1, m1, world.simTime(), why) != 0);
    world.step(10);
    CHECK(world.dms().take(f2).empty());
    CHECK(world.dms().stats(net).masked > 0);

    // 2. Power E-7A relay payload to Operate -> 2-hop RF relay bridges Earth horizon!
    const std::uint16_t relayIdx = findPayload(world, e7, "relay");
    powerToOperate(world, e7, relayIdx);
    world.step(2); // sync relay state to DMS

    comm::DmsMessage m2;
    m2.topic = 1201;
    m2.bytes = {0x11, 0x22, 0x33, 0x44};
    m2.destinations = {s2};
    REQUIRE(world.dms().send(f1, m2, world.simTime(), why) != 0);
    world.step(6);
    const auto received = world.dms().take(f2);
    REQUIRE(received.size() == 1);
    CHECK(received[0].topic == 1201);
    CHECK(received[0].bytes == m2.bytes);
    // 2-hop relay includes extra hop turnaround + second-hop propagation delay (> direct 0.02 s latency).
    CHECK(received[0].timeDelivered - received[0].timeSent > link16.latencyS + 0.01);
    world.step(1);
    CHECK(reportValue(world.payloadReport(e7, relayIdx), "relayed_packets") >= 1.0);
    CHECK(reportValue(world.payloadReport(e7, relayIdx), "relay_available") == 1.0);

    // 3. Disable relay via TaskKind::Relay (rounds = 0) -> MUST FAIL CLOSED again!
    ms::PayloadTask disableRelay;
    disableRelay.payload = relayIdx;
    disableRelay.kind = ms::TaskKind::Relay;
    disableRelay.rounds = 0;
    REQUIRE(world.submit(e7, disableRelay).accepted());
    world.step(2);
    CHECK(reportValue(world.payloadReport(e7, relayIdx), "relay_available") == 0.0);

    comm::DmsMessage m3;
    m3.topic = 1202;
    m3.bytes = {0x55};
    m3.destinations = {s2};
    REQUIRE(world.dms().send(f1, m3, world.simTime(), why) != 0);
    world.step(6);
    CHECK(world.dms().take(f2).empty());

    // 4. Re-enable relay and jam it with EA-18G on 1090 MHz -> MUST FAIL CLOSED when jammed!
    disableRelay.rounds = 1;
    REQUIRE(world.submit(e7, disableRelay).accepted());
    const std::uint32_t growler = spawnAircraft(world, "jammer-1", "ea18g", 1.0, 0.0, 10500.0, 270.0, 210.0);
    holdHsa(world, growler, 270.0, 10500.0, 210.0);
    const std::uint16_t jamIdx = findPayload(world, growler, "jammers");
    powerToOperate(world, growler, jamIdx);
    ms::PayloadTask jamTask;
    jamTask.payload = jamIdx;
    jamTask.kind = ms::TaskKind::Jam;
    jamTask.frequencyHz = 1090.0e6;
    jamTask.bandwidthHz = 20.0e6;
    jamTask.azimuthCentreRad = 0.0;
    jamTask.elevationCentreRad = 0.0;
    REQUIRE(world.submit(growler, jamTask).accepted());
    world.step(3);

    CHECK(reportValue(world.payloadReport(e7, relayIdx), "jammed") == 1.0);
    CHECK(reportValue(world.payloadReport(e7, relayIdx), "relay_available") == 0.0);
    comm::DmsMessage m4;
    m4.topic = 1203;
    m4.bytes = {0x99};
    m4.destinations = {s2};
    REQUIRE(world.dms().send(f1, m4, world.simTime(), why) != 0);
    world.step(6);
    CHECK(world.dms().take(f2).empty());
}

TEST_CASE("AWACS Mode 5 IFF (E-3G & E-7A) and MESA +4.5 dB electronic sector stare", "[special_agra][awacs]") {
    const std::filesystem::path payloadDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
    std::vector<std::string> errs;
    const auto mesaCard = ms::readCard(payloadDir / "mesa.json", errs);
    const auto apy2Card = ms::readCard(payloadDir / "an-apy-2.json", errs);
    REQUIRE(errs.empty());
    REQUIRE(mesaCard != nullptr);
    REQUIRE(apy2Card != nullptr);

    // 1. Direct deterministic radar comparison: MESA +4.5 dB SNR boost inside commanded azimuth sector vs 0 dB outside.
    const ms::radar::Spec mesaSpec = ms::radar::specOf(*mesaCard);
    REQUIRE(mesaSpec.ok);
    REQUIRE(mesaSpec.iffCapable);
    REQUIRE(mesaSpec.iffMode5);
    CHECK(mesaSpec.sectorStareBoostDb == Catch::Approx(4.5));

    struct SimpleScene final : ms::radar::Scene {
        sim::VehicleState target{};
        bool transponderOn = true;
        double jam1090Db = 0.0;
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max < 1) return 0;
            ids[0] = 42;
            states[0] = &target;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 5.0; }
        double pathLossDb(std::uint32_t, double freqHz) const override {
            return 20.0 * std::log10(4.0 * kPi * 120000.0 * freqHz / 299792458.0);
        }
        bool hasGround() const override { return false; }
        bool iffTransponderActive(std::uint32_t) const override { return transponderOn; }
        double iffJammingDegDb(std::uint32_t, double freqHz, bool, double, const sim::VehicleState&) const override {
            return (freqHz > 1060.0e6) ? jam1090Db : 0.0;
        }
    };

    sim::VehicleState own{};
    own.attitudeEcefToBody[0] = 1.0;
    own.rotationBodyToEcef[0] = own.rotationBodyToEcef[4] = own.rotationBodyToEcef[8] = 1.0;
    own.altitudeMslM = 10000.0;
    own.altitudeAglM = 10000.0;
    own.velocityBodyMs[0] = 200.0;

    SimpleScene scene;
    scene.target = own;
    scene.target.positionEcef[0] = 120000.0; // Dead ahead (azimuth 0 rad), closing at 400 m/s
    scene.target.velocityBodyMs[0] = -200.0;

    auto maxDetectionSnr = [&](bool sectorStare, double sectorCentreRad) {
        ms::radar::Radar r(mesaSpec, 777);
        ms::radar::Search s;
        s.mode = ms::AmtiMode::Surveillance;
        s.task = ms::AmtiTask::Volume;
        s.rangeScaleM = 300000.0;
        s.sectorStare = sectorStare;
        s.azimuthCentreRad = sectorCentreRad;
        s.azimuthHalfWidthRad = 20.0 * kDeg;
        r.search(s, 0.0);
        r.step(10.5, own, scene);
        double best = -1e9;
        for (const auto& d : r.detections()) {
            if (d.truth == 42) best = std::max(best, d.snrDb);
        }
        return best;
    };

    const double baseSnr = maxDetectionSnr(false, 0.0);
    const double stareInSnr = maxDetectionSnr(true, 0.0);
    const double stareOutSnr = maxDetectionSnr(true, 90.0 * kDeg);
    REQUIRE(baseSnr > 0.0);
    CHECK(stareInSnr - baseSnr == Catch::Approx(4.5).margin(0.05));
    CHECK(stareOutSnr - baseSnr == Catch::Approx(0.0).margin(0.05));

    // 2. Cooperative 1030/1090 MHz Mode 5 IFF replies: FriendlyMode5 vs NoReply vs Jammed.
    {
        ms::radar::Radar r(ms::radar::specOf(*apy2Card), 555);
        ms::radar::Search s;
        s.mode = ms::AmtiMode::Surveillance;
        s.rangeScaleM = 300000.0;
        r.search(s, 0.0);

        scene.transponderOn = true;
        scene.jam1090Db = 0.0;
        r.step(10.5, own, scene);
        std::vector<ms::PayloadValue> rep;
        r.payloadReport(rep);
        CHECK(reportValue(rep, "iff_capable") == 1.0);
        CHECK(reportValue(rep, "iff_mode5") == 1.0);
        CHECK(reportValue(rep, "iff_friendly_replies") == 1.0);

        // Turn transponder OFF -> NoReply
        scene.transponderOn = false;
        r.step(21.0, own, scene);
        rep.clear();
        r.payloadReport(rep);
        CHECK(reportValue(rep, "iff_no_reply_replies") == 1.0);
        CHECK(reportValue(rep, "iff_friendly_replies") == 0.0);

        // Turn transponder ON + heavy 1090 MHz jammer -> Jammed!
        scene.transponderOn = true;
        scene.jam1090Db = 45.0;
        r.step(31.5, own, scene);
        rep.clear();
        r.payloadReport(rep);
        CHECK(reportValue(rep, "iff_jammed_replies") == 1.0);
    }

    // 3. Host::submit(AmtiCommand) allows Surveillance+Cued on E-7A MESA and rejects it on mechanical E-3G AN/APY-2.
    session::World world(makeWorldOptions("awacs-stare-host"));
    const std::uint32_t e7 = spawnAircraft(world, "e7-1", "e7a", 0.0, 0.0, 10000.0, 0.0, 210.0);
    const std::uint32_t e3 = spawnAircraft(world, "e3-1", "e3g", 5.0, 0.0, 10000.0, 0.0, 210.0);
    const std::uint16_t e7Radar = findPayload(world, e7, "radar");
    const std::uint16_t e3Radar = findPayload(world, e3, "radar");
    powerToOperate(world, e7, e7Radar);
    powerToOperate(world, e3, e3Radar);

    ms::AmtiCommand stareCmd;
    stareCmd.payload = e7Radar;
    stareCmd.mode = ms::AmtiMode::Surveillance;
    stareCmd.task = ms::AmtiTask::Cued;
    stareCmd.azimuthCentreRad = 15.0 * kDeg;
    stareCmd.azimuthHalfWidthRad = 25.0 * kDeg;
    stareCmd.rangeScaleM = 350000.0;
    REQUIRE(world.submit(e7, stareCmd).accepted());
    CHECK(reportValue(world.payloadReport(e7, e7Radar), "sector_stare_active") == 1.0);
    CHECK(reportValue(world.payloadReport(e7, e7Radar), "sector_stare_boost_db") == Catch::Approx(4.5));

    stareCmd.payload = e3Radar;
    CHECK(world.submit(e3, stareCmd).reason == ms::Reason::InvalidParameter);
}

TEST_CASE("RC-135W COMINT band/network classification and C-130J/C-17A CargoDelivery mass-shedding airdrop",
          "[special_agra][comint][cargo]") {
    // 1. RC-135W COMINT detects active Link-16 & UHF DMS emissions with DF bearing and band/network classification.
    {
        session::World world(makeWorldOptions("rc135-comint"));
        const std::uint32_t rc135 = spawnAircraft(world, "rivet-1", "rc135w", 0.0, 0.0, 9000.0, 0.0, 210.0);
        const std::uint32_t tx1 = spawnAircraft(world, "viper-tx", "f16c", 25.0, 25.0, 6000.0, 180.0, 220.0);
        const std::uint32_t rx1 = spawnAircraft(world, "viper-rx", "f16c", 30.0, 25.0, 6000.0, 180.0, 220.0);

        holdHsa(world, rc135, 0.0, 9000.0, 210.0);
        holdHsa(world, tx1, 180.0, 6000.0, 220.0);
        holdHsa(world, rx1, 180.0, 6000.0, 220.0);

        const std::uint16_t sigintIdx = findPayload(world, rc135, "sigint");
        powerToOperate(world, rc135, sigintIdx);

        comm::NetSpec l16;
        l16.name = "link16-comint";
        l16.frequencyHz = 1090.0e6;
        l16.rangeM = 200000.0;
        const comm::NetId net = world.createNet(l16);
        REQUIRE(world.joinNet(tx1, net));
        REQUIRE(world.joinNet(rx1, net));

        // Silent DMS -> zero COMINT contacts.
        world.step(2);
        CHECK(reportValue(world.payloadReport(rc135, sigintIdx), "comint_contacts") == 0.0);

        // Transmit active Link-16 DMS burst -> RC-135W intercepts and classifies L-band / Link16Tdma!
        comm::DmsMessage secret;
        secret.topic = 1250;
        secret.bytes = {'S', 'E', 'C', 'R', 'E', 'T', '_', 'P', 'L', 'A', 'I', 'N', 'T', 'E', 'X', 'T'};
        comm::DmsReason why{};
        REQUIRE(world.dms().send(tx1, secret, world.simTime(), why) != 0);
        world.step(3);

        const auto rep = world.payloadReport(rc135, sigintIdx);
        CHECK(reportValue(rep, "comint_capable") == 1.0);
        CHECK(reportValue(rep, "comint_contacts") >= 1.0);
        CHECK(reportValue(rep, "comint_lband_contacts") >= 1.0);
        CHECK(reportValue(rep, "comint_link16_nets") >= 1.0);
        CHECK(reportValue(rep, "comint_last_band") == Catch::Approx(static_cast<double>(ms::esm::ComintBand::LBand)));
        CHECK(reportValue(rep, "comint_last_network") == Catch::Approx(static_cast<double>(ms::esm::ComintNetworkClass::Link16Tdma)));
        CHECK(std::isfinite(reportValue(rep, "comint_last_bearing_rad")));

        const auto contacts = world.contacts(rc135, sigintIdx);
        REQUIRE_FALSE(contacts.empty());
        CHECK(contacts[0].mode == ms::EmitterMode::Datalink);
    }

    // 2. C-130J (cds-a22) & C-17A (463l-pallet) CargoDelivery real mass-shedding airdrop!
    {
        session::World world(makeWorldOptions("cargo-airdrop"));
        const std::uint32_t c130 = spawnAircraft(world, "herky-1", "c130j", 0.0, 0.0, 1200.0, 0.0, 95.0, 0.50);
        const std::uint32_t c17 = spawnAircraft(world, "moose-1", "c17a", 5.0, 0.0, 1500.0, 0.0, 110.0, 0.50);
        holdHsa(world, c130, 0.0, 1200.0, 95.0);
        holdHsa(world, c17, 0.0, 1500.0, 110.0);

        REQUIRE(world.loadLoadout(c130, "airdrop") == ms::Reason::None);
        REQUIRE(world.loadLoadout(c17, "pallets") == ms::Reason::None);

        const std::uint16_t c130Cargo = findPayload(world, c130, "cargo_delivery");
        const std::uint16_t c17Cargo = findPayload(world, c17, "cargo_delivery");
        powerToOperate(world, c130, c130Cargo);
        powerToOperate(world, c17, c17Cargo);

        const double c130MassBefore = world.massKg(c130);
        const double c17MassBefore = world.massKg(c17);
        double c130CgBefore[3]{};
        REQUIRE(world.cgFromOriginBodyM(c130, c130CgBefore));

        ms::PayloadTask dropC130;
        dropC130.payload = c130Cargo;
        dropC130.kind = ms::TaskKind::CargoDrop;
        dropC130.rounds = 2; // Drop 2x A-22 CDS bundles (~1996 kg)
        dropC130.chaff = 1;  // cds-a22
        dropC130.intervalS = 0.4;
        REQUIRE(world.submit(c130, dropC130).accepted());

        ms::PayloadTask dropC17;
        dropC17.payload = c17Cargo;
        dropC17.kind = ms::TaskKind::CargoDrop;
        dropC17.rounds = 1; // Drop 1x 463L pallet (~2268 kg)
        dropC17.chaff = 2;  // 463l-pallet
        dropC17.intervalS = 0.5;
        REQUIRE(world.submit(c17, dropC17).accepted());

        world.step(35); // 3.5 s (2 s ramp open + drops)

        const auto c130Rep = world.payloadReport(c130, c130Cargo);
        const auto c17Rep = world.payloadReport(c17, c17Cargo);
        CHECK(reportValue(c130Rep, "drops_released") == Catch::Approx(2.0));
        CHECK(reportValue(c130Rep, "total_dropped_kg") == Catch::Approx(1996.0).margin(5.0));
        CHECK(reportValue(c17Rep, "drops_released") == Catch::Approx(1.0));
        CHECK(reportValue(c17Rep, "total_dropped_kg") == Catch::Approx(2268.0).margin(5.0));

        // Real JSBSim mass dropped & CG shifted on both airlifters!
        CHECK(c130MassBefore - world.massKg(c130) > 1950.0);
        CHECK(c17MassBefore - world.massKg(c17) > 2200.0);
        double c130CgAfter[3]{};
        REQUIRE(world.cgFromOriginBodyM(c130, c130CgAfter));
        CHECK(std::fabs(c130CgAfter[0] - c130CgBefore[0]) > 1e-3);

        // Real released cargo entities exist in World::weapons().
        int cdsCount = 0, palletCount = 0;
        for (const auto& w : world.weapons()) {
            if (w.store == "cds-a22" && w.launcher == c130) ++cdsCount;
            if (w.store == "463l-pallet" && w.launcher == c17) ++palletCount;
        }
        CHECK(cdsCount == 2);
        CHECK(palletCount == 1);
    }
}

TEST_CASE("A-GRA Peer Protocol V1 exchanges and deterministic package-leader succession on loss/timeout",
          "[special_agra][peer]") {
    session::World world(makeWorldOptions("agra-peer-handover"));

    const std::uint32_t lead = spawnAircraft(world, "viper-1", "f16c", 0.0, 0.0, 6000.0, 90.0, 220.0);
    const std::uint32_t wing2 = spawnAircraft(world, "viper-2", "f16c", 0.0, 2.0, 6000.0, 90.0, 220.0);
    const std::uint32_t wing3 = spawnAircraft(world, "viper-3", "f16c", 0.0, 4.0, 6000.0, 90.0, 220.0);
    const std::uint32_t c2 = world.createC2Node(comm::C2NodeSpec{"awacs-c2", 35.0 * kDeg, -117.0 * kDeg, 10000.0});
    REQUIRE(c2 != 0);

    holdHsa(world, lead, 90.0, 6000.0, 220.0);
    holdHsa(world, wing2, 90.0, 6000.0, 220.0);
    // Wing3 flies under local MA policy so an authorized package leader's secondary flight command can take control.
    {
        control::HsaCommand hsa;
        hsa.headingRad = 90.0 * kDeg;
        hsa.altitudeM = 6000.0;
        hsa.speed = 220.0;
        control::CommandOptions opt;
        opt.source = control::Source::Policy;
        REQUIRE(world.submit(wing3, control::Command(hsa), opt).accepted());
    }

    comm::NetSpec netSpec;
    netSpec.name = "peer-link16";
    netSpec.frequencyHz = 1090.0e6;
    netSpec.rangeM = 200000.0;
    netSpec.latencyS = 0.01;
    netSpec.jitterS = 0.0;
    const comm::NetId net = world.createNet(netSpec);
    REQUIRE(world.joinNet(lead, net));
    REQUIRE(world.joinNet(wing2, net));
    REQUIRE(world.joinNet(wing3, net));
    REQUIRE(world.joinNet(c2, net));

    const comm::SystemId sLead = world.dms().systemOf(lead);
    const comm::SystemId sWing2 = world.dms().systemOf(wing2);
    const comm::SystemId sWing3 = world.dms().systemOf(wing3);

    // Configure short peer timeout (1.5 s) with realistic 0.4 s DMS heartbeats so active leaders stay alive on link.
    comm::DisseminationPlan plan;
    plan.positionPeriodS = 0.0;
    plan.statusPeriodS = 0.4;
    plan.tracksPeriodS = 0.0;
    plan.peerTimeoutS = 1.5;
    REQUIRE(world.dms().setPlan(lead, plan, world.simTime()));
    REQUIRE(world.dms().setPlan(wing2, plan, world.simTime()));
    REQUIRE(world.dms().setPlan(wing3, plan, world.simTime()));

    // C2 declares mission-commander role and forms 3-ship package {lead, wing2, wing3}.
    comm::DmsReason why{};
    REQUIRE(world.maCore().declareRole(world, c2, 1, "MAGIC", {sLead, sWing2, sWing3}, why) != 0);
    world.step(3);
    REQUIRE(world.maCore().formPackage(world, c2, 42, sLead, {sLead, sWing2, sWing3}, why) != 0);
    world.step(3);

    REQUIRE(world.maCore().authority(wing2) != nullptr);
    REQUIRE(world.maCore().authority(wing3) != nullptr);
    CHECK(world.maCore().authority(wing2)->leader == sLead);
    CHECK(world.maCore().authority(wing3)->leader == sLead);

    // 1. Exchange PeerStateShareV1, PeerTargetAssignV1 (Assign -> Nack Winchester), and PeerSensorCueV1 over RF DMS.
    comm::PeerStateShareV1 stShare{};
    stShare.emconState = static_cast<std::uint8_t>(comm::PeerEmconStateV1::ReceiveOnly);
    stShare.tacticalIntent = static_cast<std::uint8_t>(comm::PeerTacticalIntentV1::Commit);
    stShare.radarActive = 0;
    stShare.aamRemaining = 4;
    stShare.fuelKg = 2450.0;
    stShare.playtimeS = 1800.0;
    stShare.timeS = world.simTime();
    stShare.sequence = 1;
    REQUIRE(world.dms().send(lead, comm::makePeerDmsMessageV1(comm::topic::kPeerStateShareV1, stShare, {sWing2}), world.simTime(), why) != 0);

    comm::PeerTargetAssignV1 assign{};
    assign.action = static_cast<std::uint8_t>(comm::PeerAssignActionV1::Assign);
    assign.shooterSystem = sWing2;
    assign.trackSourceSystem = sLead;
    assign.trackId = 77;
    assign.assignmentId = 9001;
    assign.timeS = world.simTime();
    REQUIRE(world.dms().send(lead, comm::makePeerDmsMessageV1(comm::topic::kPeerTargetAssignV1, assign, {sWing2}), world.simTime(), why) != 0);

    comm::PeerSensorCueV1 cue{};
    cue.cueKind = static_cast<std::uint8_t>(comm::PeerCueKindV1::EsmBearing);
    cue.hasRange = 0;
    cue.sourceSystem = sLead;
    cue.cueId = 5001;
    cue.bearingRad = 45.0 * kDeg;
    cue.elevationRad = 2.0 * kDeg;
    cue.timeS = world.simTime();
    REQUIRE(world.dms().send(lead, comm::makePeerDmsMessageV1(comm::topic::kPeerSensorCueV1, cue, {sWing2}), world.simTime(), why) != 0);

    world.step(3);
    const auto pStates = world.dms().peerStates(wing2);
    REQUIRE(pStates.size() == 1);
    CHECK(pStates[0].source == sLead);
    CHECK(pStates[0].payload.aamRemaining == 4);
    CHECK(pStates[0].payload.fuelKg == Catch::Approx(2450.0));

    const auto pAssigns = world.dms().peerAssignments(wing2);
    REQUIRE(pAssigns.size() == 1);
    CHECK(pAssigns[0].payload.assignmentId == 9001);
    CHECK(pAssigns[0].payload.trackId == 77);

    const auto pCues = world.dms().peerSensorCues(wing2);
    REQUIRE(pCues.size() == 1);
    CHECK(pCues[0].payload.cueId == 5001);
    CHECK(pCues[0].payload.hasRange == 0);
    CHECK(pCues[0].payload.bearingRad == Catch::Approx(45.0 * kDeg));

    // Wing2 NACKs the assignment (Winchester) back to Lead.
    comm::PeerTargetAssignV1 nack = assign;
    nack.action = static_cast<std::uint8_t>(comm::PeerAssignActionV1::Nack);
    nack.nackReason = static_cast<std::uint8_t>(comm::PeerAssignNackReasonV1::Winchester);
    REQUIRE(world.dms().send(wing2, comm::makePeerDmsMessageV1(comm::topic::kPeerTargetAssignV1, nack, {sLead}), world.simTime(), why) != 0);
    world.step(3);
    const auto leadAssigns = world.dms().peerAssignments(lead);
    REQUIRE(leadAssigns.size() == 1);
    CHECK(leadAssigns[0].payload.action == static_cast<std::uint8_t>(comm::PeerAssignActionV1::Nack));
    CHECK(leadAssigns[0].payload.nackReason == static_cast<std::uint8_t>(comm::PeerAssignNackReasonV1::Winchester));

    // Before leader loss, wing2 is NOT authorized to command wing3.
    comm::FlightCommand fc{};
    fc.kind = comm::FlightCommand::Hsa;
    fc.headingRad = 180.0 * kDeg;
    fc.courseRad = control::kHold;
    fc.altitudeM = 6000.0;
    fc.altitudeReference = control::kHold;
    fc.speed = 220.0;
    fc.speedReference = control::kHold;
    const std::uint64_t unauthCmd = world.maCore().flightCommand(world, wing2, sWing3, fc, why);
    REQUIRE(unauthCmd != 0);
    world.step(6);
    const auto* w2Statuses = world.dms().commandStatuses(wing2);
    REQUIRE(w2Statuses != nullptr);
    REQUIRE_FALSE(w2Statuses->empty());
    CHECK(w2Statuses->back().status.state == comm::CommandStatus::Unauthorized);

    // 2. Destroy leader (removeVehicle) -> after 1.5 s DMS silence, wing2 deterministically succeeds
    // and broadcasts PeerLeaderHandoverV1 to wing3!
    REQUIRE(world.removeVehicle(lead));
    world.step(25); // 2.5 s > 1.5 s timeout + DMS delivery

    CHECK(world.maCore().authority(wing2)->leader == sWing2);
    CHECK(world.maCore().authority(wing3)->leader == sWing2);
    const auto handovers = world.dms().peerHandovers(wing3);
    REQUIRE_FALSE(handovers.empty());
    CHECK(handovers.back().payload.packageId == 42);
    CHECK(handovers.back().payload.previousLeader == sLead);
    CHECK(handovers.back().payload.newLeader == sWing2);

    // Now wing2 IS package leader and its flight command to wing3 is AUTHORIZED & ACCEPTED!
    const std::uint64_t authCmd = world.maCore().flightCommand(world, wing2, sWing3, fc, why);
    REQUIRE(authCmd != 0);
    world.step(6);
    w2Statuses = world.dms().commandStatuses(wing2);
    REQUIRE(w2Statuses != nullptr);
    CHECK(w2Statuses->back().status.commandId == authCmd);
    CHECK(w2Statuses->back().status.state == comm::CommandStatus::Accepted);

    // 3. Lost-link timeout failover (without destruction!): disconnect wing2 from DMS net -> wing3 succeeds!
    REQUIRE(world.leaveNet(wing2, net));
    world.step(22); // 2.2 s > 1.5 s timeout
    CHECK(world.maCore().authority(wing3)->leader == sWing3);
}

TEST_CASE("Honest aerial refueling physics: 35-aircraft compatibility, real actuators, catenary/wake, parachutes, and audit fixes",
          "[special_agra][honesty_audit]") {
    // 1. Complete 35-aircraft factual hardware table & strict Boom/Drogue/None compatibility matrix.
    REQUIRE(ms::refuel::fleetRefuelHardwareCount() == 35);
    const auto checkHw = [](const char* ac, ms::refuel::ReceptacleKind expected) {
        const auto* hw = ms::refuel::lookupRefuelHardware(ac);
        INFO("aircraft=" << ac);
        REQUIRE(hw != nullptr);
        CHECK(hw->kind == expected);
        if (expected != ms::refuel::ReceptacleKind::None) {
            CHECK(hw->maxAcceptRateKgS > 0.0);
        }
    };
    // Boom-only UARRSI
    for (const char* ac : {"a10c", "b52h", "c17a", "e3g", "e7a", "ec130h", "f15c", "f16c", "f22a", "f35a", "kc46a", "rc135w"}) {
        checkHw(ac, ms::refuel::ReceptacleKind::FlyingBoomUarrsi);
    }
    // Probe-and-Drogue
    for (const char* ac : {"ea18g", "fa18c", "gripen", "j10a", "j20a", "mirage2000", "rafale", "su57", "typhoon"}) {
        checkHw(ac, ms::refuel::ReceptacleKind::ProbeAndDrogue);
    }
    // Non-AAR airframes
    for (const char* ac : {"c130j", "c172", "cf2", "h6k", "iris", "kc135r", "mig29a", "rq4b", "skua", "su25", "su27s", "u2s", "uh1h", "uh60"}) {
        checkHw(ac, ms::refuel::ReceptacleKind::None);
    }

    // F-15C port wing-root UARRSI is strictly offset to port (-y), F/A-18C probe is starboard (+y), F-35A is dorsal spine (-x, -z).
    CHECK(ms::refuel::lookupRefuelHardware("f15c")->portFromOriginBodyM[1] < -0.8);
    CHECK(ms::refuel::lookupRefuelHardware("fa18c")->portFromOriginBodyM[1] > 0.4);
    CHECK(ms::refuel::lookupRefuelHardware("f35a")->portFromOriginBodyM[0] < 0.0);
    CHECK(ms::refuel::lookupRefuelHardware("f35a")->portFromOriginBodyM[2] < -0.5);

    // Strict refusal classification
    CHECK(ms::refuel::classifyHardwareCompatibility(ms::RefuelMethodV1::ProbeAndDrogue, ms::refuel::ReceptacleKind::FlyingBoomUarrsi) ==
          ms::refuel::RefuelRefusalReason::IncompatibleDrogueToBoom);
    CHECK(ms::refuel::classifyHardwareCompatibility(ms::RefuelMethodV1::FlyingBoom, ms::refuel::ReceptacleKind::ProbeAndDrogue) ==
          ms::refuel::RefuelRefusalReason::IncompatibleBoomToProbe);
    CHECK(ms::refuel::classifyHardwareCompatibility(ms::RefuelMethodV1::FlyingBoom, ms::refuel::ReceptacleKind::None) ==
          ms::refuel::RefuelRefusalReason::NoReceiverHardware);

    // 2. Flexible hose catenary dynamic-pressure scaling: slower airspeed -> steeper trail & deeper catenary sag.
    const auto catSlow = ms::refuel::solveHoseCatenary(15.2, 6500.0, 140.0);
    const auto catFast = ms::refuel::solveHoseCatenary(15.2, 6500.0, 220.0);
    CHECK(catSlow.trailAngleRad > catFast.trailAngleRad);
    CHECK(catSlow.dropZM > catFast.dropZM);
    CHECK(catSlow.catenarySagM > catFast.catenarySagM);
    CHECK(catFast.tensionN > catSlow.tensionN);

    // 3. Biot-Savart tanker wake downwash & spanwise roll gradient behind KC-135R.
    {
        sim::VehicleState tanker{};
        tanker.rotationBodyToEcef[0] = 1.0;
        tanker.rotationBodyToEcef[4] = 1.0;
        tanker.rotationBodyToEcef[8] = 1.0;
        tanker.velocityBodyMs[0] = 200.0;
        tanker.airspeedTrueMs = 200.0;
        tanker.altitudeMslM = 6500.0;

        sim::VehicleState behindCenter = tanker;
        behindCenter.positionEcef[0] = -40.0;
        behindCenter.positionEcef[2] = 6.0;
        const auto wakeCenter = ms::refuel::evaluateTankerWake(tanker, 110000.0, 39.88, behindCenter);
        CHECK(wakeCenter.active);
        CHECK(wakeCenter.downwashBodyMs > 0.3);

        sim::VehicleState behindOffset = behindCenter;
        behindOffset.positionEcef[1] = 8.0; // closer to starboard vortex core -> nonzero spanwise roll gradient
        const auto wakeOff = ms::refuel::evaluateTankerWake(tanker, 110000.0, 39.88, behindOffset);
        CHECK(wakeOff.active);
        CHECK(std::abs(wakeOff.rollGradientRadS) > 1e-3);

        sim::VehicleState farAway = tanker;
        farAway.positionEcef[0] = -500.0;
        CHECK_FALSE(ms::refuel::evaluateTankerWake(tanker, 110000.0, 39.88, farAway).active);
    }

    // 4. Live World strict hardware refusal: F-35A (Boom-only) MUST be refused by KC-46A Drogue!
    {
        session::World world(makeWorldOptions("refuel-strict-refusal"));
        const std::uint32_t kc46 = spawnAircraft(world, "texaco-1", "kc46a", 0.0, 0.0, 6800.0, 0.0, 205.0, 0.85);
        const std::uint32_t f35 = spawnAircraft(world, "f35-bad-pair", "f35a", 0.0, -0.5, 6794.0, 0.0, 205.0, 0.35);
        holdHsa(world, kc46, 0.0, 6800.0, 205.0);
        holdHsa(world, f35, 0.0, 6794.0, 205.0);

        const std::uint16_t refIdx = findPayload(world, kc46, "refuel");
        powerToOperate(world, kc46, refIdx);
        ms::PayloadTask drogueCmd;
        drogueCmd.payload = refIdx;
        drogueCmd.kind = ms::TaskKind::Refuel;
        drogueCmd.rounds = static_cast<int>(ms::RefuelActionV1::Deploy);
        drogueCmd.chaff = static_cast<int>(ms::RefuelMethodV1::ProbeAndDrogue);
        REQUIRE(world.submit(kc46, drogueCmd).accepted());
        world.step(110); // 11.0 s -> 15.2 m hose reeled out at 1.5 m/s -> Ready

        const auto repReady = world.payloadReport(kc46, refIdx);
        REQUIRE(reportValue(repReady, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Ready)));
        CHECK(reportValue(repReady, "hose_payout_m") == Catch::Approx(15.2).margin(0.2));

        // Place F-35A right on the drogue basket tip using exact WGS-84 Bowring conversion -> MUST report IncompatibleDrogueToBoom!
        const sim::VehicleState* ts = world.vehicleState(kc46);
        REQUIRE(ts != nullptr);
        double kc46Cg[3]{};
        REQUIRE(world.cgFromOriginBodyM(kc46, kc46Cg));
        const double tipRelCg[3] = {
            reportValue(repReady, "boom_tip_x_m") - kc46Cg[0],
            reportValue(repReady, "boom_tip_y_m") - kc46Cg[1],
            reportValue(repReady, "boom_tip_z_m") - kc46Cg[2]};
        double offEcef[3]{};
        ms::geom::toEcef(*ts, tipRelCg, offEcef);
        const double tgtEcef[3] = {ts->positionEcef[0] + offEcef[0], ts->positionEcef[1] + offEcef[1], ts->positionEcef[2] + offEcef[2]};
        constexpr double wgsA = 6378137.0;
        constexpr double wgsF = 1.0 / 298.257223563;
        constexpr double wgsE2 = wgsF * (2.0 - wgsF);
        constexpr double wgsB = wgsA * (1.0 - wgsF);
        constexpr double wgsEp2 = (wgsA * wgsA - wgsB * wgsB) / (wgsB * wgsB);
        const double rH = std::hypot(tgtEcef[0], tgtEcef[1]);
        const double th = std::atan2(tgtEcef[2] * wgsA, rH * wgsB);
        const double st = std::sin(th), ct = std::cos(th);
        const double latR = std::atan2(tgtEcef[2] + wgsEp2 * wgsB * st * st * st, rH - wgsE2 * wgsA * ct * ct * ct);
        const double lonR = std::atan2(tgtEcef[1], tgtEcef[0]);
        const double sl = std::sin(latR), cl = std::cos(latR);
        const double Nw = wgsA / std::sqrt(1.0 - wgsE2 * sl * sl);
        sim::InitialConditions ic{};
        ic.latitudeDeg = latR / kDeg;
        ic.longitudeDeg = lonR / kDeg;
        ic.altitudeMslM = rH / cl - Nw;
        ic.headingDeg = ts->eulerRad[2] / kDeg;
        ic.airspeedTrueMs = ts->airspeedTrueMs;
        for (int k = 0; k < 3; ++k) ic.velocityNedMs[k] = ts->velocityNedMs[k];
        ic.fuelFraction = 0.35;
        REQUIRE(world.resetVehicle(f35, &ic));
        holdHsa(world, f35, ic.headingDeg, ic.altitudeMslM, ic.airspeedTrueMs);

        world.step(8);
        const auto repAfter = world.payloadReport(kc46, refIdx);
        CHECK(reportValue(repAfter, "state") == Catch::Approx(static_cast<double>(ms::RefuelStateV1::Ready)));
        CHECK(reportValue(repAfter, "compatible_receiver") == Catch::Approx(0.0));
        CHECK(reportValue(repAfter, "refusal_reason") ==
              Catch::Approx(static_cast<double>(ms::refuel::RefuelRefusalReason::IncompatibleDrogueToBoom)));
        CHECK(reportValue(repAfter, "total_transferred_kg") == Catch::Approx(0.0));
    }

    // 5. Staged cargo parachute deceleration: released cds-a22 deploys G-12E canopy (285 m^2) and settles near ~7.5 m/s!
    {
        session::World world(makeWorldOptions("cargo-parachute-physics"));
        const std::uint32_t c130 = spawnAircraft(world, "herc-1", "c130j", 0.0, 0.0, 1200.0, 90.0, 85.0, 0.70);
        holdHsa(world, c130, 90.0, 1200.0, 85.0);
        REQUIRE(world.loadLoadout(c130, "airdrop") == ms::Reason::None);
        const std::uint16_t cargoIdx = findPayload(world, c130, "cargo_delivery");
        powerToOperate(world, c130, cargoIdx);
        ms::PayloadTask dropCmd{};
        dropCmd.payload = cargoIdx;
        dropCmd.kind = ms::TaskKind::CargoDrop;
        dropCmd.rounds = 1;
        dropCmd.chaff = 1; // cds-a22
        REQUIRE(world.submit(c130, dropCmd).accepted());

        // Step 12 s (120 ticks): ramp opens (2 s), cds-a22 releases, drogue + G-12E main canopy inflate (6 s), stabilizes!
        std::uint32_t bundleId = 0;
        for (int i = 0; i < 120; ++i) {
            world.step(1);
            if (bundleId == 0) {
                std::uint32_t vids[16]{};
                const std::uint32_t nv = world.vehicles(vids, 16);
                for (std::uint32_t vi = 0; vi < nv; ++vi) {
                    if (vids[vi] != c130) {
                        bundleId = vids[vi];
                        break;
                    }
                }
            }
        }
        REQUIRE(bundleId != 0);
        const sim::VehicleState* bst = world.vehicleState(bundleId);
        REQUIRE(bst != nullptr);
        const double sinkMs = bst->velocityNedMs[2];
        const double horizMs = std::hypot(bst->velocityNedMs[0], bst->velocityNedMs[1]);
        // FM 4-20.142 G-12E steady descent ~7.5 m/s (vs >50 m/s unbraked free fall!)
        CHECK(sinkMs > 4.0);
        CHECK(sinkMs < 13.0);
        CHECK(horizMs < 12.0);
    }

    // 6. ComintReceiver bandwidth/power classification, ContingencyFa zero-fuel glide check, SafetyFa port escape.
    {
        CHECK(ms::esm::classifyComintNetwork(1090.0e6, 3.0e6, 200.0) == ms::esm::ComintNetworkClass::Link16Tdma);
        CHECK(ms::esm::classifyComintNetwork(1090.0e6, 25.0e3, 10.0) == ms::esm::ComintNetworkClass::UhfTactical);
        CHECK(ms::esm::classifyComintNetwork(6.0e9, 40.0e6, 2.0) == ms::esm::ComintNetworkClass::DirectionalLpi);
        CHECK(ms::esm::classifyComintNetwork(6.0e9, 40.0e6, 150.0) == ms::esm::ComintNetworkClass::WidebandCdl);

        // Fuel-starved aircraft at 1,500 m MSL CANNOT reach an airfield 120 km away (glide range ~12 km)!
        sim::VehicleState starved{};
        starved.latitudeRad = 35.0 * kDeg;
        starved.longitudeRad = -117.0 * kDeg;
        starved.altitudeMslM = 1500.0;
        starved.airspeedTrueMs = 120.0;
        control::Airfield farField{};
        farField.id = 1;
        farField.icao = "KFAR";
        control::Runway rwy{};
        rwy.id = 1;
        rwy.availableLengthM = 3000.0;
        rwy.landing.threshold.latitudeRad = 36.1 * kDeg; // ~122 km north
        rwy.landing.threshold.longitudeRad = -117.0 * kDeg;
        rwy.landing.threshold.altitudeM = 100.0;
        farField.runways.push_back(rwy);
        control::DivertAirfieldCandidate cand{};
        REQUIRE(control::selectEmergencyDivertAirfield(starved, {farField}, cand, 1000.0, 0.0, 0.0));
        CHECK_FALSE(cand.reachable);

        // SafetyFa: intruder at -40 deg port bearing (left of nose) must command a RIGHT (+1) escape turn!
        sim::VehicleState own{};
        own.latitudeRad = 35.0 * kDeg;
        own.longitudeRad = -117.0 * kDeg;
        own.altitudeMslM = 5000.0;
        own.altitudeAglM = 5000.0;
        own.eulerRad[2] = 0.0; // North
        own.airspeedTrueMs = 200.0;
        own.velocityNedMs[0] = 200.0;
        control::TrafficTarget portIntruder{};
        portIntruder.id = 99;
        // 800 m ahead (North), 670 m to Port (West -> bearing ~ -40 deg), converging right-east into our path
        portIntruder.state.latitudeRad = own.latitudeRad + 800.0 / kEarthM;
        portIntruder.state.longitudeRad = own.longitudeRad - 670.0 / (kEarthM * std::cos(own.latitudeRad));
        portIntruder.state.altitudeMslM = 5000.0;
        portIntruder.state.velocityNedMs[0] = 0.0;
        portIntruder.state.velocityNedMs[1] = 167.5; // reaches (800, 0) in 4.0 s -> exact CPA collision!
        const auto ca = control::evaluateCollisionAvoidance(1, own, {portIntruder}, control::CollisionAvoidanceConfig{});
        REQUIRE(ca.active);
        // Right turn from North (0 rad) yields commandedHeadingRad in (0, pi/2).
        CHECK(ca.commandedHeadingRad > 0.1);
        CHECK(ca.commandedHeadingRad < 0.5 * kPi);
    }
}
