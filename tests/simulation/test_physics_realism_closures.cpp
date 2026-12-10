#include "fsim/BuiltinEffects.h"
#include "fsim/Control.h"
#include "fsim/MissionSystems.h"
#include "foundation/core/Units.h"
#include "simulation/flight/PilotPhysiology.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/mission_systems/optical/OpticalSensor.h"
#include "simulation/runtime/world/World.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

namespace {

using namespace fsim;

session::WorldOptions makeOpts(const std::string& name, std::uint64_t seed = 4242) {
    session::WorldOptions opts;
    opts.name = name;
    opts.jsbsimRoot = std::filesystem::path(FSIM_TEST_JSBSIM_ROOT);
    opts.dt = 1.0 / 120.0;
    opts.frameSkip = 4; // 30 Hz world ticks
    opts.workers = 1;
    opts.seed = seed;
    opts.terrain = false;
    opts.publish = false;
    return opts;
}

int findPayload(const session::World& w, std::uint32_t v, ms::Family fam) {
    const auto* host = w.missionSystems(v);
    if (!host) return -1;
    for (const auto& p : host->payloads()) {
        if (p.family == fam) return static_cast<int>(p.index);
    }
    return -1;
}

int findLaserOpticalPayload(const session::World& w, std::uint32_t v) {
    const auto* host = w.missionSystems(v);
    if (!host) return -1;
    for (const auto& p : host->payloads()) {
        if (p.family != ms::Family::PassiveOptical) continue;
        for (const auto& kv : w.payloadReport(v, p.index)) {
            if (kv.name && std::string(kv.name) == "laser_capable" && kv.value > 0.5) {
                return static_cast<int>(p.index);
            }
        }
    }
    return -1;
}

int findStoreIndex(const session::World& w, std::uint32_t v, const std::string& storeId) {
    for (const auto& s : w.stores(v)) {
        if (s.store && std::string(s.store) == storeId && s.status == ms::StoreStatus::Loaded) {
            return static_cast<int>(s.index);
        }
    }
    return -1;
}

double reportValue(const std::vector<ms::PayloadValue>& rep, const char* key) {
    for (const auto& kv : rep) {
        if (kv.name && std::string(kv.name) == key) return kv.value;
    }
    return -1.0;
}

void setOperate(session::World& w, std::uint32_t v, std::uint16_t payload, ms::PayloadState target) {
    ms::StateCommand cmd;
    cmd.payload = payload;
    cmd.state = target;
    w.submit(v, cmd);
}

void holdLevel(session::World& w, std::uint32_t v, double headingDeg, double speedMs) {
    control::VelocityCommand vc{};
    vc.headingRad = headingDeg * units::kDegreesToRadians;
    vc.airspeedMs = speedMs;
    vc.verticalSpeedMs = 0.0;
    REQUIRE(w.command(v, control::Command{vc}));
}

void fireStore(session::World& w, std::uint32_t v, std::uint16_t payload, std::uint16_t storeIdx,
               std::uint32_t targetId) {
    ms::StrikeCommand sc;
    sc.payload = payload;
    sc.stores = {storeIdx};
    sc.target = targetId;
    sc.consent = true;
    const auto res = w.submit(v, sc);
    REQUIRE(res.status == control::CommandStatus::Accepted);
}

struct DummyFlightModel final : sim::FlightModel {
    bool load(const sim::AircraftSpec&, const sim::InitialConditions&) override { return true; }
    bool reset(const sim::InitialConditions&) override { return true; }
    void step(const sim::ControlInputs&) override {}
    void state(sim::VehicleState& out) const override { out = {}; }
    sim::PropertyHandle property(std::string_view) override { return {}; }
    std::vector<std::pair<std::string, double>> properties(std::string_view) const override { return {}; }
    double dt() const noexcept override { return 1.0 / 120.0; }
    bool loaded() const noexcept override { return true; }
};

} // namespace

TEST_CASE("GBU-12 LGB requires live OpticalSensor laser spot: supports buddy lasing, enforces PRF code & cloud extinction",
          "[physics][lgb][laser]") {
    auto runLgbScenario = [](bool enableBuddyLaser, double buddyPrfCode, double cloudCover,
                             bool& sawDesignating, double& reportedPrf, bool& sawTracking,
                             bool& bombDetonated, double& finalSamHull) {
        sawDesignating = false;
        reportedPrf = 0.0;
        sawTracking = false;
        bombDetonated = false;
        finalSamHull = 1.0;

        session::World w(makeOpts("lgb-laser-chain"));
        if (cloudCover > 0.0) {
            sim::EnvironmentState env = w.environment();
            env.cloudCover = cloudCover;
            env.cloudBaseM = 1500.0; // dense 1500..3000 m overcast deck between aircraft/bomb and ground SAM
            w.setEnvironment(env);
        }

        // Ground SAM target at 36.0 N, 122.0 E
        session::VehicleSpec samSpec;
        samSpec.type = "surface:sam_patriot";
        samSpec.name = "red-patriot-1";
        samSpec.initial.latitudeDeg = 36.0;
        samSpec.initial.longitudeDeg = 122.0;
        const std::uint32_t samId = w.createVehicle(samSpec);
        REQUIRE(samId != 0u);

        // Bomber/Striker F-16C (drops GBU-12, NO own laser designator active)
        session::VehicleSpec f16Spec;
        f16Spec.type = "jsbsim:f16c";
        f16Spec.name = "blue-dropper-1";
        f16Spec.initial.latitudeDeg = 36.050; // ~5.55 km north
        f16Spec.initial.longitudeDeg = 122.0;
        f16Spec.initial.altitudeMslM = 4600.0;
        f16Spec.initial.headingDeg = 180.0;
        f16Spec.initial.airspeedTrueMs = 250.0;
        const std::uint32_t dropperId = w.createVehicle(f16Spec);
        REQUIRE(dropperId != 0u);
        holdLevel(w, dropperId, 180.0, 250.0);

        const int sta = findPayload(w, dropperId, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(dropperId, static_cast<std::uint16_t>(sta), 3, "gbu-12", 1) == ms::Reason::None);
        setOperate(w, dropperId, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

        // Optional Buddy-Lasing wingman: F-35A with operating AN/AAQ-40 EOTS laser target designator
        std::uint32_t buddyId = 0;
        int eotsIdx = -1;
        if (enableBuddyLaser) {
            session::VehicleSpec f35Spec;
            f35Spec.type = "jsbsim:f35a";
            f35Spec.name = "blue-buddy-f35";
            f35Spec.initial.latitudeDeg = 36.065; // ~7.2 km north, looking down-forward at SAM inside EOTS FOR
            f35Spec.initial.longitudeDeg = 122.012;
            f35Spec.initial.altitudeMslM = 4200.0;
            f35Spec.initial.headingDeg = 188.0;
            f35Spec.initial.airspeedTrueMs = 210.0;
            buddyId = w.createVehicle(f35Spec);
            REQUIRE(buddyId != 0u);
            holdLevel(w, buddyId, 188.0, 210.0);

            eotsIdx = findLaserOpticalPayload(w, buddyId);
            REQUIRE(eotsIdx >= 0);
            setOperate(w, buddyId, static_cast<std::uint16_t>(eotsIdx), ms::PayloadState::Operate);
            // Step until EOTS warms up into Operate, then search & lock onto the SAM's thermal signature.
            for (int k = 0; k < 200; ++k) {
                w.step();
                const auto* host = w.missionSystems(buddyId);
                if (host && host->payloads()[static_cast<std::size_t>(eotsIdx)].state == ms::PayloadState::Operate) break;
            }
            ms::PayloadTask searchTask;
            searchTask.payload = static_cast<std::uint16_t>(eotsIdx);
            searchTask.kind = ms::TaskKind::Search;
            searchTask.azimuthCentreRad = 0.0;
            searchTask.elevationCentreRad = -25.0 * units::kDegreesToRadians;
            searchTask.azimuthHalfWidthRad = 60.0 * units::kDegreesToRadians;
            searchTask.elevationHalfWidthRad = 55.0 * units::kDegreesToRadians;
            w.submit(buddyId, searchTask);

            std::uint64_t samContactId = 0;
            for (int k = 0; k < 45; ++k) {
                w.step();
                for (const auto& c : w.missionSystems(buddyId)->contacts(static_cast<std::uint16_t>(eotsIdx))) {
                    if (c.truth == samId) {
                        samContactId = c.id;
                        break;
                    }
                }
                if (samContactId != 0) break;
            }
            if (samContactId != 0) {
                ms::PayloadTask trackTask;
                trackTask.payload = static_cast<std::uint16_t>(eotsIdx);
                trackTask.kind = ms::TaskKind::Track;
                trackTask.contact = samContactId;
                trackTask.frequencyHz = buddyPrfCode; // STANAG 3733 laser PRF code
                REQUIRE(w.submit(buddyId, trackTask).status == control::CommandStatus::Accepted);
            }
        }

        for (int i = 0; i < 6; ++i) w.step();
        const int gbuIdx = findStoreIndex(w, dropperId, "gbu-12");
        REQUIRE(gbuIdx >= 0);
        fireStore(w, dropperId, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(gbuIdx), samId);

        for (int step = 0; step < 1200; ++step) {
            w.step();
            if (enableBuddyLaser && eotsIdx >= 0) {
                const auto rep = w.payloadReport(buddyId, static_cast<std::uint16_t>(eotsIdx));
                if (reportValue(rep, "laser_designating") > 0.5) {
                    sawDesignating = true;
                    reportedPrf = reportValue(rep, "laser_prf_code");
                }
            }
            for (const auto& wr : w.weapons()) {
                if (wr.store == "gbu-12") {
                    if (wr.tracking) sawTracking = true;
                    if (wr.end == ms::WeaponEnd::Detonated) bombDetonated = true;
                }
            }
            const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(w.model(samId));
            if (surf) finalSamHull = surf->damageState().hullIntegrity;
            if (bombDetonated) break;
        }
    };

    // 1A: Negative control — no laser designator operating -> GBU-12 must NOT track.
    {
        bool desig = false, trk = false, det = false;
        double prf = 0.0, hull = 1.0;
        runLgbScenario(false, 1688.0, 0.0, desig, prf, trk, det, hull);
        CHECK_FALSE(desig);
        CHECK_FALSE(trk);
    }

    // 1B: Positive Buddy-Lasing — F-35A EOTS lases SAM on PRF 1688 while F-16C drops GBU-12 -> acquires & destroys SAM.
    {
        bool desig = false, trk = false, det = false;
        double prf = 0.0, hull = 1.0;
        runLgbScenario(true, 1688.0, 0.0, desig, prf, trk, det, hull);
        CHECK(desig);
        CHECK(prf == Catch::Approx(1688.0));
        CHECK(trk);
        CHECK(det);
        CHECK(hull < 0.5);
    }

    // 1C: PRF code mismatch negative control — F-35A lases on 1611 while GBU-12 expects 1688 -> bomb must NOT track!
    {
        bool desig = false, trk = false, det = false;
        double prf = 0.0, hull = 1.0;
        runLgbScenario(true, 1611.0, 0.0, desig, prf, trk, det, hull);
        CHECK(desig);
        CHECK(prf == Catch::Approx(1611.0));
        CHECK_FALSE(trk);
    }

    // 1D: Heavy overcast cloud deck between designator/bomb and target -> laser blocked by cloud extinction!
    {
        bool desig = false, trk = false, det = false;
        double prf = 0.0, hull = 1.0;
        runLgbScenario(true, 1688.0, 0.95, desig, prf, trk, det, hull);
        CHECK_FALSE(trk);
    }
}

TEST_CASE("Cloud-layer and precipitation optical extinction attenuates infrared missile seekers",
          "[physics][ir][cloud]") {
    sim::EnvironmentState clearEnv{};
    clearEnv.cloudCover = 0.0;
    clearEnv.precipitation = 0.0;
    CHECK(ms::optical::weatherOpticalTransmittance(8000.0, 4500.0, 1000.0, clearEnv) == Catch::Approx(1.0));

    sim::EnvironmentState overcastEnv{};
    overcastEnv.cloudCover = 0.95;
    overcastEnv.cloudBaseM = 2000.0; // cloud slab 2000..3500 m
    overcastEnv.precipitation = 0.4;
    const double acrossCloud = ms::optical::weatherOpticalTransmittance(6000.0, 4500.0, 1000.0, overcastEnv);
    const double aboveCloud = ms::optical::weatherOpticalTransmittance(6000.0, 5000.0, 5000.0, overcastEnv);
    CHECK(acrossCloud < 0.005); // dense liquid-water cloud strongly blocks MWIR
    CHECK(aboveCloud == Catch::Approx(1.0));

    // Live World end-to-end on-rail AIM-9X IR seeker tone test across cloud deck vs clear sky.
    auto checkOnRailTone = [](double cloudCover) -> std::uint32_t {
        session::World w(makeOpts("ir-cloud-tone"));
        sim::EnvironmentState env = w.environment();
        env.cloudCover = cloudCover;
        env.cloudBaseM = 2000.0;
        w.setEnvironment(env);

        session::VehicleSpec shooterSpec;
        shooterSpec.type = "jsbsim:f16c";
        shooterSpec.name = "blue-shooter";
        shooterSpec.initial.latitudeDeg = 36.0;
        shooterSpec.initial.longitudeDeg = 122.0;
        shooterSpec.initial.altitudeMslM = 4000.0;
        shooterSpec.initial.headingDeg = 0.0;
        shooterSpec.initial.pitchDeg = -28.0; // nose pointed down toward target below cloud layer
        shooterSpec.initial.airspeedTrueMs = 240.0;
        const std::uint32_t shooter = w.createVehicle(shooterSpec);
        REQUIRE(shooter != 0u);

        session::VehicleSpec targetSpec;
        targetSpec.type = "jsbsim:f16c";
        targetSpec.name = "red-target";
        targetSpec.initial.latitudeDeg = 36.040; // ~4.4 km north, ~2.8 km below -> slant ~5.2 km across cloud slab
        targetSpec.initial.longitudeDeg = 122.0;
        targetSpec.initial.altitudeMslM = 1200.0;
        targetSpec.initial.headingDeg = 0.0;
        targetSpec.initial.airspeedTrueMs = 260.0;
        const std::uint32_t target = w.createVehicle(targetSpec);
        REQUIRE(target != 0u);
        holdLevel(w, target, 0.0, 260.0);

        const int sta = findPayload(w, shooter, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(shooter, static_cast<std::uint16_t>(sta), 1, "aim-9x", 1) == ms::Reason::None);
        setOperate(w, shooter, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

        const int aim9 = findStoreIndex(w, shooter, "aim-9x");
        REQUIRE(aim9 >= 0);
        std::uint32_t tone = 0;
        for (int k = 0; k < 20; ++k) {
            w.step();
            tone = w.seekerTarget(shooter, "aim-9x");
            if (tone != 0) break;
        }
        return tone;
    };

    CHECK(checkOnRailTone(0.0) != 0u);  // Clear sky: strong IR tone at 5.2 km
    CHECK(checkOnRailTone(0.95) == 0u); // Dense overcast cloud slab between shooter & target: IR tone blocked
}

TEST_CASE("Physiological pilot G-LOC model reproduces Stoll tolerance curve, recovery, and unmanned UAV immunity",
          "[physics][pilot][gloc]") {
    // 1. Unit physiological tolerance verification
    sim::PilotPhysiology pilot;
    pilot.configure(true, true, 12345);

    // Normal 5.5 G sustained turn for 20 s: fresh G-suit + AGSM must NOT trigger blackout or G-LOC
    for (int i = 0; i < 2400; ++i) pilot.step(5.5, 1.0 / 120.0);
    CHECK_FALSE(pilot.state().gloc);
    CHECK_FALSE(pilot.state().blackout);
    CHECK(pilot.state().controlAuthority == Catch::Approx(1.0));

    // Recover stamina back to 1.0 at 1 G
    for (int i = 0; i < 3600; ++i) pilot.step(1.0, 1.0 / 120.0);
    CHECK(pilot.state().stamina > 0.99);

    // Sustained 9.5 G pull: must progress greyout -> blackout -> G-LOC within Stoll envelope (4..15 s)
    bool sawGreyout = false;
    bool sawBlackout = false;
    double glocTimeS = -1.0;
    for (int i = 0; i < 2400; ++i) {
        pilot.step(9.5, 1.0 / 120.0);
        if (pilot.state().greyout) sawGreyout = true;
        if (pilot.state().blackout) sawBlackout = true;
        if (pilot.state().gloc && glocTimeS < 0.0) {
            glocTimeS = static_cast<double>(i + 1) / 120.0;
            break;
        }
    }
    CHECK(sawGreyout);
    CHECK(sawBlackout);
    CHECK(pilot.state().gloc);
    CHECK(glocTimeS >= 3.5);
    CHECK(glocTimeS <= 15.0);
    CHECK(pilot.state().controlAuthority == Catch::Approx(0.0));
    CHECK(pilot.state().glocEvents == 1u);

    // Unloading to 1.0 G keeps pilot incapacitated for ~10-13 s, then smoothly recovers authority
    for (int i = 0; i < 600; ++i) pilot.step(1.0, 1.0 / 120.0); // 5 s at 1 G -> still unconscious
    CHECK(pilot.state().gloc);
    CHECK(pilot.state().controlAuthority == Catch::Approx(0.0));
    for (int i = 0; i < 1800; ++i) pilot.step(1.0, 1.0 / 120.0); // +15 s -> awake and recovered
    CHECK_FALSE(pilot.state().gloc);
    CHECK(pilot.state().controlAuthority > 0.95);

    // Sustained negative -4.2 G push triggers redout
    bool sawRedout = false;
    for (int i = 0; i < 400; ++i) {
        pilot.step(-4.2, 1.0 / 120.0);
        if (pilot.state().redout) sawRedout = true;
    }
    CHECK(sawRedout);

    // 2. Live World integration: manned F-16C vs unmanned RQ-4B + live G-LOC stick release
    session::World w(makeOpts("pilot-gloc-live"));
    session::VehicleSpec f16Spec;
    f16Spec.type = "jsbsim:f16c";
    f16Spec.name = "blue-f16";
    f16Spec.initial.latitudeDeg = 37.5;
    f16Spec.initial.longitudeDeg = -122.3;
    f16Spec.initial.altitudeMslM = 2000.0;
    f16Spec.initial.headingDeg = 90.0;
    f16Spec.initial.rollDeg = 82.0; // high-speed banked turn so airspeed sustains >8.5 G
    f16Spec.initial.airspeedTrueMs = 420.0;
    const std::uint32_t f16 = w.createVehicle(f16Spec);
    REQUIRE(f16 != 0u);
    CHECK(w.pilotPhysiology(f16).manned);

    session::VehicleSpec uavSpec;
    uavSpec.type = "jsbsim:rq4b";
    uavSpec.name = "blue-uav";
    uavSpec.initial.latitudeDeg = 37.6;
    uavSpec.initial.longitudeDeg = -122.3;
    uavSpec.initial.altitudeMslM = 12000.0;
    uavSpec.initial.headingDeg = 90.0;
    uavSpec.initial.airspeedTrueMs = 160.0;
    const std::uint32_t uav = w.createVehicle(uavSpec);
    REQUIRE(uav != 0u);
    CHECK_FALSE(w.pilotPhysiology(uav).manned);

    // Command maximum sustained high-G pull on F-16C via actuator full aft stick + full AB throttle
    control::ActuatorCommand maxPull{};
    maxPull.elevator = -1.0;
    maxPull.aileron = 0.0;
    maxPull.rudder = 0.0;
    maxPull.throttle = 1.0;
    REQUIRE(w.command(f16, control::Command{maxPull}));

    bool enteredLiveGloc = false;
    double gDuringPull = 1.0;
    double gAfterGloc = 99.0;
    for (int step = 0; step < 600; ++step) { // up to 20 s
        w.step();
        const auto* st = w.vehicleState(f16);
        REQUIRE(st != nullptr);
        const auto pState = w.pilotPhysiology(f16);
        if (!enteredLiveGloc) {
            gDuringPull = std::max(gDuringPull, st->loadFactor);
            if (pState.gloc) {
                enteredLiveGloc = true;
            }
        } else {
            // Once unconscious, limp stick must naturally unload the aircraft from peak G
            gAfterGloc = std::min(gAfterGloc, st->loadFactor);
            if (gAfterGloc < 4.0) break;
        }
    }
    CHECK(gDuringPull > 7.5);
    CHECK(enteredLiveGloc);
    CHECK(gAfterGloc < 4.0);
}

TEST_CASE("Altitude-layered WindShearProfile and MIL-F-8785C DrydenTurbulence conserve physical laws and determinism",
          "[physics][atmosphere][dryden]") {
    DummyFlightModel dummy;
    sim::EnvironmentState env{};

    // 1. WindShearProfile: boundary-layer log shear, hemisphere Ekman veering, and 10.5 km jet stream core
    auto shear = effects::createBuiltinEffect("wind_shear", {
        {"surface_wind_ms", 8.0},
        {"surface_from_deg", 220.0},
        {"ekman_veer_deg", 30.0},
        {"jet_altitude_m", 10500.0},
        {"jet_half_width_m", 2500.0},
        {"jet_speed_ms", 50.0},
        {"jet_from_deg", 270.0},
    });
    REQUIRE(shear != nullptr);

    auto evalShear = [&](double latDeg, double altMsl, double altAgl) {
        sim::VehicleState st{};
        st.latitudeRad = latDeg * units::kDegreesToRadians;
        st.altitudeMslM = altMsl;
        st.altitudeAglM = altAgl;
        effects::SensedState sensed{st};
        Rng rng(1);
        effects::EffectContext ctx(1, st, sensed, dummy, env, rng, 1.0 / 120.0, 0.0);
        shear->apply(ctx);
        return std::pair<double, double>{ctx.windNed()[0], ctx.windNed()[1]};
    };

    const auto [n2, e2] = evalShear(37.0, 2.0, 2.0);
    const auto [n500N, e500N] = evalShear(37.0, 500.0, 500.0);
    const auto [n500S, e500S] = evalShear(-37.0, 500.0, 500.0);
    const auto [nJet, eJet] = evalShear(37.0, 10500.0, 10500.0);
    const auto [nStrat, eStrat] = evalShear(37.0, 20000.0, 20000.0);

    // Log profile strengthens wind from 2 m to 500 m AGL
    CHECK(std::hypot(n500N, e500N) > std::hypot(n2, e2) * 1.4);
    // Ekman veer turns opposite directions in Northern vs Southern hemisphere
    const double dirN = std::atan2(e500N, n500N);
    const double dirS = std::atan2(e500S, n500S);
    CHECK(std::abs(dirN - dirS) > 0.35);
    // Westerly jet core at 10.5 km blows strongly eastward (+East) and weakens in stratosphere
    CHECK(eJet > 45.0);
    CHECK(std::hypot(nStrat, eStrat) < std::hypot(nJet, eJet) * 0.45);

    // 2. MIL-F-8785C DrydenTurbulence: exact stationary variance & colored spectrum autocorrelation
    auto dryden = effects::createBuiltinEffect("dryden_turbulence", {
        {"wind_20ft_ms", 15.4}, // Moderate turbulence (30 kt W20)
        {"scale_multiplier", 1.0},
    });
    REQUIRE(dryden != nullptr);

    sim::VehicleState cruise{};
    cruise.altitudeMslM = 1500.0;
    cruise.altitudeAglM = 1500.0;
    cruise.airspeedTrueMs = 200.0;
    cruise.eulerRad[2] = 0.0; // heading North -> u_g == wN, v_g == wE, w_g == wD
    effects::SensedState sensed{cruise};
    Rng rng(987654);

    constexpr int kN = 24000; // 200 s at 120 Hz
    std::vector<double> uSamples, vSamples, wSamples;
    uSamples.reserve(kN);
    vSamples.reserve(kN);
    wSamples.reserve(kN);
    for (int i = 0; i < kN; ++i) {
        effects::EffectContext ctx(1, cruise, sensed, dummy, env, rng, 1.0 / 120.0, i / 120.0);
        dryden->apply(ctx);
        uSamples.push_back(ctx.windNed()[0]);
        vSamples.push_back(ctx.windNed()[1]);
        wSamples.push_back(ctx.windNed()[2]);
    }
    auto stats = [](const std::vector<double>& xs) {
        double mean = 0.0;
        for (double x : xs) mean += x;
        mean /= static_cast<double>(xs.size());
        double var = 0.0, cov1 = 0.0;
        for (std::size_t i = 0; i < xs.size(); ++i) {
            const double d = xs[i] - mean;
            var += d * d;
            if (i + 1 < xs.size()) cov1 += d * (xs[i + 1] - mean);
        }
        var /= static_cast<double>(xs.size());
        cov1 /= static_cast<double>(xs.size() - 1);
        return std::pair<double, double>{std::sqrt(var), cov1 / std::max(var, 1e-12)};
    };
    const double expectedSigma = 0.18 * 15.4; // 2.772 m/s moderate high-alt isotropic sigma
    const auto [sigU, rhoU] = stats(uSamples);
    const auto [sigV, rhoV] = stats(vSamples);
    const auto [sigW, rhoW] = stats(wSamples);

    CHECK(sigU == Catch::Approx(expectedSigma).margin(0.35));
    CHECK(sigV == Catch::Approx(expectedSigma).margin(0.35));
    CHECK(sigW == Catch::Approx(expectedSigma).margin(0.35));
    // Colored continuous Dryden spectrum must exhibit strong positive temporal correlation at 120 Hz
    CHECK(rhoU > 0.98);
    CHECK(rhoV > 0.98);
    CHECK(rhoW > 0.98);

    // 3. Bit-exact determinism through live World::addEffect(...)
    auto runLiveWindWorld = [&]() {
        session::World w(makeOpts("dryden-shear-live", 7777));
        session::VehicleSpec f16Spec;
        f16Spec.type = "jsbsim:f16c";
        f16Spec.name = "blue-1";
        f16Spec.initial.latitudeDeg = 37.5;
        f16Spec.initial.longitudeDeg = -122.3;
        f16Spec.initial.altitudeMslM = 10000.0;
        f16Spec.initial.headingDeg = 90.0;
        f16Spec.initial.airspeedTrueMs = 250.0;
        const std::uint32_t v = w.createVehicle(f16Spec);
        REQUIRE(v != 0u);
        REQUIRE(w.addEffect(v, effects::createBuiltinEffect("wind_shear", {{"jet_speed_ms", 40.0}})));
        REQUIRE(w.addEffect(v, effects::createBuiltinEffect("dryden_turbulence", {{"wind_20ft_ms", 15.4}})));
        holdLevel(w, v, 90.0, 250.0);
        for (int k = 0; k < 300; ++k) w.step();
        return *w.vehicleState(v);
    };
    const auto s1 = runLiveWindWorld();
    const auto s2 = runLiveWindWorld();
    CHECK(s1.positionEcef[0] == s2.positionEcef[0]);
    CHECK(s1.positionEcef[1] == s2.positionEcef[1]);
    CHECK(s1.positionEcef[2] == s2.positionEcef[2]);
    // Strong westerly jet stream tailwind boosts groundspeed noticeably above 250 m/s TAS!
    CHECK(std::hypot(s1.velocityNedMs[0], s1.velocityNedMs[1]) > 275.0);
}

TEST_CASE("Astronomical solar glare blinds MWIR optical/IR sensors into the Sun while sparing UV and clouds",
          "[physics][optical][solar_glare]") {
    // UTC 2026-06-21 12:00:00Z (summer solstice noon over Greenwich -> subsolar lat ~ +23.44 deg, lon = 0 deg)
    constexpr double kNoonUtc = 1782043200.0;
    double sunDir[3] = {};
    REQUIRE(ms::optical::sunDirectionEcef(kNoonUtc, sunDir));
    const double normSun = std::sqrt(sunDir[0] * sunDir[0] + sunDir[1] * sunDir[1] + sunDir[2] * sunDir[2]);
    CHECK(normSun == Catch::Approx(1.0).margin(1e-9));
    CHECK(sunDir[0] > 0.85); // noon over lon=0
    CHECK(sunDir[2] > 0.35); // northern summer declination (+23.44 deg)

    sim::EnvironmentState env{};
    env.epochUtcSeconds = kNoonUtc;
    env.cloudCover = 0.0;
    env.cloudBaseM = 2000.0;

    // Sensor positioned directly below subsolar point (high solar elevation)
    const double upDay[3] = {sunDir[0], sunDir[1], sunDir[2]};
    const double upNight[3] = {-sunDir[0], -sunDir[1], -sunDir[2]};

    // 1. Default epoch == 0 -> exact 1.0 (zero regression on legacy tests)
    sim::EnvironmentState envZero = env;
    envZero.epochUtcSeconds = 0.0;
    CHECK(ms::optical::solarGlareNoiseFactor(sunDir, upDay, 5000.0, 3.0, 5.0, envZero, 0.0) == 1.0);

    // 2. Solar-blind UV (0.25-0.28 um) -> exact 1.0 even staring straight at Sun
    CHECK(ms::optical::solarGlareNoiseFactor(sunDir, upDay, 5000.0, 0.25, 0.28, env, 0.0) == 1.0);

    // 3. Nighttime (Sun below horizon) -> exact 1.0
    CHECK(ms::optical::solarGlareNoiseFactor(sunDir, upNight, 5000.0, 3.0, 5.0, env, 0.0) == 1.0);

    // 4. Off-axis >= 20 deg -> exact 1.0
    const double losOff[3] = {0.0, 1.0, 0.0}; // ~90 deg off Sun
    CHECK(ms::optical::solarGlareNoiseFactor(losOff, upDay, 5000.0, 3.0, 5.0, env, 0.0) == 1.0);

    // 5. Looking straight into the daytime Sun in MWIR (3-5 um) -> massive glare (> 5000x NEI)
    const double mwirDirect = ms::optical::solarGlareNoiseFactor(sunDir, upDay, 5000.0, 3.0, 5.0, env, 0.0);
    const double lwirDirect = ms::optical::solarGlareNoiseFactor(sunDir, upDay, 5000.0, 8.0, 12.0, env, 0.0);
    CHECK(mwirDirect > 5000.0);
    CHECK(lwirDirect > 500.0);
    CHECK(mwirDirect > lwirDirect * 4.0); // Planck 5778 K peaks far stronger in MWIR than LWIR

    // 6. Overcast clouds shield sensors BELOW cloud deck while sensors ABOVE cloud top still suffer full solar glare
    sim::EnvironmentState overcast = env;
    overcast.cloudCover = 1.0;
    overcast.cloudBaseM = 2000.0; // cloud top at 3500 m
    const double belowClouds = ms::optical::solarGlareNoiseFactor(sunDir, upDay, 1200.0, 3.0, 5.0, overcast, 0.0);
    const double aboveClouds = ms::optical::solarGlareNoiseFactor(sunDir, upDay, 5000.0, 3.0, 5.0, overcast, 0.0);
    CHECK(belowClouds < 2.0);
    CHECK(aboveClouds == Catch::Approx(mwirDirect).margin(1e-6));
}
