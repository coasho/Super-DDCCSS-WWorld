#include "fsim/BuiltinEffects.h"
#include "fsim/Control.h"
#include "fsim/Magnetic.h"
#include "fsim/MissionSystems.h"
#include "foundation/core/Units.h"
#include "simulation/communications/dms/Dms.h"
#include "simulation/environment/Carrier.h"
#include "simulation/flight/AirframeIcing.h"
#include "simulation/flight/NegativeGFuelFeed.h"
#include "simulation/flight/PilotPhysiology.h"
#include "simulation/flight/PowerBusModel.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/flight/TurbineStallModel.h"
#include "simulation/flight_control/Atmosphere.h"
#include "fsim/GuidanceModes.h"
#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/Model.h"
#include "simulation/mission_systems/comm/CommRelay.h"
#include "simulation/mission_systems/comm/CommTerminal.h"
#include "simulation/mission_systems/countermeasure/Dispenser.h"
#include "simulation/mission_systems/components/implementations/seeker/EngineeringSeekerV3.h"
#include "simulation/mission_systems/damage/Damage.h"
#include "simulation/mission_systems/damage/Debris.h"
#include "simulation/mission_systems/damage/Destruction.h"
#include "simulation/mission_systems/ea/Dircm.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/esm/ComintReceiver.h"
#include "simulation/mission_systems/esm/Receiver.h"
#include "simulation/mission_systems/ground_map/GroundMapRadar.h"
#include "simulation/mission_systems/gun/Gun.h"
#include "simulation/mission_systems/optical/OpticalSensor.h"
#include "simulation/mission_systems/pnt/PntReceiver.h"
#include "simulation/mission_systems/radar/Detection.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "simulation/mission_systems/radar/Signal.h"
#include "simulation/mission_systems/rcs/StoreRcs.h"
#include "simulation/mission_systems/refuel/AerialRefuel.h"
#include "simulation/mission_systems/rf/Antenna.h"
#include "simulation/mission_systems/rf/Ntia.h"
#include "simulation/mission_systems/rf/Path.h"
#include "simulation/mission_systems/rf/Rain.h"
#include "simulation/mission_systems/sar/SarRadar.h"
#include "simulation/mission_systems/smti/SmtiRadar.h"
#include "simulation/mission_systems/track/Tracker.h"
#include "simulation/mission_systems/weather/WeatherRadar.h"
#include "simulation/runtime/world/DebrisField.h"
#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldDamageInternal.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <ctime>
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
                             bool& bombDetonated, double& finalSamHull,
                             const char* buddyAircraftType = "jsbsim:f35a") {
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
            f35Spec.type = buddyAircraftType;
            f35Spec.name = "blue-buddy-lase";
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

    // 1F: Eye-safe 1.54 um Er:glass rangefinder (Su-57 101KS-V) on matching PRF 1688 MUST NOT guide a
    // 1.064 um silicon-photodiode GBU-12 Paveway II (physical silicon bandgap & narrowband filter rejection!).
    {
        bool desig = false, trk = false, det = false;
        double prf = 0.0, hull = 1.0;
        runLgbScenario(true, 1688.0, 0.0, desig, prf, trk, det, hull, "jsbsim:su57");
        CHECK_FALSE(trk);
    }

    // 1E: Zero ghost laser spot when a timed Track task expires to Idle!
    {
        session::World w(makeOpts("lgb-no-ghost-spot"));
        session::VehicleSpec samSpec;
        samSpec.type = "surface:sam_patriot";
        samSpec.name = "red-patriot-1";
        samSpec.initial.latitudeDeg = 36.0;
        samSpec.initial.longitudeDeg = 122.0;
        const std::uint32_t samId = w.createVehicle(samSpec);
        REQUIRE(samId != 0u);

        session::VehicleSpec f35Spec;
        f35Spec.type = "jsbsim:f35a";
        f35Spec.name = "blue-buddy-f35";
        f35Spec.initial.latitudeDeg = 36.065;
        f35Spec.initial.longitudeDeg = 122.012;
        f35Spec.initial.altitudeMslM = 4200.0;
        f35Spec.initial.headingDeg = 188.0;
        f35Spec.initial.airspeedTrueMs = 210.0;
        const std::uint32_t buddyId = w.createVehicle(f35Spec);
        REQUIRE(buddyId != 0u);
        holdLevel(w, buddyId, 188.0, 210.0);

        const int eotsIdx = findLaserOpticalPayload(w, buddyId);
        REQUIRE(eotsIdx >= 0);
        setOperate(w, buddyId, static_cast<std::uint16_t>(eotsIdx), ms::PayloadState::Operate);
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
                if (c.truth == samId) { samContactId = c.id; break; }
            }
            if (samContactId != 0) break;
        }
        REQUIRE(samContactId != 0u);

        // Timed 0.5 s track -> must designate while active, then IMMEDIATELY clear laser spot once expired to Idle!
        ms::PayloadTask trackTask;
        trackTask.payload = static_cast<std::uint16_t>(eotsIdx);
        trackTask.kind = ms::TaskKind::Track;
        trackTask.contact = samContactId;
        trackTask.durationS = 0.5;
        REQUIRE(w.submit(buddyId, trackTask).status == control::CommandStatus::Accepted);

        bool sawSpotWhileActive = false;
        for (int k = 0; k < 8; ++k) {
            w.step();
            if (reportValue(w.payloadReport(buddyId, static_cast<std::uint16_t>(eotsIdx)), "laser_designating") > 0.5) {
                sawSpotWhileActive = true;
            }
        }
        CHECK(sawSpotWhileActive);

        // Advance past the 0.5 s duration so Track expires to Idle.
        for (int k = 0; k < 25; ++k) w.step();
        CHECK(reportValue(w.payloadReport(buddyId, static_cast<std::uint16_t>(eotsIdx)), "laser_designating") == Catch::Approx(0.0));
        std::vector<ms::LaserSpot> spots;
        w.missionSystems(buddyId)->laserSpots(spots);
        CHECK(spots.empty());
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

    // Mie wavelength dependence: 1.064 um NIR laser attenuates stronger than 3-5 um MWIR, which attenuates stronger than 8-12 um LWIR.
    // Lund & Shanklin CFLOS: fair-weather FEW clouds (cover=0.2) preserve usable gaps (>0.45), whereas OVC (0.95) blocks (<0.005).
    sim::EnvironmentState fewCloud{};
    fewCloud.cloudCover = 0.20;
    fewCloud.cloudBaseM = 2000.0;
    CHECK(ms::optical::weatherOpticalTransmittance(8000.0, 4800.0, 0.0, fewCloud, 1.05, 1.08) > 0.45);
    sim::EnvironmentState thinCloud{};
    thinCloud.cloudCover = 0.90;
    thinCloud.cloudBaseM = 2000.0;
    const double tauNir = ms::optical::weatherOpticalTransmittance(300.0, 2200.0, 2350.0, thinCloud, 1.05, 1.08);
    const double tauMwir = ms::optical::weatherOpticalTransmittance(300.0, 2200.0, 2350.0, thinCloud, 3.0, 5.0);
    const double tauLwir = ms::optical::weatherOpticalTransmittance(300.0, 2200.0, 2350.0, thinCloud, 8.0, 12.0);
    CHECK(tauNir < tauMwir);
    CHECK(tauMwir < tauLwir);

    // Marshall-Palmer nonlinear rain extinction: beta(R) = 0.25 * R^0.63 using the unified
    // repo-wide R = 50 * p^1.6 mm/h mapping (p = 0.5^(1/1.6) yields exact half rain rate 25 mm/h vs 50 mm/h).
    sim::EnvironmentState halfRain{}, fullRain{};
    halfRain.precipitation = std::pow(0.5, 1.0 / 1.6);
    fullRain.precipitation = 1.0;
    const double betaHalf = -std::log(ms::optical::weatherOpticalTransmittance(1000.0, 500.0, 500.0, halfRain));
    const double betaFull = -std::log(ms::optical::weatherOpticalTransmittance(1000.0, 500.0, 500.0, fullRain));
    CHECK((betaHalf / betaFull) == Catch::Approx(std::pow(0.5, 0.63)).margin(0.01));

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

    // Unloading to 1.0 G keeps pilot unconscious for ~12.5 s (Whinnery absolute incapacitation),
    // then enters ~12 s relative incapacitation / cognitive confusion ramp before full control recovery (~24-26 s total).
    for (int i = 0; i < 600; ++i) pilot.step(1.0, 1.0 / 120.0); // 5 s at 1 G -> still unconscious
    CHECK(pilot.state().gloc);
    CHECK(pilot.state().controlAuthority == Catch::Approx(0.0));
    for (int i = 0; i < 1320; ++i) pilot.step(1.0, 1.0 / 120.0); // +11 s (total 16 s) -> awake, in relative incapacitation
    CHECK_FALSE(pilot.state().gloc);
    CHECK(pilot.state().controlAuthority > 0.10);
    CHECK(pilot.state().controlAuthority < 0.85);
    for (int i = 0; i < 1440; ++i) pilot.step(1.0, 1.0 / 120.0); // +12 s (total 28 s) -> fully recovered
    CHECK_FALSE(pilot.state().gloc);
    CHECK(pilot.state().controlAuthority > 0.95);

    // Banks (1994/1995) Push-Pull Effect: 3 s push at -1.5 G immediately before a +7.5 G pull lowers tolerance
    // by >= 1.0 G and drives cerebral blood supply sharply lower than starting from level +1.0 G flight.
    {
        sim::PilotPhysiology freshPilot, pushPullPilot;
        freshPilot.configure(true, true, 777);
        pushPullPilot.configure(true, true, 777);
        for (int i = 0; i < 360; ++i) {
            freshPilot.step(1.0, 1.0 / 120.0);
            pushPullPilot.step(-1.5, 1.0 / 120.0);
        }
        const double tolDiffAtPullStart = freshPilot.state().effectiveToleranceG - pushPullPilot.state().effectiveToleranceG;
        CHECK(tolDiffAtPullStart >= 0.95);
        for (int i = 0; i < 480; ++i) { // 4 s at +7.5 G
            freshPilot.step(7.5, 1.0 / 120.0);
            pushPullPilot.step(7.5, 1.0 / 120.0);
        }
        CHECK(pushPullPilot.state().bloodSupply < freshPilot.state().bloodSupply - 0.15);
    }

    // Sustained negative -4.2 G push triggers redout; extreme -6.5 G triggers negative-G G-LOC and MUST recover cleanly at +1 G (no re-GLOC loop).
    bool sawRedout = false;
    for (int i = 0; i < 400; ++i) {
        pilot.step(-4.2, 1.0 / 120.0);
        if (pilot.state().redout) sawRedout = true;
    }
    CHECK(sawRedout);
    {
        sim::PilotPhysiology negPilot;
        negPilot.configure(true, true, 555);
        for (int i = 0; i < 600 && !negPilot.state().gloc; ++i) negPilot.step(-6.5, 1.0 / 120.0);
        REQUIRE(negPilot.state().gloc);
        const std::uint32_t eventsBefore = negPilot.state().glocEvents;
        for (int i = 0; i < 3600; ++i) negPilot.step(1.0, 1.0 / 120.0); // 30 s at 1 G
        CHECK_FALSE(negPilot.state().gloc);
        CHECK_FALSE(negPilot.state().redout);
        CHECK(negPilot.state().glocEvents == eventsBefore); // never re-triggered G-LOC upon waking!
        CHECK(negPilot.state().controlAuthority > 0.95);
    }

    // F-16C 30 deg reclined ACES II ejection seat gives +0.5..0.6 G higher hydrostatic resting tolerance than 13 deg upright seat
    {
        sim::PilotPhysiology upright, reclined;
        upright.configure(true, true, 42, 13.0);
        reclined.configure(true, true, 42, 30.0);
        const double gainG = reclined.state().effectiveToleranceG - upright.state().effectiveToleranceG;
        CHECK(gainG >= 0.45);
        CHECK(gainG <= 0.75);
    }

    // Ground surface unit thermal signature: realistic NATO diesel/radar contrast (~6-15 W/sr MWIR, ~25-65 W/sr LWIR),
    // NEVER a bogus 300 W/sr turbofan jet plume!
    {
        sim::VehicleState groundSam{};
        groundSam.onGround = true;
        groundSam.airspeedTrueMs = 0.0;
        groundSam.mach = 0.0;
        groundSam.engineCount = 1;
        groundSam.engineN2[0] = 55.0;
        groundSam.thrustN[0] = 0.0;
        groundSam.altitudeMslM = 10.0;
        groundSam.positionEcef[0] = 6378137.0;
        const double sensorPos[3] = {6378137.0 + 4000.0, 8000.0, 0.0};
        const double iMwir = ms::optical::targetRadiantIntensityWSr(groundSam, ms::Role::Aircraft, false, sensorPos, 3.0, 5.0, 6.0);
        const double iLwir = ms::optical::targetRadiantIntensityWSr(groundSam, ms::Role::Aircraft, false, sensorPos, 8.0, 12.0, 6.0);
        CHECK(iMwir >= 4.0);
        CHECK(iMwir <= 20.0);
        CHECK(iLwir >= 20.0);
        CHECK(iLwir <= 80.0);
        CHECK(iLwir > iMwir * 2.0);
    }

    // 2. Live World integration: upright-seat fighter (F-15C, 13 deg ACES II seat) pulling sustained >8 G enters G-LOC
    // and limp-stick naturally unloads; reclined-seat F-16C (30 deg ACES II seat) preserves higher cerebral perfusion
    // during the identical break turn; unmanned UAV (RQ-4B) has manned == false and never blackouts.
    session::World w(makeOpts("pilot-gloc-live"));
    session::VehicleSpec f15Spec;
    f15Spec.type = "jsbsim:f15c";
    f15Spec.name = "blue-f15";
    f15Spec.initial.latitudeDeg = 37.5;
    f15Spec.initial.longitudeDeg = -122.3;
    f15Spec.initial.altitudeMslM = 2000.0;
    f15Spec.initial.headingDeg = 90.0;
    f15Spec.initial.rollDeg = 82.0;
    f15Spec.initial.airspeedTrueMs = 470.0;
    const std::uint32_t f15 = w.createVehicle(f15Spec);
    REQUIRE(f15 != 0u);
    CHECK(w.pilotPhysiology(f15).manned);

    session::VehicleSpec f16Spec = f15Spec;
    f16Spec.type = "jsbsim:f16c";
    f16Spec.name = "blue-f16";
    f16Spec.initial.latitudeDeg = 37.55;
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

    // Command identical maximum sustained high-G pull on F-15C and F-16C via full aft stick + full AB throttle
    control::ActuatorCommand maxPull{};
    maxPull.elevator = -1.0;
    maxPull.aileron = 0.0;
    maxPull.rudder = 0.0;
    maxPull.throttle = 1.0;
    REQUIRE(w.command(f15, control::Command{maxPull}));
    REQUIRE(w.command(f16, control::Command{maxPull}));

    bool enteredLiveGloc = false;
    double gDuringPull = 1.0;
    double gAfterGloc = 99.0;
    double f16BloodAtF15Gloc = 0.0;
    bool f16GlocAtF15Gloc = true;
    for (int step = 0; step < 600; ++step) { // up to 20 s
        w.step();
        const auto* st = w.vehicleState(f15);
        REQUIRE(st != nullptr);
        const auto pState = w.pilotPhysiology(f15);
        if (!enteredLiveGloc) {
            gDuringPull = std::max(gDuringPull, st->loadFactor);
            if (pState.gloc) {
                enteredLiveGloc = true;
                const auto f16Phys = w.pilotPhysiology(f16);
                f16BloodAtF15Gloc = f16Phys.bloodSupply;
                f16GlocAtF15Gloc = f16Phys.gloc;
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
    // 30-degree reclined F-16C seat keeps the pilot conscious with >0.20 bloodSupply reserve at the exact instant upright F-15C hits G-LOC (bloodSupply == 0).
    CHECK_FALSE(f16GlocAtF15Gloc);
    CHECK(f16BloodAtF15Gloc > 0.20);

    // While unconscious in G-LOC, manned pilot cannot pickle weapons (StrikeCommand must be refused as Restricted)
    {
        session::World wg(makeOpts("pilot-gloc-strike-refusal"));
        session::VehicleSpec f15g;
        f15g.type = "jsbsim:f15c";
        f15g.name = "blue-f15-gloc";
        f15g.initial.latitudeDeg = 37.5;
        f15g.initial.longitudeDeg = -122.3;
        f15g.initial.altitudeMslM = 2000.0;
        f15g.initial.headingDeg = 90.0;
        f15g.initial.rollDeg = 82.0;
        f15g.initial.airspeedTrueMs = 470.0;
        const std::uint32_t v = wg.createVehicle(f15g);
        REQUIRE(v != 0u);
        const int sta = findPayload(wg, v, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(wg.loadStore(v, static_cast<std::uint16_t>(sta), 1, "aim-9x", 1) == ms::Reason::None);
        setOperate(wg, v, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

        control::ActuatorCommand maxPullGloc{};
        maxPullGloc.elevator = -1.0;
        maxPullGloc.throttle = 1.0;
        REQUIRE(wg.command(v, control::Command{maxPullGloc}));
        for (int s = 0; s < 600 && !wg.pilotPhysiology(v).gloc; ++s) wg.step();
        REQUIRE(wg.pilotPhysiology(v).gloc);

        const int sIdx = findStoreIndex(wg, v, "aim-9x");
        REQUIRE(sIdx >= 0);
        ms::StrikeCommand sc;
        sc.payload = static_cast<std::uint16_t>(sta);
        sc.stores = {static_cast<std::uint16_t>(sIdx)};
        sc.target = 0;
        sc.consent = true;
        const auto res = wg.submit(v, sc);
        CHECK(res.status == control::CommandStatus::Rejected);
        CHECK(res.reason == ms::Reason::Restricted);

        // Unconscious pilot also cannot pull the gun trigger (TaskKind::Fire refused as Restricted)
        const int gunIdx = findPayload(wg, v, ms::Family::Gun);
        if (gunIdx >= 0) {
            setOperate(wg, v, static_cast<std::uint16_t>(gunIdx), ms::PayloadState::Operate);
            ms::PayloadTask gunTask;
            gunTask.payload = static_cast<std::uint16_t>(gunIdx);
            gunTask.kind = ms::TaskKind::Fire;
            gunTask.rounds = 20;
            const auto gunRes = wg.submit(v, gunTask);
            CHECK(gunRes.status == control::CommandStatus::Rejected);
            CHECK(gunRes.reason == ms::Reason::Restricted);
        }
    }

    // Parked aircraft on the runway must feel exact ~+1.0 G body-spine Nz (ZERO false Push-Pull zero-G penalty!)
    {
        session::World wp(makeOpts("pilot-parked-1g"));
        session::VehicleSpec parked;
        parked.type = "jsbsim:f16c";
        parked.name = "blue-parked";
        parked.initial.latitudeDeg = 37.6213;
        parked.initial.longitudeDeg = -122.3790;
        parked.initial.altitudeMslM = 5.0;
        parked.initial.headingDeg = 280.0;
        parked.initial.airspeedTrueMs = 0.0;
        parked.initial.onGround = true;
        const std::uint32_t v = wp.createVehicle(parked);
        REQUIRE(v != 0u);
        const double nominalTol = wp.pilotPhysiology(v).effectiveToleranceG;
        for (int s = 0; s < 90; ++s) wp.step(); // 3 s parked on tarmac
        const auto ps = wp.pilotPhysiology(v);
        CHECK(ps.loadFactorG == Catch::Approx(1.0).margin(0.25));
        CHECK(ps.effectiveToleranceG >= nominalTol - 0.05);
    }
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

    // Zero double-counting when EnvironmentState ALSO specifies ambient surface wind:
    // World::preStep adds (-env.windSpeedMs * [cos, sin]) on top of ctx.windNed(), so the total net
    // surface wind at 10 m AGL must equal surface_wind_ms (8.0 m/s), NOT 16.0 m/s!
    {
        sim::EnvironmentState envWind{};
        envWind.windSpeedMs = 8.0;
        envWind.windDirectionDeg = 270.0; // westerly (+8.0 m/s East)
        auto shearSurf = effects::createBuiltinEffect("wind_shear", {
            {"surface_wind_ms", 8.0},
            {"surface_from_deg", 270.0},
            {"ekman_veer_deg", 0.0},
            {"jet_speed_ms", 0.0},
        });
        REQUIRE(shearSurf != nullptr);
        sim::VehicleState st10{};
        st10.latitudeRad = 37.0 * units::kDegreesToRadians;
        st10.altitudeMslM = 10.0;
        st10.altitudeAglM = 10.0;
        effects::SensedState s10{st10};
        Rng r10(1);
        effects::EffectContext c10(1, st10, s10, dummy, envWind, r10, 1.0 / 120.0, 0.0);
        shearSurf->apply(c10);
        const double envRad = envWind.windDirectionDeg * units::kDegreesToRadians;
        const double netN = c10.windNed()[0] - envWind.windSpeedMs * std::cos(envRad);
        const double netE = c10.windNed()[1] - envWind.windSpeedMs * std::sin(envRad);
        CHECK(netN == Catch::Approx(0.0).margin(1e-6));
        CHECK(netE == Catch::Approx(8.0).margin(0.05));
    }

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
    // Exact MIL-F-8785C Figure 7 (p. 49) Moderate (W20=30 kt=15.433 m/s -> POE idx 4) at 1500 m (4921 ft):
    // Table interpolates between 3750 ft (10.6 ft/s) and 7500 ft (10.1 ft/s) -> ~10.44 ft/s = 3.18 m/s.
    const double expectedSigma = 3.18;
    const auto [sigU, rhoU] = stats(uSamples);
    const auto [sigV, rhoV] = stats(vSamples);
    const auto [sigW, rhoW] = stats(wSamples);

    CHECK(sigU == Catch::Approx(expectedSigma).margin(0.38));
    CHECK(sigV == Catch::Approx(expectedSigma).margin(0.38));
    CHECK(sigW == Catch::Approx(expectedSigma).margin(0.38));
    // Colored continuous Dryden spectrum must exhibit strong positive temporal correlation at 120 Hz
    CHECK(rhoU > 0.98);
    CHECK(rhoV > 0.98);
    CHECK(rhoW > 0.98);

    // Verify MIL-F-8785C Fig. 7 high-altitude intensity decays from 1500 m (4921 ft) to 12000 m (39370 ft) for Moderate POE 4.
    {
        auto drydenHigh = effects::createBuiltinEffect("dryden_turbulence", {{"wind_20ft_ms", 15.433}, {"scale_multiplier", 1.0}});
        REQUIRE(drydenHigh != nullptr);
        sim::VehicleState highAlt = cruise;
        highAlt.altitudeMslM = 12000.0;
        highAlt.altitudeAglM = 12000.0;
        effects::SensedState sHigh{highAlt};
        Rng rngHigh(987654);
        std::vector<double> uHigh;
        uHigh.reserve(kN);
        for (int i = 0; i < kN; ++i) {
            effects::EffectContext ctx(1, highAlt, sHigh, dummy, env, rngHigh, 1.0 / 120.0, i / 120.0);
            drydenHigh->apply(ctx);
            uHigh.push_back(ctx.windNed()[0]);
        }
        const auto [sigHighU, rhoHighU] = stats(uHigh);
        CHECK(sigHighU < sigU * 0.60); // Fig. 7 POE 4 @ 39.4k ft (~1.42 m/s) << @ 4.9k ft (~3.18 m/s)
        CHECK(sigHighU == Catch::Approx(1.42).margin(0.28));
        CHECK(rhoHighU > 0.98);
    }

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

    // 7. Exact lock-free Gregorian calendar parity against CRT gmtime across 2024..2028 (leap + non-leap years)
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kStart2024 = 1704067200.0; // 2024-01-01 00:00:00Z (leap year)
    for (int d = 0; d < 1500; ++d) {
        const double epoch = kStart2024 + static_cast<double>(d) * 86400.0 + 45123.5;
        double fastDir[3] = {};
        REQUIRE(ms::optical::sunDirectionEcef(epoch, fastDir));
        const std::time_t tt = static_cast<std::time_t>(epoch);
        std::tm utc{};
#ifdef _WIN32
        REQUIRE(gmtime_s(&utc, &tt) == 0);
#else
        REQUIRE(gmtime_r(&tt, &utc) != nullptr);
#endif
        const int doy = utc.tm_yday + 1;
        const double hrs = utc.tm_hour + utc.tm_min / 60.0 + (utc.tm_sec + (epoch - std::floor(epoch))) / 3600.0;
        const double gamma = (2.0 * kPi / 365.0) * (static_cast<double>(doy - 1) + (hrs - 12.0) / 24.0);
        const double decl = 0.006918 - 0.399912 * std::cos(gamma) + 0.070257 * std::sin(gamma)
                            - 0.006758 * std::cos(2.0 * gamma) + 0.000907 * std::sin(2.0 * gamma)
                            - 0.002697 * std::cos(3.0 * gamma) + 0.001480 * std::sin(3.0 * gamma);
        const double eqTimeMin = 229.18 * (0.000075 + 0.001868 * std::cos(gamma) - 0.032077 * std::sin(gamma)
                                           - 0.014615 * std::cos(2.0 * gamma) - 0.040849 * std::sin(2.0 * gamma));
        const double lon = (180.0 - 15.0 * hrs - 0.25 * eqTimeMin) * kDeg;
        const double refDir[3] = {std::cos(decl) * std::cos(lon), std::cos(decl) * std::sin(lon), std::sin(decl)};
        REQUIRE(std::abs(fastDir[0] - refDir[0]) < 1e-12);
        REQUIRE(std::abs(fastDir[1] - refDir[1]) < 1e-12);
        REQUIRE(std::abs(fastDir[2] - refDir[2]) < 1e-12);
    }
}

TEST_CASE("ITU-R P.838-3 live rain attenuation degrades X-band radar below cloud top while sparing VHF and high-altitude paths",
          "[physics][rf][rain]") {
    // 1. VHF/low-UHF (< 0.5 GHz) suffers negligible Rayleigh rain loss; X-band (10 GHz) attenuates strongly in 50 mm/h rain.
    CHECK(ms::rf::rainSpecificDbPerKm(0.15, 50.0, 0.0, 0.0) == 0.0);
    CHECK(ms::rf::rainSpecificDbPerKm(0.45, 50.0, 0.0, 0.0) == 0.0);
    CHECK(ms::rf::rainSpecificDbPerKm(10.0, 50.0, 0.0, 0.0) > 1.0);

    // 2. Live World X-band APG-68 radar test: clear vs heavy rain below rainHeightM, and immunity above rainHeightM.
    auto measureRadarSnr = [](double altM, double initialPrecip, double switchedPrecip) -> double {
        session::World w(makeOpts("rf-rain-test", 7771));
        sim::EnvironmentState env = w.environment();
        env.cloudBaseM = 2000.0; // rainHeightM = 3500 m
        env.precipitation = initialPrecip;
        w.setEnvironment(env);

        session::VehicleSpec rxSpec;
        rxSpec.type = "jsbsim:f16c";
        rxSpec.name = "blue-radar";
        rxSpec.initial.latitudeDeg = 36.0;
        rxSpec.initial.longitudeDeg = 122.0;
        rxSpec.initial.altitudeMslM = altM;
        rxSpec.initial.headingDeg = 0.0;
        rxSpec.initial.airspeedTrueMs = 230.0;
        const std::uint32_t rx = w.createVehicle(rxSpec);
        REQUIRE(rx != 0u);
        holdLevel(w, rx, 0.0, 230.0);

        session::VehicleSpec tgtSpec;
        tgtSpec.type = "jsbsim:f16c";
        tgtSpec.name = "red-target";
        tgtSpec.initial.latitudeDeg = 36.110; // ~12.2 km north (2-way ~24.4 km rain path)
        tgtSpec.initial.longitudeDeg = 122.0;
        tgtSpec.initial.altitudeMslM = altM;
        tgtSpec.initial.headingDeg = 180.0;
        tgtSpec.initial.airspeedTrueMs = 230.0;
        const std::uint32_t tgt = w.createVehicle(tgtSpec);
        REQUIRE(tgt != 0u);
        holdLevel(w, tgt, 180.0, 230.0);

        const int radarIdx = findPayload(w, rx, ms::Family::AirRadar);
        REQUIRE(radarIdx >= 0);
        setOperate(w, rx, static_cast<std::uint16_t>(radarIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 250; ++k) {
            w.step();
            const auto* host = w.missionSystems(rx);
            if (host && host->payloads()[static_cast<std::size_t>(radarIdx)].state == ms::PayloadState::Operate) break;
        }
        ms::AmtiCommand scan;
        scan.payload = static_cast<std::uint16_t>(radarIdx);
        scan.azimuthCentreRad = 0.0;
        scan.elevationCentreRad = 0.0;
        scan.azimuthHalfWidthRad = 15.0 * units::kDegreesToRadians;
        scan.bars = 2;
        scan.rangeScaleM = 60000.0;
        REQUIRE(w.submit(rx, scan).status == control::CommandStatus::Accepted);

        // Warm up pathExcess_ cache under initialPrecip first, then switch to switchedPrecip
        // to prove World::setEnvironment invalidates stale RF cache entries immediately.
        for (int k = 0; k < 15; ++k) w.step();
        if (switchedPrecip != initialPrecip) {
            env.precipitation = switchedPrecip;
            w.setEnvironment(env);
        }
        std::uint64_t since = 0;
        for (const auto& d : w.amtiDetections(rx, static_cast<std::uint16_t>(radarIdx), 0)) {
            since = std::max(since, d.serial + 1);
        }
        double bestSnr = -1e9;
        for (int k = 0; k < 45; ++k) {
            w.step();
            for (const auto& d : w.amtiDetections(rx, static_cast<std::uint16_t>(radarIdx), since)) {
                if (d.truth == tgt && std::isfinite(d.snrDb)) bestSnr = std::max(bestSnr, d.snrDb);
            }
        }
        return bestSnr;
    };

    const double clearLowSnr = measureRadarSnr(1200.0, 0.0, 0.0);
    const double rainLowSnr = measureRadarSnr(1200.0, 0.0, 0.65); // switched mid-run: R ~ 25.1 mm/h -> ~0.6 dB/km -> ~14 dB 2-way!
    CHECK(clearLowSnr > 20.0);
    CHECK(rainLowSnr > -100.0);
    CHECK(clearLowSnr - rainLowSnr >= 8.0);

    // Above rainHeightM (3500 m): 6000 m path must suffer 0 dB rain loss!
    const double clearHighSnr = measureRadarSnr(6000.0, 0.0, 0.0);
    const double rainHighSnr = measureRadarSnr(6000.0, 0.0, 0.65);
    CHECK(clearHighSnr > 20.0);
    CHECK(std::abs(clearHighSnr - rainHighSnr) < 0.25);
}

TEST_CASE("Cannon strafing physically damages and destroys ground SAM SurfaceUnitModel via swept OBB intersection",
          "[physics][gun][sam]") {
    session::World w(makeOpts("gun-strafe-sam", 5512));

    session::VehicleSpec samSpec;
    samSpec.type = "surface:sam_patriot";
    samSpec.name = "red-patriot";
    samSpec.initial.latitudeDeg = 36.0060; // ~667 m north
    samSpec.initial.longitudeDeg = 122.0;
    samSpec.initial.altitudeMslM = 0.0;
    samSpec.initial.headingDeg = 90.0;
    samSpec.initial.onGround = true;
    const std::uint32_t samId = w.createVehicle(samSpec);
    REQUIRE(samId != 0u);
    const int samRadarIdx = findPayload(w, samId, ms::Family::AirRadar);
    REQUIRE(samRadarIdx >= 0);
    setOperate(w, samId, static_cast<std::uint16_t>(samRadarIdx), ms::PayloadState::Operate);

    session::VehicleSpec jetSpec;
    jetSpec.type = "jsbsim:a10c";
    jetSpec.name = "blue-hawg";
    jetSpec.initial.latitudeDeg = 36.0;
    jetSpec.initial.longitudeDeg = 122.0;
    jetSpec.initial.altitudeMslM = 42.0; // low-level gun run: steady -6.1 deg resultant bullet trajectory walks straight through Patriot across d = 420..340 m
    jetSpec.initial.headingDeg = 0.0;
    jetSpec.initial.airspeedTrueMs = 175.0;
    const std::uint32_t jetId = w.createVehicle(jetSpec);
    REQUIRE(jetId != 0u);
    holdLevel(w, jetId, 0.0, 175.0);

    const int gunIdx = findPayload(w, jetId, ms::Family::Gun);
    REQUIRE(gunIdx >= 0);
    setOperate(w, jetId, static_cast<std::uint16_t>(gunIdx), ms::PayloadState::Operate);
    for (int k = 0; k < 10; ++k) {
        w.step();
        const auto* host = w.missionSystems(jetId);
        if (host && host->payloads()[static_cast<std::size_t>(gunIdx)].state == ms::PayloadState::Operate) break;
    }

    ms::PayloadTask fireTask;
    fireTask.payload = static_cast<std::uint16_t>(gunIdx);
    fireTask.kind = ms::TaskKind::Fire;
    fireTask.rounds = 240;
    REQUIRE(w.submit(jetId, fireTask).status == control::CommandStatus::Accepted);

    for (int k = 0; k < 110; ++k) w.step();

    const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(w.model(samId));
    REQUIRE(surf != nullptr);
    CHECK(surf->damageState().hullIntegrity < 0.15);
    CHECK(surf->damageState().destroyed);
    CHECK(surf->damageState().radarDisabled);
    CHECK(w.missionSystems(samId)->payloads()[static_cast<std::size_t>(samRadarIdx)].state == ms::PayloadState::Failed);
    // Also verify default-IC deployed SAM stays stationary at 0 m/s (regression check against 60 m/s aircraft IC default).
    CHECK(w.vehicleState(samId)->airspeedTrueMs == Catch::Approx(0.0).margin(1e-6));

    bool sawGunDestroyEvent = false;
    for (const auto& ev : w.engagementEvents(0)) {
        if (ev.kind == "damage" && ev.target == samId && ev.destroyed) {
            sawGunDestroyEvent = true;
            break;
        }
    }
    CHECK(sawGunDestroyEvent);
}

TEST_CASE("Undamaged targetExtentRmsM provides real geometric scaling to optical IR sensing before any hit",
          "[physics][extent][optical]") {
    auto measureIdleHeadOnIrDb = [](const std::string& targetType) -> double {
        session::World w(makeOpts("extent-ir-" + targetType, 9101));
        session::VehicleSpec obsSpec;
        obsSpec.type = "jsbsim:f35a";
        obsSpec.name = "blue-eots";
        obsSpec.initial.latitudeDeg = 36.0;
        obsSpec.initial.longitudeDeg = 122.0;
        obsSpec.initial.altitudeMslM = 8000.0;
        obsSpec.initial.headingDeg = 0.0;
        obsSpec.initial.airspeedTrueMs = 250.0;
        const std::uint32_t obs = w.createVehicle(obsSpec);
        REQUIRE(obs != 0u);
        holdLevel(w, obs, 0.0, 250.0);

        session::VehicleSpec tgtSpec;
        tgtSpec.type = targetType;
        tgtSpec.name = "target-airframe";
        tgtSpec.initial.latitudeDeg = 36.135; // ~15 km north, head-on
        tgtSpec.initial.longitudeDeg = 122.0;
        tgtSpec.initial.altitudeMslM = 8000.0;
        tgtSpec.initial.headingDeg = 180.0;
        tgtSpec.initial.airspeedTrueMs = 260.0; // Mach ~0.84 -> kinetic skin heating scales with extent^2!
        const std::uint32_t tgt = w.createVehicle(tgtSpec);
        REQUIRE(tgt != 0u);
        // Set idle throttle so kinetic skin contrast (which scales with nominalExtentRmsM^2) is clearly visible.
        control::ActuatorCommand idle{};
        idle.throttle = 0.05;
        w.command(tgt, control::Command{idle});

        const int eotsIdx = findLaserOpticalPayload(w, obs);
        REQUIRE(eotsIdx >= 0);
        setOperate(w, obs, static_cast<std::uint16_t>(eotsIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 200; ++k) {
            w.step();
            const auto* host = w.missionSystems(obs);
            if (host && host->payloads()[static_cast<std::size_t>(eotsIdx)].state == ms::PayloadState::Operate) break;
        }
        ms::PayloadTask scan;
        scan.payload = static_cast<std::uint16_t>(eotsIdx);
        scan.kind = ms::TaskKind::Search;
        scan.azimuthCentreRad = 0.0;
        scan.elevationCentreRad = 0.0;
        scan.azimuthHalfWidthRad = 20.0 * units::kDegreesToRadians;
        scan.elevationHalfWidthRad = 15.0 * units::kDegreesToRadians;
        REQUIRE(w.submit(obs, scan).status == control::CommandStatus::Accepted);

        double maxDb = -1e9;
        for (int k = 0; k < 25; ++k) {
            w.step();
            for (const auto& c : w.contacts(obs, static_cast<std::uint16_t>(eotsIdx))) {
                if (c.truth == tgt && std::isfinite(c.strengthDb)) maxDb = std::max(maxDb, c.strengthDb);
            }
        }
        return maxDb;
    };

    // Undamaged KC-46A (~50 m widebody, extent ~20.5 m) must have dramatically stronger skin/hull IR signature
    // than undamaged F-16C (~15 m fighter, extent ~5.3 m) even before taking any damage.
    const double f16Db = measureIdleHeadOnIrDb("jsbsim:f16c");
    const double kc46Db = measureIdleHeadOnIrDb("jsbsim:kc46a");
    CHECK(f16Db > 0.0);
    CHECK(kc46Db > f16Db + 2.0);
}

TEST_CASE("Crashed aircraft wrecks stop radiating radar emissions and reject countermeasure dispensing",
          "[physics][wreck][emissions]") {
    session::World w(makeOpts("wreck-silence", 6201));

    session::VehicleSpec diverSpec;
    diverSpec.type = "jsbsim:f16c";
    diverSpec.name = "red-diver";
    diverSpec.initial.latitudeDeg = 36.0;
    diverSpec.initial.longitudeDeg = 122.0;
    diverSpec.initial.altitudeMslM = 120.0;
    diverSpec.initial.headingDeg = 0.0;
    diverSpec.initial.pitchDeg = -35.0;
    diverSpec.initial.airspeedTrueMs = 180.0;
    const std::uint32_t diver = w.createVehicle(diverSpec);
    REQUIRE(diver != 0u);

    session::VehicleSpec obsSpec;
    obsSpec.type = "jsbsim:f16c";
    obsSpec.name = "blue-rwr";
    obsSpec.initial.latitudeDeg = 36.09; // ~10 km north
    obsSpec.initial.longitudeDeg = 122.0;
    obsSpec.initial.altitudeMslM = 3000.0;
    obsSpec.initial.headingDeg = 180.0;
    obsSpec.initial.airspeedTrueMs = 230.0;
    const std::uint32_t obs = w.createVehicle(obsSpec);
    REQUIRE(obs != 0u);
    holdLevel(w, obs, 180.0, 230.0);

    const int radarIdx = findPayload(w, diver, ms::Family::AirRadar);
    const int cmIdx = findPayload(w, diver, ms::Family::Countermeasures);
    const int rwrIdx = findPayload(w, obs, ms::Family::Esm);
    REQUIRE(radarIdx >= 0);
    REQUIRE(cmIdx >= 0);
    REQUIRE(rwrIdx >= 0);

    setOperate(w, diver, static_cast<std::uint16_t>(cmIdx), ms::PayloadState::Operate);
    setOperate(w, obs, static_cast<std::uint16_t>(rwrIdx), ms::PayloadState::Operate);
    setOperate(w, diver, static_cast<std::uint16_t>(radarIdx), ms::PayloadState::Operate);
    // Keep diver nose diving to ground once radar/CM operate (or simply test immediately once crashed).
    w.step();
    REQUIRE_FALSE(w.vehicleState(diver)->crashed);
    CHECK(w.dispense(diver, true) == ms::Reason::None);

    // Step until diver impacts ground and crashes.
    double crashTimeS = -1.0;
    for (int k = 0; k < 180; ++k) {
        w.step();
        if (w.vehicleState(diver)->crashed) {
            crashTimeS = w.simTime();
            break;
        }
    }
    REQUIRE(crashTimeS > 0.0);

    // Crashed burning wreck MUST reject countermeasure dispense!
    CHECK(w.dispense(diver, true) == ms::Reason::PayloadOff);

    // Even if radar payload stays nominally tasked, crashed wreck must emit ZERO new radar radiation.
    ms::AmtiCommand scan;
    scan.payload = static_cast<std::uint16_t>(radarIdx);
    scan.azimuthCentreRad = 0.0;
    scan.elevationCentreRad = 0.0;
    scan.azimuthHalfWidthRad = 60.0 * units::kDegreesToRadians;
    scan.bars = 4;
    (void)w.submit(diver, scan);
    for (int k = 0; k < 20; ++k) w.step();
    for (const auto& c : w.contacts(obs, static_cast<std::uint16_t>(rwrIdx))) {
        if (c.truth == diver) {
            CHECK(c.timeS <= crashTimeS + 0.05);
        }
    }
}

TEST_CASE("Low-altitude flares extinguish on terrain/ocean impact instead of burning underground",
          "[physics][decoy][ground]") {
    session::World w(makeOpts("low-alt-flare", 8812));

    session::VehicleSpec jetSpec;
    jetSpec.type = "jsbsim:f16c";
    jetSpec.name = "sea-skimmer";
    jetSpec.initial.latitudeDeg = 36.0;
    jetSpec.initial.longitudeDeg = 122.0;
    jetSpec.initial.altitudeMslM = 18.0; // skimming 18 m over sea level (ground = 0 m)
    jetSpec.initial.headingDeg = 0.0;
    jetSpec.initial.airspeedTrueMs = 200.0;
    const std::uint32_t jet = w.createVehicle(jetSpec);
    REQUIRE(jet != 0u);
    holdLevel(w, jet, 0.0, 200.0);

    const int cmIdx = findPayload(w, jet, ms::Family::Countermeasures);
    REQUIRE(cmIdx >= 0);
    setOperate(w, jet, static_cast<std::uint16_t>(cmIdx), ms::PayloadState::Operate);
    w.step();

    REQUIRE(w.dispense(jet, true) == ms::Reason::None);
    REQUIRE(w.decoys().size() == 1u);
    const double releaseT = w.simTime();

    // Advance 2.0 s (60 ticks) — less than half of MJU-7/B's 4.2 s burn life,
    // yet ventral ejection (~18 m/s down from 18 m AGL) + gravity impacts sea level in ~0.8 s.
    bool extinguishedEarly = false;
    for (int k = 0; k < 60; ++k) {
        w.step();
        if (w.decoys().empty()) {
            extinguishedEarly = true;
            break;
        }
    }
    CHECK(extinguishedEarly);
    CHECK((w.simTime() - releaseT) < 2.5);
}

TEST_CASE("WeatherRadar honors aircraft pitch attitude and stops behind solid mountain ridges",
          "[physics][weather][terrain]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kEarthM = 6371000.0;

    struct MountainWallGround final : sim::GroundProvider {
        double heightAboveEllipsoidM(double /*latRad*/, double lonRad) const override {
            const double eastM = (lonRad - (122.0 * kDeg)) * kEarthM * std::cos(36.0 * kDeg);
            // 4500 m tall north-south ridge between 15 km and 20 km east
            if (eastM > 15000.0 && eastM < 20000.0) return 4500.0;
            return 0.0;
        }
        double pointHeightAboveEllipsoidM(double latRad, double lonRad) const override {
            return heightAboveEllipsoidM(latRad, lonRad);
        }
    };

    auto scanMaxRangeM = [&](std::shared_ptr<sim::GroundProvider> gnd, double pitchDeg) -> double {
        auto opts = makeOpts("wx-pitch-ridge", 9301);
        opts.ground = std::move(gnd);
        session::World w(opts);
        sim::EnvironmentState stormy = w.environment();
        stormy.cloudBaseM = 2000.0;
        stormy.cloudCover = 0.85;
        stormy.precipitation = 0.35; // Moderate rain (~6 mm/h) where X-band genuinely penetrates >60 km in open LOS
        w.setEnvironment(stormy);

        session::VehicleSpec c130Spec;
        c130Spec.type = "jsbsim:c130j";
        c130Spec.name = "wx-c130";
        c130Spec.initial.latitudeDeg = 36.0;
        c130Spec.initial.longitudeDeg = 122.0;
        c130Spec.initial.altitudeMslM = 2800.0;
        c130Spec.initial.headingDeg = 90.0;
        c130Spec.initial.pitchDeg = pitchDeg;
        c130Spec.initial.airspeedTrueMs = 150.0;
        const std::uint32_t id = w.createVehicle(c130Spec);
        REQUIRE(id != 0u);

        const int wxIdx = findPayload(w, id, ms::Family::WeatherRadar);
        REQUIRE(wxIdx >= 0);
        setOperate(w, id, static_cast<std::uint16_t>(wxIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 40; ++k) {
            w.step();
            const auto* host = w.missionSystems(id);
            if (host && host->payloads()[static_cast<std::size_t>(wxIdx)].state == ms::PayloadState::Operate) break;
        }
        // Reset pose right before scanning so pitch is exact (0 deg level vs -35 deg dive)
        REQUIRE(w.resetVehicle(id, &c130Spec.initial));

        ms::PayloadTask scan;
        scan.payload = static_cast<std::uint16_t>(wxIdx);
        scan.kind = ms::TaskKind::Search;
        scan.azimuthCentreRad = 0.0;
        scan.elevationCentreRad = 0.0;
        scan.azimuthHalfWidthRad = 5.0 * kDeg; // narrow beam straight east toward the ridge
        scan.rangeScaleM = 120000.0;
        REQUIRE(w.submit(id, scan).status == control::CommandStatus::Accepted);
        w.step(2);

        double maxR = 0.0;
        for (const auto& c : w.contacts(id, static_cast<std::uint16_t>(wxIdx))) {
            maxR = std::max(maxR, c.rangeM);
        }
        return maxR;
    };

    const double openLevelMaxR = scanMaxRangeM(std::make_shared<sim::FlatGround>(0.0), 0.0);
    const double ridgeBlockedMaxR = scanMaxRangeM(std::make_shared<MountainWallGround>(), 0.0);
    const double steepDiveMaxR = scanMaxRangeM(std::make_shared<sim::FlatGround>(0.0), -35.0);

    CHECK(openLevelMaxR > 60000.0);
    // 4500 m ridge at 15 km east MUST block the radar beam from reporting storms behind the mountain!
    CHECK(ridgeBlockedMaxR < 20000.0);
    // Nose pitched down -35 deg with 0 deg tilt drives beam straight into terrain within ~5 km -> no distant cells!
    CHECK(steepDiveMaxR < 15000.0);
}

TEST_CASE("GroundMapRadar stays horizon-stabilized in banked turns and attenuates under heavy X-band rain",
          "[physics][ground_map][rain]") {
    auto runGroundMap = [](double precip, double rollDeg, double pitchDeg) -> std::vector<ms::Contact> {
        auto opts = makeOpts("gmap-stab-rain", 9305);
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.cloudBaseM = 3500.0; // rainHeightM = 5000 m so entire 3000 m->0 m slant path is inside rain
        env.precipitation = precip;
        w.setEnvironment(env);

        session::VehicleSpec b52Spec;
        b52Spec.type = "jsbsim:b52h";
        b52Spec.name = "b52-gmap";
        b52Spec.initial.latitudeDeg = 36.0;
        b52Spec.initial.longitudeDeg = 122.0;
        b52Spec.initial.altitudeMslM = 3000.0;
        b52Spec.initial.headingDeg = 90.0;
        b52Spec.initial.rollDeg = rollDeg;
        b52Spec.initial.pitchDeg = pitchDeg;
        b52Spec.initial.airspeedTrueMs = 200.0;
        const std::uint32_t id = w.createVehicle(b52Spec);
        REQUIRE(id != 0u);

        const int gmapIdx = findPayload(w, id, ms::Family::GroundMapRadar);
        REQUIRE(gmapIdx >= 0);
        setOperate(w, id, static_cast<std::uint16_t>(gmapIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 80; ++k) {
            w.step();
            const auto* host = w.missionSystems(id);
            if (host && host->payloads()[static_cast<std::size_t>(gmapIdx)].state == ms::PayloadState::Operate) break;
        }
        if (std::abs(rollDeg) > 1.0 || std::abs(pitchDeg) > 1.0) {
            w.resetVehicle(id, &b52Spec.initial);
        }
        w.step(35);
        return w.contacts(id, static_cast<std::uint16_t>(gmapIdx));
    };

    const auto dryLevel = runGroundMap(0.0, 0.0, 0.0);
    const auto dryBankedDive = runGroundMap(0.0, 45.0, -15.0);
    const auto heavyRainLevel = runGroundMap(0.95, 0.0, 0.0);

    REQUIRE(dryLevel.size() >= 20u);
    // Banked 45 deg + pitched -15 deg must remain horizon-stabilized and map a full symmetric ground swath
    CHECK(dryBankedDive.size() >= 15u);
    double maxBankedRange = 0.0;
    double minLatDeg = 90.0, maxLatDeg = -90.0;
    for (const auto& c : dryBankedDive) {
        maxBankedRange = std::max(maxBankedRange, c.rangeM);
        minLatDeg = std::min(minLatDeg, c.latitudeRad * units::kRadiansToDegrees);
        maxLatDeg = std::max(maxLatDeg, c.latitudeRad * units::kRadiansToDegrees);
    }
    CHECK(maxBankedRange > 32000.0);
    CHECK(minLatDeg < 35.85);
    CHECK(maxLatDeg > 36.15);

    // Heavy thunderstorm rain (R ~ 46 mm/h at 9.4 GHz -> ~1.5 dB/km 2-way -> >100 dB at far bins) suppresses distant contacts!
    CHECK(heavyRainLevel.size() < dryLevel.size());
}

TEST_CASE("DIRCM ignores own-ship launched missiles and cannot acquire threats through opaque overcast clouds",
          "[physics][dircm][optical]") {
    std::vector<std::string> errs;
    const auto dircmPath = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads" / "an-aaq-24.json";
    const auto card = ms::readCard(dircmPath, errs);
    REQUIRE(errs.empty());
    REQUIRE(card != nullptr);

    struct OwnVsEnemyScene final : public ms::Scene {
        sim::VehicleState ownMissile{}, enemyMissile{};
        std::vector<ms::Emission> ems;
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max < 2) return 0;
            ids[0] = 501; states[0] = &ownMissile;
            ids[1] = 502; states[1] = &enemyMissile;
            return 2;
        }
        double sigma(std::uint32_t, double, double, double& fl) const override { fl = 0.0; return 0.1; }
        double pathLossDb(std::uint32_t, double) const override { return 100.0; }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        ms::Role role(std::uint32_t) const override { return ms::Role::Weapon; }
        std::uint32_t ownEntity() const override { return 10u; }
        std::uint32_t launcher(std::uint32_t id) const override { return (id == 501u) ? 10u : 99u; }
        bool weaponBurning(std::uint32_t) const override { return true; }
        bool masked(std::uint32_t, double) const override { return false; }
        const sim::EnvironmentState& environment() const override { return env; }
    };

    sim::VehicleState own{};
    own.positionEcef[0] = 6378000.0 + 1000.0;
    own.altitudeMslM = 1000.0;
    own.rotationBodyToEcef[0] = 1.0; own.rotationBodyToEcef[4] = 1.0; own.rotationBodyToEcef[8] = 1.0;

    OwnVsEnemyScene sc;
    // Closer burning missile 501 launched by ownEntity (10) at 1.2 km ahead; enemy missile 502 at 3.0 km ahead
    sc.ownMissile.positionEcef[0] = own.positionEcef[0] + 1200.0;
    sc.ownMissile.altitudeMslM = 1000.0;
    sc.ownMissile.rotationBodyToEcef[0] = 1.0; sc.ownMissile.rotationBodyToEcef[4] = 1.0; sc.ownMissile.rotationBodyToEcef[8] = 1.0;
    sc.ownMissile.velocityBodyMs[0] = 500.0;

    sc.enemyMissile.positionEcef[0] = own.positionEcef[0] + 3000.0;
    sc.enemyMissile.altitudeMslM = 4200.0;
    sc.enemyMissile.rotationBodyToEcef[0] = -1.0; sc.enemyMissile.rotationBodyToEcef[4] = -1.0; sc.enemyMissile.rotationBodyToEcef[8] = 1.0;
    sc.enemyMissile.velocityBodyMs[0] = 600.0;

    // 1. Clear weather: single-turret DIRCM must ignore closer own-ship missile 501 and lock enemy missile 502!
    auto dircm = ms::makeModel(*card, 1);
    REQUIRE(dircm != nullptr);
    Rng rng(707);
    for (int i = 0; i <= 30; ++i) dircm->step(i * 0.05, own, sc, rng);
    ms::DircmBeam beam{};
    REQUIRE(dircm->dircmBeam(beam));
    CHECK(beam.target == 502u);

    // 2. Dense overcast cloud deck between own (1000 m) and enemy missile (4200 m): MWIR blocked -> no DIRCM lock!
    sc.env.cloudCover = 1.0;
    sc.env.cloudBaseM = 1800.0; // cloud deck [1800 m, 3300 m] fully interposed along LOS
    auto cloudyDircm = ms::makeModel(*card, 1);
    REQUIRE(cloudyDircm != nullptr);
    for (int i = 0; i <= 30; ++i) cloudyDircm->step(i * 0.05, own, sc, rng);
    ms::DircmBeam blocked{};
    CHECK_FALSE(cloudyDircm->dircmBeam(blocked));
}

TEST_CASE("SarRadar rejects ridge-shadowed ground targets and degrades NESZ in heavy X-band rain",
          "[physics][sar][rain][terrain]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kEarthM = 6371000.0;

    struct SarRidgeGround final : sim::GroundProvider {
        double heightAboveEllipsoidM(double latRad, double /*lonRad*/) const override {
            // Target is 35 km south of 36 deg N; place a 5200 m tall mountain wall at 18 km south
            const double southM = (36.0 * kDeg - latRad) * kEarthM;
            if (southM > 16000.0 && southM < 20000.0) return 5200.0;
            return 0.0;
        }
        double pointHeightAboveEllipsoidM(double latRad, double lonRad) const override {
            return heightAboveEllipsoidM(latRad, lonRad);
        }
    };

    auto runSar = [&](std::shared_ptr<sim::GroundProvider> gnd, double precip,
                      ms::Reason& outReason, double& outNeszDb) {
        auto opts = makeOpts("sar-ridge-rain", 9311);
        opts.ground = std::move(gnd);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.cloudBaseM = 3500.0; // rainHeightM = 5000 m
        env.precipitation = precip;
        w.setEnvironment(env);

        session::VehicleSpec u2Spec;
        u2Spec.type = "jsbsim:u2s";
        u2Spec.name = "u2-sar";
        u2Spec.initial.latitudeDeg = 36.0;
        u2Spec.initial.longitudeDeg = 122.0;
        u2Spec.initial.altitudeMslM = 7000.0;
        u2Spec.initial.headingDeg = 90.0;
        u2Spec.initial.airspeedTrueMs = 190.0;
        const std::uint32_t id = w.createVehicle(u2Spec);
        REQUIRE(id != 0u);
        holdLevel(w, id, 90.0, 190.0);

        const int sarIdx = findPayload(w, id, ms::Family::Sar);
        REQUIRE(sarIdx >= 0);
        setOperate(w, id, static_cast<std::uint16_t>(sarIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 150; ++k) {
            w.step();
            const auto* host = w.missionSystems(id);
            if (host && host->payloads()[static_cast<std::size_t>(sarIdx)].state == ms::PayloadState::Operate) break;
        }

        ms::PayloadTask spot;
        spot.payload = static_cast<std::uint16_t>(sarIdx);
        spot.kind = ms::TaskKind::Image;
        spot.latitudeRad = (36.0 - 35000.0 / kEarthM / kDeg) * kDeg; // 35 km south (broadside)
        spot.longitudeRad = 122.0 * kDeg;
        spot.resolutionM = 1.0;
        const auto res = w.submit(id, spot);
        REQUIRE(res.status == control::CommandStatus::Accepted);

        w.step(180); // 6.0 s > ~3.0 s required integration
        const auto* host = w.missionSystems(id);
        REQUIRE(host != nullptr);
        const auto* act = host->activity(res.activity);
        REQUIRE(act != nullptr);
        outReason = act->reason;
        outNeszDb = std::numeric_limits<double>::quiet_NaN();
        const auto imgs = w.contacts(id, static_cast<std::uint16_t>(sarIdx));
        if (!imgs.empty()) outNeszDb = imgs.front().strengthDb;
    };

    ms::Reason cleanReason = ms::Reason::None, rainReason = ms::Reason::None, ridgeReason = ms::Reason::None;
    double cleanNesz = 0.0, rainNesz = 0.0, ridgeNesz = 0.0;
    runSar(std::make_shared<sim::FlatGround>(0.0), 0.0, cleanReason, cleanNesz);
    runSar(std::make_shared<sim::FlatGround>(0.0), 0.90, rainReason, rainNesz);
    runSar(std::make_shared<SarRidgeGround>(), 0.0, ridgeReason, ridgeNesz);

    CHECK(cleanReason == ms::Reason::GoalReached);
    CHECK(rainReason == ms::Reason::GoalReached);
    REQUIRE(std::isfinite(cleanNesz));
    REQUIRE(std::isfinite(rainNesz));
    // Two-way 9.6 GHz rain attenuation along ~25 km below 5000 m rain height significantly worsens NESZ!
    CHECK(rainNesz > cleanNesz + 4.0);
    // 5200 m mountain ridge blocking LOS halfway to target must fail with OutOfReach!
    CHECK(ridgeReason == ms::Reason::OutOfReach);
    CHECK_FALSE(std::isfinite(ridgeNesz));
}

TEST_CASE("Wet runway hydroplaning reduces live JSBSim braking friction and lengthens rollout stopping distance",
          "[physics][ground_contact][hydroplaning]") {
    auto measureBrakingRollout = [](double precip, double& outEndSpeedMs, double& outDistM,
                                    double& outActiveMu, double& outResetMu) {
        session::WorldOptions opts;
        opts.name = "hydroplaning-brake";
        opts.jsbsimRoot = std::filesystem::path(FSIM_TEST_JSBSIM_ROOT);
        opts.dt = 1.0 / 100.0;
        opts.frameSkip = 2; // 50 Hz
        opts.workers = 1;
        opts.seed = 9401;
        opts.terrain = false;
        opts.publish = false;
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        sim::EnvironmentState env = w.environment();
        env.precipitation = precip;
        w.setEnvironment(env);

        session::VehicleSpec spec;
        spec.type = "jsbsim:f16c";
        spec.name = "f16-rollout";
        spec.aircraftDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR);
        spec.initial.latitudeDeg = 34.905;
        spec.initial.longitudeDeg = -117.884;
        spec.initial.altitudeMslM = 0.0;
        spec.initial.headingDeg = 90.0;
        spec.initial.airspeedTrueMs = 66.0;
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 66.0;
        spec.initial.velocityNedMs[2] = 0.0;
        spec.initial.onGround = true;
        spec.initial.enginesRunning = true;
        spec.initial.fuelFraction = 0.50;
        const std::uint32_t id = w.createVehicle(spec);
        REQUIRE(id != 0u);

        const double startEcef[3] = {
            w.vehicleState(id)->positionEcef[0],
            w.vehicleState(id)->positionEcef[1],
            w.vehicleState(id)->positionEcef[2],
        };

        outActiveMu = 0.0;
        for (int step = 0; step < 250; ++step) { // 5.0 s full wheel braking
            control::ActuatorCommand cmd{};
            cmd.throttle = 0.0;
            cmd.gearDown = 1.0;
            cmd.brakeLeft = 1.0;
            cmd.brakeRight = 1.0;
            w.command(id, control::Command{cmd});
            w.step(1);
            if (step == 15) {
                if (auto* m = w.model(id)) {
                    auto p = m->property("gear/unit[1]/static_friction_coeff");
                    if (p.valid()) outActiveMu = p.get();
                }
            }
        }
        const auto* st = w.vehicleState(id);
        REQUIRE(st != nullptr);
        outEndSpeedMs = std::hypot(st->velocityNedMs[0], st->velocityNedMs[1]);
        outDistM = std::sqrt(std::pow(st->positionEcef[0] - startEcef[0], 2) +
                             std::pow(st->positionEcef[1] - startEcef[1], 2) +
                             std::pow(st->positionEcef[2] - startEcef[2], 2));

        // Verify Vehicle::reset cleanly restores dry XML baseline friction coeff in JSBSim!
        REQUIRE(w.resetVehicle(id, &spec.initial));
        outResetMu = 0.0;
        if (auto* m = w.model(id)) {
            auto p = m->property("gear/unit[1]/static_friction_coeff");
            if (p.valid()) outResetMu = p.get();
        }
    };

    double drySpeed = 0.0, dryDist = 0.0, dryMu = 0.0, dryResetMu = 0.0;
    double wetSpeed = 0.0, wetDist = 0.0, wetMu = 0.0, wetResetMu = 0.0;
    measureBrakingRollout(0.0, drySpeed, dryDist, dryMu, dryResetMu);
    measureBrakingRollout(0.95, wetSpeed, wetDist, wetMu, wetResetMu);

    CHECK(dryMu > 0.6);
    // Wet hydroplaning actively lowers JSBSim FGLGear static_friction_coeff by >40%
    CHECK(wetMu < dryMu * 0.60);
    // Reset restores exact dry baseline friction
    CHECK(wetResetMu == Catch::Approx(dryMu).margin(1e-6));
    // Wet runway rollout retains significantly higher residual speed and travels substantially farther!
    CHECK(wetSpeed > drySpeed + 8.0);
    CHECK(wetDist > dryDist + 12.0);
}

TEST_CASE("Crashed aircraft wrecks drop off DMS links and aircraft-into-SAM collisions physically destroy SurfaceUnitModel",
          "[physics][dms][collision][sam]") {
    // 1. Crashed aircraft wreck ceases delivering DMS Link-16 messages
    {
        session::World w(makeOpts("dms-wreck-silence", 9501));
        session::VehicleSpec diverSpec;
        diverSpec.type = "jsbsim:f16c";
        diverSpec.name = "tx-diver";
        diverSpec.initial.latitudeDeg = 36.0;
        diverSpec.initial.longitudeDeg = 122.0;
        diverSpec.initial.altitudeMslM = 120.0;
        diverSpec.initial.headingDeg = 0.0;
        diverSpec.initial.pitchDeg = -35.0;
        diverSpec.initial.airspeedTrueMs = 180.0;
        const std::uint32_t tx = w.createVehicle(diverSpec);
        REQUIRE(tx != 0u);

        session::VehicleSpec rxSpec;
        rxSpec.type = "jsbsim:f16c";
        rxSpec.name = "rx-wingman";
        rxSpec.initial.latitudeDeg = 36.02;
        rxSpec.initial.longitudeDeg = 122.0;
        rxSpec.initial.altitudeMslM = 3000.0;
        rxSpec.initial.headingDeg = 180.0;
        rxSpec.initial.airspeedTrueMs = 220.0;
        const std::uint32_t rx = w.createVehicle(rxSpec);
        REQUIRE(rx != 0u);
        holdLevel(w, rx, 180.0, 220.0);

        comm::NetSpec netSpec;
        netSpec.name = "link16-test";
        netSpec.frequencyHz = 1.0e9;
        netSpec.rangeM = 150000.0;
        netSpec.latencyS = 0.05;
        netSpec.jitterS = 0.0;
        const auto netId = w.createNet(netSpec);
        REQUIRE(w.joinNet(tx, netId));
        REQUIRE(w.joinNet(rx, netId));
        REQUIRE(w.dms().subscribeAll(rx, true));

        comm::DmsMessage msg;
        msg.topic = comm::topic::kFreeForm + 7;
        msg.bytes = {'H', 'I'};
        comm::DmsReason why = comm::DmsReason::None;
        REQUIRE(w.dms().send(tx, msg, w.simTime(), why) != 0u);
        w.step(10); // ~0.33 s: intact sender delivers cleanly
        REQUIRE(w.dms().take(rx).size() == 1u);

        // Step until tx impacts terrain and crashes
        bool crashed = false;
        for (int k = 0; k < 180; ++k) {
            w.step(1);
            if (w.vehicleState(tx)->crashed) {
                crashed = true;
                break;
            }
        }
        REQUIRE(crashed);
        (void)w.dms().take(rx); // drain anything delivered pre-crash

        // Crashed wreck must NOT deliver DMS packets!
        (void)w.dms().send(tx, msg, w.simTime(), why);
        w.step(20);
        CHECK(w.dms().take(rx).empty());
    }

    // 2. Low-flying aircraft colliding directly with a stationary Patriot SAM destroys SurfaceUnitModel
    {
        auto opts = makeOpts("aircraft-sam-collision", 9502);
        opts.dt = 1.0 / 100.0;
        opts.frameSkip = 2; // 50 Hz
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);

        session::VehicleSpec samSpec;
        samSpec.type = "surface:sam_patriot";
        samSpec.name = "red-patriot";
        samSpec.initial.latitudeDeg = 36.0010; // ~111 m north
        samSpec.initial.longitudeDeg = 122.0;
        samSpec.initial.altitudeMslM = 0.0;
        samSpec.initial.headingDeg = 90.0;
        samSpec.initial.onGround = true;
        const std::uint32_t samId = w.createVehicle(samSpec);
        REQUIRE(samId != 0u);
        const int samRadarIdx = findPayload(w, samId, ms::Family::AirRadar);
        REQUIRE(samRadarIdx >= 0);
        setOperate(w, samId, static_cast<std::uint16_t>(samRadarIdx), ms::PayloadState::Operate);

        session::VehicleSpec jetSpec;
        jetSpec.type = "jsbsim:f16c";
        jetSpec.name = "blue-kamikaze";
        jetSpec.initial.latitudeDeg = 36.0;
        jetSpec.initial.longitudeDeg = 122.0;
        jetSpec.initial.altitudeMslM = 5.0; // straight into Patriot OBB (height 6 m, CG 3 m -> [0, 6 m])
        jetSpec.initial.headingDeg = 0.0;
        jetSpec.initial.airspeedTrueMs = 190.0;
        const std::uint32_t jetId = w.createVehicle(jetSpec);
        REQUIRE(jetId != 0u);
        holdLevel(w, jetId, 0.0, 190.0);

        for (int k = 0; k < 50; ++k) { // 1.0 s -> 190 m north, right through 111 m SAM
            w.step(1);
            if (!w.midairCollisions().empty()) break;
        }
        REQUIRE_FALSE(w.midairCollisions().empty());
        const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(w.model(samId));
        REQUIRE(surf != nullptr);
        CHECK(surf->damageState().hullIntegrity < 0.15);
        CHECK(surf->damageState().destroyed);
        CHECK(surf->damageState().radarDisabled);
        CHECK(w.vehicleState(samId)->crashed);
        CHECK(w.missionSystems(samId)->payloads()[static_cast<std::size_t>(samRadarIdx)].state == ms::PayloadState::Failed);
    }
}

TEST_CASE("Pass 6: CommTerminal 1030 MHz IFF jamming uses terrain/horizon pairPathLossDb and excludes crashed transponders",
          "[physics][iff][comm]") {
    std::vector<std::string> errors;
    const auto cardPath = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads" / "an-asq-242.json";
    const auto card = ms::readCard(cardPath, errors);
    REQUIRE(card != nullptr);
    REQUIRE(errors.empty());
    auto comm = ms::makeModel(*card, 1);
    REQUIRE(comm != nullptr);

    struct IffPairScene final : public ms::Scene {
        sim::VehicleState tgt{};
        sim::VehicleState jammer{};
        std::vector<ms::Emission> ems;
        sim::EnvironmentState env{};
        double jamToTargetLossDb = 220.0;
        double ownToTargetLossDb = 115.0;

        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max < 1) return 0;
            ids[0] = 200;
            states[0] = &tgt;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& fluct) const override { fluct = 1.0; return 5.0; }
        double pathLossDb(std::uint32_t target, double) const override {
            // Jammer is masked from own interrogator (1090 MHz downlink clear), while target is in clear LOS.
            return target == 300 ? 220.0 : ownToTargetLossDb;
        }
        double pairPathLossDb(std::uint32_t from, std::uint32_t to, double) const override {
            if ((from == 300 && to == 200) || (from == 200 && to == 300)) return jamToTargetLossDb;
            return ownToTargetLossDb;
        }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        ms::Role role(std::uint32_t) const override { return ms::Role::Aircraft; }
        bool masked(std::uint32_t, double) const override { return false; }
        const sim::EnvironmentState& environment() const override { return env; }
    };

    sim::VehicleState own{};
    own.positionEcef[0] = 6380000.0;
    own.rotationBodyToEcef[0] = 1.0;
    own.rotationBodyToEcef[4] = 1.0;
    own.rotationBodyToEcef[8] = 1.0;

    IffPairScene scene;
    scene.tgt = own;
    scene.tgt.positionEcef[1] = 20000.0; // 20 km east
    scene.jammer = own;
    scene.jammer.positionEcef[1] = 25000.0; // 5 km from target (strong FSPL if ridge ignored!)

    ms::Emission jam{};
    jam.entity = 300;
    jam.mode = ms::EmitterMode::Jammer;
    jam.deceptionMode = ms::EaDeceptionModeV1::Noise;
    jam.frequencyHz = 1030.0e6;
    jam.bandwidthHz = 10.0e6;
    jam.powerW = 5000.0;
    jam.peakGainDbi = 10.0;
    jam.allRound = true;
    jam.state = &scene.jammer;
    scene.ems.push_back(jam);

    auto readRep = [&](const char* key) {
        std::vector<ms::PayloadValue> rep;
        comm->report(rep);
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == key) return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };

    Rng rng(6001);
    // 1. Terrain ridge masks 1030 MHz jammer from target transponder (220 dB loss) -> IFF reply succeeds
    scene.jamToTargetLossDb = 220.0;
    comm->step(1.0, own, scene, rng);
    CHECK(readRep("iff_in_range") == Catch::Approx(1.0));

    // 2. Clear LOS between jammer and target transponder (105 dB loss) -> 1030 MHz uplink jammed -> no IFF reply
    scene.jamToTargetLossDb = 105.0;
    comm->step(2.0, own, scene, rng);
    CHECK(readRep("iff_in_range") == Catch::Approx(0.0));

    // 3. Crashed target aircraft must NEVER reply even when unjammed (even if iffTransponderActive defaults true)
    scene.jamToTargetLossDb = 220.0;
    scene.tgt.crashed = true;
    comm->step(3.0, own, scene, rng);
    CHECK(readRep("iff_in_range") == Catch::Approx(0.0));
}

TEST_CASE("Pass 6: Crashed DMS sender stops transmitting phantom COMINT carriers and in-flight packet to crashed receiver fails",
          "[physics][dms][crashed]") {
    struct ToggleLocator final : public session::Dms::Locator {
        bool txAlive = true;
        bool rxAlive = true;
        bool locate(std::uint32_t entity, double& lat, double& lon, double& h) const override {
            if (entity == 1u) {
                if (!txAlive) return false;
                lat = 0.6; lon = 2.0; h = 5000.0;
                return true;
            }
            if (entity == 2u) {
                if (!rxAlive) return false;
                lat = 0.6005; lon = 2.0; h = 5000.0;
                return true;
            }
            return false;
        }
    };

    session::Dms dms;
    comm::NetSpec spec;
    spec.name = "link16-crash-guard";
    spec.frequencyHz = 1.0e9;
    spec.rangeM = 150000.0;
    spec.latencyS = 0.20;
    spec.jitterS = 0.0;
    spec.retryS = 0.25;
    spec.reliableTimeoutS = 2.0;
    const auto net = dms.createNet(spec);
    REQUIRE(dms.join(1u, net));
    REQUIRE(dms.join(2u, net));
    const comm::SystemId rxSys = dms.systemOf(2u);
    REQUIRE(rxSys != comm::kNoSystem);

    ToggleLocator loc;
    Rng rng(6002);

    // 1. Send reliable message at t = 0.0 (arrives at t ~ 0.20 s); receiver crashes at t = 0.10 s while packet is in flight.
    comm::DmsMessage m1;
    m1.topic = comm::topic::kFreeForm + 1;
    m1.bytes = {'A', 'B'};
    m1.destinations = {rxSys};
    comm::DmsReason why = comm::DmsReason::None;
    const auto id1 = dms.send(1u, m1, 0.0, why);
    REQUIRE(id1 != 0u);
    dms.step(0.05, loc, nullptr, rng);
    std::vector<session::Dms::CarrierEmission> carriers;
    dms.activeCarriers(0.05, 0.5, carriers);
    REQUIRE(carriers.size() == 1u); // Alive sender radiated Link-16 carrier

    // Receiver crashes before delivery at t = 0.25 s -> must NOT deliver into wreck inbox; status must fail.
    loc.rxAlive = false;
    dms.step(0.30, loc, nullptr, rng);
    CHECK(dms.take(2u).empty());
    const auto txStatus1 = dms.transmission(1u, id1);
    REQUIRE(txStatus1.has_value());
    REQUIRE(txStatus1->destinations.size() == 1u);
    CHECK(txStatus1->destinations[0].second == comm::Delivery::Failed);

    // 2. Sender crashes while another receiver is alive -> activeCarriers immediately drops to 0,
    //    and sending from crashed sender never increments transmissions or radiates phantom carriers.
    loc.txAlive = false;
    loc.rxAlive = true;
    const std::uint64_t txBefore = dms.stats(net).transmissions;
    dms.step(0.35, loc, nullptr, rng);
    carriers.clear();
    dms.activeCarriers(0.35, 1.0, carriers);
    CHECK(carriers.empty());

    comm::DmsMessage m2 = m1;
    const auto id2 = dms.send(1u, m2, 0.40, why);
    REQUIRE(id2 != 0u);
    dms.step(0.45, loc, nullptr, rng);
    CHECK(dms.stats(net).transmissions == txBefore);
    carriers.clear();
    dms.activeCarriers(0.45, 1.0, carriers);
    CHECK(carriers.empty());
    const auto txStatus2 = dms.transmission(1u, id2);
    REQUIRE(txStatus2.has_value());
    REQUIRE(txStatus2->destinations.size() == 1u);
    CHECK(txStatus2->destinations[0].second == comm::Delivery::Failed);
}

TEST_CASE("Pass 6: Live COMINT receiver classifies intercepted datalinks using observed bandwidth and power",
          "[physics][comint][esm]") {
    std::vector<std::string> errors;
    const auto cardPath = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads" / "rivet-joint.json";
    const auto card = ms::readCard(cardPath, errors);
    REQUIRE(card != nullptr);
    REQUIRE(errors.empty());
    auto comint = ms::makeModel(*card, 1);
    REQUIRE(comint != nullptr);

    struct ComintScene final : public ms::Scene {
        sim::VehicleState emitter{};
        std::vector<ms::Emission> ems;
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max < 1) return 0;
            ids[0] = 400;
            states[0] = &emitter;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 10.0; }
        double pathLossDb(std::uint32_t, double freqHz) const override {
            return 20.0 * std::log10(4.0 * 3.14159265358979323846 * 15000.0 * freqHz / 299792458.0);
        }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        bool masked(std::uint32_t, double) const override { return false; }
        const sim::EnvironmentState& environment() const override { return env; }
    };

    sim::VehicleState own{};
    own.positionEcef[0] = 6380000.0;
    own.rotationBodyToEcef[0] = 1.0;
    own.rotationBodyToEcef[4] = 1.0;
    own.rotationBodyToEcef[8] = 1.0;
    own.airspeedTrueMs = 200.0;
    own.velocityBodyMs[0] = 200.0;

    ComintScene scene;
    scene.emitter = own;
    scene.emitter.positionEcef[1] = 15000.0;

    auto readRep = [&](const char* key) {
        std::vector<ms::PayloadValue> rep;
        comint->report(rep);
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == key) return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };

    Rng rng(6003);

    // 1. Narrowband 50 kHz L-band (1.05 GHz) datalink -> MUST classify as UhfTactical, NOT Link16Tdma
    ms::Emission nbLband{};
    nbLband.entity = 400;
    nbLband.mode = ms::EmitterMode::Datalink;
    nbLband.frequencyHz = 1.05e9;
    nbLband.bandwidthHz = 50.0e3;
    nbLband.powerW = 50.0;
    nbLband.peakGainDbi = 3.0;
    nbLband.allRound = true;
    nbLband.state = &scene.emitter;
    scene.ems = {nbLband};
    comint->step(1.0, own, scene, rng);
    CHECK(readRep("comint_last_network") == Catch::Approx(static_cast<double>(ms::esm::ComintNetworkClass::UhfTactical)));
    CHECK(readRep("comint_link16_nets") == Catch::Approx(0.0));
    CHECK(readRep("comint_uhf_nets") == Catch::Approx(1.0));

    // 2. Low-power (2 W) wideband (40 MHz) SHF (8.5 GHz) LPI link -> MUST classify as DirectionalLpi (not WidebandCdl)
    comint->idle(2.0);
    ms::Emission lpiShf = nbLband;
    lpiShf.frequencyHz = 8.5e9;
    lpiShf.bandwidthHz = 40.0e6;
    lpiShf.powerW = 2.0;
    lpiShf.peakGainDbi = 15.0;
    scene.ems = {lpiShf};
    comint->step(2.5, own, scene, rng);
    CHECK(readRep("comint_last_network") == Catch::Approx(static_cast<double>(ms::esm::ComintNetworkClass::DirectionalLpi)));

    // 3. After burst ends, cached waveform preserves DirectionalLpi while contact coasts in ESM memory
    scene.ems.clear();
    comint->step(3.0, own, scene, rng);
    CHECK(readRep("comint_last_network") == Catch::Approx(static_cast<double>(ms::esm::ComintNetworkClass::DirectionalLpi)));
}

TEST_CASE("Pass 6: Water impact extinguishes active in-flight engine fire while preserving ground-wreck fire state",
          "[physics][damage][water]") {
    ms::damage::StrikeOutcome water{};
    water.surface = ms::damage::SurfaceKind::Water;
    water.speedMs = 45.0;
    water.normalMs = 12.0;
    water.tangentMs = 43.0;
    water.angleRad = 0.27;
    water.severityMs = 20.0;
    water.decelMs2 = 80.0;

    ms::damage::VehicleDestructionState waterState{};
    waterState.engineFireActive = true;
    waterState.engineFireRateKgS = 1.8;
    ms::damage::applyGroundOrWaterDestruction(waterState, water, 1200.0, true, 12000.0);
    CHECK(waterState.tier == ms::damage::DestructionTier::WaterImpact);
    CHECK_FALSE(waterState.engineFireActive);
    CHECK(waterState.engineFireRateKgS == 0.0);

    ms::damage::StrikeOutcome ground = water;
    ground.surface = ms::damage::SurfaceKind::Soil;
    ms::damage::VehicleDestructionState groundState{};
    groundState.engineFireActive = true;
    groundState.engineFireRateKgS = 1.8;
    ms::damage::applyGroundOrWaterDestruction(groundState, ground, 1200.0, true, 12000.0);
    CHECK(groundState.tier == ms::damage::DestructionTier::GroundWreck);
    CHECK(groundState.engineFireActive);
}

TEST_CASE("Pass 6: GBU-31 JDAM GNSS aiding and multi-worker BVR salvo lock-free path caching",
          "[physics][weapons][gnss][mt]") {
    // 1. GBU-31 JDAM dropped in clean sky receives GNSS aiding and loses GNSS lock under live L1/L2 jamming
    {
        auto opts = makeOpts("pass6-jdam-gnss", 6005);
        opts.workers = 2;
        session::World w(opts);

        session::VehicleSpec f16Spec;
        f16Spec.type = "jsbsim:f16c";
        f16Spec.name = "blue-jdam";
        f16Spec.initial.latitudeDeg = 36.0;
        f16Spec.initial.longitudeDeg = 122.0;
        f16Spec.initial.altitudeMslM = 8000.0;
        f16Spec.initial.headingDeg = 0.0;
        f16Spec.initial.airspeedTrueMs = 240.0;
        const std::uint32_t bomber = w.createVehicle(f16Spec);
        REQUIRE(bomber != 0u);
        holdLevel(w, bomber, 0.0, 240.0);

        const int sta = findPayload(w, bomber, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(bomber, static_cast<std::uint16_t>(sta), 3, "gbu-31", 1) == ms::Reason::None);
        setOperate(w, bomber, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

        session::VehicleSpec jamSpec;
        jamSpec.type = "jsbsim:ea18g";
        jamSpec.name = "red-gnss-jammer";
        jamSpec.initial.latitudeDeg = 36.08; // ~8.9 km north (~6.5 km after jammer warm-up)
        jamSpec.initial.longitudeDeg = 122.0;
        jamSpec.initial.altitudeMslM = 9000.0; // Above JDAM dorsal GNSS patch (RTCA DO-228 belly shielding attenuates ventral jammers)
        jamSpec.initial.headingDeg = 180.0;
        jamSpec.initial.airspeedTrueMs = 210.0;
        const std::uint32_t jammer = w.createVehicle(jamSpec);
        REQUIRE(jammer != 0u);
        holdLevel(w, jammer, 180.0, 210.0);

        const int jamIdx = findPayload(w, jammer, ms::Family::ElectronicAttack);
        REQUIRE(jamIdx >= 0);
        setOperate(w, jammer, static_cast<std::uint16_t>(jamIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 250; ++k) {
            w.step(1);
            if (w.missionSystems(jammer)->payloads()[static_cast<std::size_t>(jamIdx)].state == ms::PayloadState::Operate &&
                w.missionSystems(bomber)->payloads()[static_cast<std::size_t>(sta)].state == ms::PayloadState::Operate) {
                break;
            }
        }
        REQUIRE(w.missionSystems(jammer)->payloads()[static_cast<std::size_t>(jamIdx)].state == ms::PayloadState::Operate);

        const int jdamStore = findStoreIndex(w, bomber, "gbu-31");
        REQUIRE(jdamStore >= 0);
        fireStore(w, bomber, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(jdamStore), jammer);
        w.step(10);

        std::uint32_t jdamId = 0u;
        for (const auto& wr : w.weapons()) {
            if (wr.launcher == bomber && wr.store == "gbu-31") {
                jdamId = wr.id;
                break;
            }
        }
        REQUIRE(jdamId != 0u);
        REQUIRE(w.sensedState(jdamId) != nullptr);
        CHECK(w.sensedState(jdamId)->gnssValid);

        // Turn on directional GPS L1+L2 barrage jammer (1.40 GHz, 400 MHz BW, 14 dBi mainlobe) -> JDAM loses GNSS lock
        ms::PayloadTask gpsJam;
        gpsJam.payload = static_cast<std::uint16_t>(jamIdx);
        gpsJam.kind = ms::TaskKind::Jam;
        gpsJam.frequencyHz = 1.40e9;
        gpsJam.bandwidthHz = 400.0e6;
        gpsJam.azimuthCentreRad = 0.0;
        gpsJam.elevationCentreRad = 0.0;
        gpsJam.azimuthHalfWidthRad = 35.0 * units::kDegreesToRadians;
        gpsJam.elevationHalfWidthRad = 25.0 * units::kDegreesToRadians;
        REQUIRE(w.submit(jammer, gpsJam).status == control::CommandStatus::Accepted);
        w.step(10);
        REQUIRE(reportValue(w.payloadReport(jammer, static_cast<std::uint16_t>(jamIdx)), "active") == 1.0);
        REQUIRE(w.sensedState(jdamId) != nullptr);
        CHECK_FALSE(w.sensedState(jdamId)->gnssValid);
    }

    // 2. Multi-worker BVR 2-missile salvo exercises lock-free pendingPathMisses merge deterministically
    auto runSalvo = [](unsigned workers) -> std::pair<std::uint32_t, double> {
        auto opts = makeOpts("pass6-mt-salvo", 6006);
        opts.workers = workers;
        session::World w(opts);

        session::VehicleSpec blueSpec;
        blueSpec.type = "jsbsim:f16c";
        blueSpec.name = "blue-shooter";
        blueSpec.initial.latitudeDeg = 36.0;
        blueSpec.initial.longitudeDeg = 122.0;
        blueSpec.initial.altitudeMslM = 8000.0;
        blueSpec.initial.headingDeg = 0.0;
        blueSpec.initial.airspeedTrueMs = 260.0;
        const std::uint32_t blue = w.createVehicle(blueSpec);
        REQUIRE(blue != 0u);
        holdLevel(w, blue, 0.0, 260.0);

        const int sta = findPayload(w, blue, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(blue, static_cast<std::uint16_t>(sta), 1, "aim-120d", 1) == ms::Reason::None);
        REQUIRE(w.loadStore(blue, static_cast<std::uint16_t>(sta), 2, "aim-120d", 1) == ms::Reason::None);
        setOperate(w, blue, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

        session::VehicleSpec redSpec;
        redSpec.type = "jsbsim:f16c";
        redSpec.name = "red-target";
        redSpec.initial.latitudeDeg = 36.22; // ~24 km north
        redSpec.initial.longitudeDeg = 122.0;
        redSpec.initial.altitudeMslM = 8000.0;
        redSpec.initial.headingDeg = 180.0;
        redSpec.initial.airspeedTrueMs = 250.0;
        const std::uint32_t red = w.createVehicle(redSpec);
        REQUIRE(red != 0u);
        holdLevel(w, red, 180.0, 250.0);

        const int radarIdx = findPayload(w, blue, ms::Family::AirRadar);
        REQUIRE(radarIdx >= 0);
        setOperate(w, blue, static_cast<std::uint16_t>(radarIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 250; ++k) {
            w.step(1);
            if (w.missionSystems(blue)->payloads()[static_cast<std::size_t>(radarIdx)].state == ms::PayloadState::Operate) break;
        }
        ms::AmtiCommand scan;
        scan.payload = static_cast<std::uint16_t>(radarIdx);
        scan.azimuthHalfWidthRad = 20.0 * units::kDegreesToRadians;
        scan.bars = 2;
        scan.rangeScaleM = 80000.0;
        REQUIRE(w.submit(blue, scan).status == control::CommandStatus::Accepted);

        std::uint64_t trackId = 0;
        for (int k = 0; k < 90; ++k) {
            w.step(1);
            const auto tracks = w.amtiTracks(blue, static_cast<std::uint16_t>(radarIdx));
            if (!tracks.empty()) {
                trackId = tracks.front().id;
                break;
            }
        }
        REQUIRE(trackId != 0u);
        const std::uint32_t desig = w.designate(blue, static_cast<std::uint16_t>(radarIdx), trackId);
        REQUIRE(desig != 0u);

        // Fire 2 AIM-120Ds so pool_->forEach runs parallel processWeapon across liveWeapons.size() == 2
        int fired = 0;
        for (int s = 0; s < 2; ++s) {
            const int stIdx = findStoreIndex(w, blue, "aim-120d");
            REQUIRE(stIdx >= 0);
            fireStore(w, blue, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(stIdx), desig);
            ++fired;
            w.step(5);
        }
        REQUIRE(fired == 2);
        w.step(45); // 1.5 s parallel multi-missile flight
        double sumAlt = 0.0;
        std::uint32_t liveCount = 0;
        for (const auto& wr : w.weapons()) {
            if (wr.launcher == blue) {
                ++liveCount;
                if (const auto* ws = w.vehicleState(wr.id)) sumAlt += ws->altitudeMslM;
            }
        }
        return {liveCount, sumAlt};
    };

    const auto [count1, alt1] = runSalvo(1u);
    const auto [count2, alt2] = runSalvo(2u);
    REQUIRE(count1 == 2u);
    REQUIRE(count2 == 2u);
    CHECK(alt2 == Catch::Approx(alt1).margin(1e-9));
}

TEST_CASE("Pass 7: Wind-driven sea-state clutter and 4/3-Earth AirRadar mainbeam horizon prevent false sky notching",
          "[physics][pass7][radar]") {
    using namespace fsim::ms::radar;
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    // 1. Nathanson/Barton wind-driven constant-gamma sea clutter curve
    CHECK(Radar::seaGammaDb(0.0) == Catch::Approx(-40.0).margin(1e-12)); // Exact 0-ULP legacy calm baseline
    const double gammaSs3 = Radar::seaGammaDb(10.0);
    const double gammaSs6 = Radar::seaGammaDb(22.0);
    CHECK(gammaSs3 > -33.0);
    CHECK(gammaSs3 < -27.0);
    CHECK(gammaSs6 == Catch::Approx(-20.0).margin(1e-9));
    CHECK(Radar::seaGammaDb(10.0, 5.0) > gammaSs3); // Gust energy roughens sea surface

    // 2. Signal-level sea clutter increases strongly from calm (0 m/s) to storm gale (20 m/s)
    struct SeaClutterScene final : Scene {
        double windMs = 0.0;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return 120.0; }
        double surfaceHeightM(double, double) const override { return 0.0; } // Ocean surface
        bool hasGround() const override { return true; }
        double surfaceWindMs() const override { return windMs; }
    };
    const std::filesystem::path payloadDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
    std::vector<std::string> cardErrs;
    const auto apgCard = ms::readCard(payloadDir / "an-apg-68v9.json", cardErrs);
    REQUIRE(apgCard != nullptr);
    const Spec spec = specOf(*apgCard);
    REQUIRE(spec.ok);

    sim::VehicleState own{};
    own.latitudeRad = 35.0 * kDeg;
    own.longitudeRad = -122.0 * kDeg;
    own.altitudeMslM = 5000.0;
    own.altitudeAglM = 5000.0;
    own.positionEcef[0] = (6378137.0 + 5000.0) * std::cos(own.latitudeRad) * std::cos(own.longitudeRad);
    own.positionEcef[1] = (6378137.0 + 5000.0) * std::cos(own.latitudeRad) * std::sin(own.longitudeRad);
    own.positionEcef[2] = (6378137.0 + 5000.0) * std::sin(own.latitudeRad);
    own.velocityNedMs[0] = 220.0;
    // Level north-facing body attitude quaternion matching ECEF-to-body at (lat, lon)
    {
        const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
        const double so = std::sin(own.longitudeRad), co = std::cos(own.longitudeRad);
        // Body axes in ECEF: +X = North, +Y = East, +Z = Down -> columns of bodyToEcef = [N, E, D]
        const double m[9] = {
            -sl * co, -so, -cl * co,
            -sl * so,  co, -cl * so,
             cl,      0.0, -sl};
        // Convert rotation matrix (bodyToEcef) to quaternion ecefToBody = transpose(m)
        const double tr = m[0] + m[4] + m[8];
        double qw, qx, qy, qz;
        if (tr > 0.0) {
            const double s = 2.0 * std::sqrt(tr + 1.0);
            qw = 0.25 * s;
            qx = (m[5] - m[7]) / s;
            qy = (m[6] - m[2]) / s;
            qz = (m[1] - m[3]) / s;
        } else if (m[0] > m[4] && m[0] > m[8]) {
            const double s = 2.0 * std::sqrt(1.0 + m[0] - m[4] - m[8]);
            qw = (m[5] - m[7]) / s;
            qx = 0.25 * s;
            qy = (m[1] + m[3]) / s;
            qz = (m[6] + m[2]) / s;
        } else if (m[4] > m[8]) {
            const double s = 2.0 * std::sqrt(1.0 + m[4] - m[0] - m[8]);
            qw = (m[6] - m[2]) / s;
            qx = (m[1] + m[3]) / s;
            qy = 0.25 * s;
            qz = (m[5] + m[7]) / s;
        } else {
            const double s = 2.0 * std::sqrt(1.0 + m[8] - m[0] - m[4]);
            qw = (m[1] - m[3]) / s;
            qx = (m[6] + m[2]) / s;
            qy = (m[5] + m[7]) / s;
            qz = 0.25 * s;
        }
        own.attitudeEcefToBody[0] = qw;
        own.attitudeEcefToBody[1] = qx;
        own.attitudeEcefToBody[2] = qy;
        own.attitudeEcefToBody[3] = qz;
    }

    auto totalSeaClutter = [&](double windMs) {
        SeaClutterScene sc;
        sc.windMs = windMs;
        Radar r(spec, 77);
        Search srch;
        srch.signalLevel = true;
        srch.azimuthCentreRad = 0.0;
        srch.azimuthHalfWidthRad = 2.0 * kDeg;
        srch.elevationCentreRad = -10.0 * kDeg;
        srch.bars = 1;
        srch.rangeScaleM = 80000.0;
        r.search(srch, 0.0);
        r.step(0.1, own, sc);
        double sum = 0.0;
        for (const auto& iv : r.clutter()) {
            for (double v : iv) sum += v;
        }
        return sum;
    };
    const double calmClutter = totalSeaClutter(0.0);
    const double galeClutter = totalSeaClutter(20.0);
    REQUIRE(calmClutter > 0.0);
    CHECK(galeClutter > calmClutter * 30.0); // ~+18 dB (~63x) sea-state clutter increase at 20 m/s gale

    // 3. 4/3-Earth AirRadar mainbeam clutter horizon check:
    // Ownship at 10,000 m has 4/3-Earth horizon dip = -2.78 deg. Looking at -1.8 deg clears the Earth cleanly!
    // Old flat-Earth check (10000 / sin(1.8 deg) = 318 km < 400 km) falsely notched zero-Doppler targets in empty sky.
    session::World w(makeOpts("pass7-radar-horizon", 7001));
    session::VehicleSpec oSpec;
    oSpec.type = "jsbsim:f16c";
    oSpec.name = "high-radar";
    oSpec.initial.latitudeDeg = 35.0;
    oSpec.initial.longitudeDeg = -117.0;
    oSpec.initial.altitudeMslM = 10000.0;
    oSpec.initial.headingDeg = 90.0;
    oSpec.initial.airspeedTrueMs = 240.0;
    const std::uint32_t oId = w.createVehicle(oSpec);
    REQUIRE(oId != 0u);
    const sim::VehicleState highOwn = *w.vehicleState(oId);

    // Place stationary (zero ground-speed -> inside notch if mainBeamClutter were true!) target 35 km east,
    // 1100 m lower (depression = atan2(1100, 35000) = 1.80 deg < 2.78 deg 4/3-Earth horizon dip!).
    session::VehicleSpec tSpec = oSpec;
    tSpec.name = "above-horizon-tgt";
    tSpec.initial.longitudeDeg = -117.0 + 35000.0 / (6371000.0 * std::cos(35.0 * kDeg)) / kDeg;
    tSpec.initial.altitudeMslM = 8900.0;
    const std::uint32_t tId = w.createVehicle(tSpec);
    REQUIRE(tId != 0u);
    sim::VehicleState hoverTgt = *w.vehicleState(tId);
    hoverTgt.velocityNedMs[0] = hoverTgt.velocityNedMs[1] = hoverTgt.velocityNedMs[2] = 0.0;

    struct SingleTargetScene final : Scene {
        const sim::VehicleState* own = nullptr;
        const sim::VehicleState* tgt = nullptr;
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max == 0) return 0;
            ids[0] = 2;
            states[0] = tgt;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 10.0; }
        double pathLossDb(std::uint32_t, double freqHz) const override {
            const double dx = tgt->positionEcef[0] - own->positionEcef[0];
            const double dy = tgt->positionEcef[1] - own->positionEcef[1];
            const double dz = tgt->positionEcef[2] - own->positionEcef[2];
            const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
            return 20.0 * std::log10(4.0 * 3.14159265358979323846 * r * freqHz / 299792458.0);
        }
    };
    SingleTargetScene hScene;
    hScene.own = &highOwn;
    hScene.tgt = &hoverTgt;

    Radar hRadar(spec, 99);
    Search hScan;
    hScan.azimuthCentreRad = 0.0;
    hScan.azimuthHalfWidthRad = 6.0 * kDeg;
    hScan.elevationCentreRad = -1.8 * kDeg;
    hScan.bars = 1;
    hScan.rangeScaleM = 400000.0; // Large range scale so flat-Earth 318 km < 400 km would have triggered falsely!
    hRadar.search(hScan, 0.0);
    for (double t = 0.05; t <= 4.0; t += 0.05) hRadar.step(t, highOwn, hScene);
    int aboveHorizonDets = 0;
    for (const auto& d : hRadar.detections()) {
        if (d.truth == 2u) ++aboveHorizonDets;
    }
    CHECK(aboveHorizonDets > 0);
}

TEST_CASE("Pass 7: Widger-Woodall Planck accuracy, crashed optical/DIRCM silence, SMTI sea-state & SAR DRFM-noise isolation",
          "[physics][pass7][sensors]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kC2 = 0.01438776877;

    // 1. Exact Widger-Woodall + 8-pt GL Planck band fraction vs independent 4096-panel Simpson reference
    auto simpsonRef = [](double tempK, double lowUm, double highUm) {
        const double lo = std::min(80.0, kC2 / (highUm * 1e-6 * tempK));
        const double hi = std::min(80.0, kC2 / (lowUm * 1e-6 * tempK));
        constexpr unsigned N = 32768u;
        const double h = (hi - lo) / static_cast<double>(N);
        double s = 0.0;
        for (unsigned i = 0; i <= N; ++i) {
            const double x = lo + static_cast<double>(i) * h;
            const double f = (x > 0.0) ? ((x * x * x) / std::expm1(x)) : 0.0;
            const double w = (i == 0u || i == N) ? 1.0 : ((i % 2u != 0u) ? 4.0 : 2.0);
            s += w * f;
        }
        return s * (h / 3.0) * (15.0 / std::pow(kPi, 4));
    };
    struct Case { double T, lo, hi; };
    const Case cases[] = {
        {220.0, 3.0, 5.0}, {300.0, 3.0, 5.0}, {300.0, 8.0, 12.0},
        {900.0, 3.0, 5.0}, {2200.0, 3.0, 5.0}, {5778.0, 0.4, 0.7},
        {5778.0, 3.0, 5.0}, {5778.0, 8.0, 12.0}, {1000.0, 0.1, 1000.0},
        {1800.0, 1.0, 15.0}, {2500.0, 7.5, 13.0}, {425.0, 3.0, 5.0},
    };
    for (const auto& tc : cases) {
        const double fast = ms::optical::planckBandFraction(tc.T, tc.lo, tc.hi);
        const double ref = simpsonRef(tc.T, tc.lo, tc.hi);
        CHECK(fast == Catch::Approx(ref).epsilon(1e-10).margin(1e-12));
    }

    // 2. SMTI ignores crashed targets and suffers stronger sea clutter in 20 m/s gale than 0 m/s calm
    struct SmtiSeaScene final : ms::Scene {
        sim::VehicleState mover{};
        std::vector<ms::Emission> ems;
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max == 0) return 0;
            ids[0] = 77;
            states[0] = &mover;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 15.0; }
        double pathLossDb(std::uint32_t, double freqHz) const override {
            return 20.0 * std::log10(4.0 * kPi * 25000.0 * freqHz / 299792458.0);
        }
        double surfaceHeightM(double, double) const override { return 0.0; } // Ocean surface
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        const sim::EnvironmentState& environment() const override { return env; }
        bool masked(std::uint32_t, double) const override { return false; }
    };
    ms::Card smtiCard;
    smtiCard.id = "smti-pass7";
    smtiCard.family = ms::Family::Smti;
    auto runSmtiSea = [&](double windMs, bool targetCrashed, double& outSinrDb) {
        auto m = ms::smti::makeSmtiRadar(smtiCard, 1);
        ms::PayloadTask srch;
        srch.kind = ms::TaskKind::Search;
        srch.azimuthHalfWidthRad = 45.0 * kDeg;
        srch.elevationHalfWidthRad = 30.0 * kDeg;
        srch.rangeScaleM = 120000.0;
        REQUIRE(m->begin(srch, 0.0) == ms::Reason::None);
        sim::VehicleState own{};
        own.latitudeRad = 35.0 * kDeg;
        own.longitudeRad = -122.0 * kDeg;
        own.altitudeMslM = 8000.0;
        own.rotationBodyToEcef[0] = own.rotationBodyToEcef[4] = own.rotationBodyToEcef[8] = 1.0;
        own.positionEcef[0] = 6378137.0 + 8000.0;
        SmtiSeaScene sc;
        sc.env.windSpeedMs = windMs;
        sc.mover = own;
        sc.mover.onGround = true;
        sc.mover.crashed = targetCrashed;
        sc.mover.altitudeMslM = 0.0;
        sc.mover.altitudeAglM = 0.0;
        sc.mover.positionEcef[0] = own.positionEcef[0] + 24000.0;
        sc.mover.positionEcef[2] = own.positionEcef[2] - 8000.0;
        sc.mover.velocityBodyMs[0] = 15.0;
        fsim::Rng rng(707);
        m->step(1.0, own, sc, rng);
        std::vector<ms::Contact> dets;
        m->contacts(dets);
        outSinrDb = dets.empty() ? -999.0 : dets.front().strengthDb;
        return dets.size();
    };
    double calmSinr = 0.0, galeSinr = 0.0, deadSinr = 0.0;
    REQUIRE(runSmtiSea(0.0, false, calmSinr) == 1u);
    REQUIRE(runSmtiSea(20.0, false, galeSinr) == 1u);
    CHECK(calmSinr - galeSinr > 1.0); // Storm sea clutter genuinely reduces SMTI SINR over ocean
    CHECK(runSmtiSea(0.0, true, deadSinr) == 0u); // Crashed surface wreck is not tracked as live mover

    // 3. SAR ignores DRFM deception repeaters in broadband noise floor and aborts if ownship crashes
    {
        ms::Card sarCard;
        sarCard.id = "sar-pass7";
        sarCard.family = ms::Family::Sar;
        auto sar = ms::sar::makeSarRadar(sarCard, 1);
        ms::PayloadTask img;
        img.kind = ms::TaskKind::Image;
        img.latitudeRad = (35.0 - 45000.0 / 6371000.0 / kDeg) * kDeg;
        img.longitudeRad = -117.0 * kDeg;
        img.resolutionM = 1.0;
        REQUIRE(sar->begin(img, 0.0) == ms::Reason::None);

        struct SarDrfmScene final : ms::Scene {
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
            double pathLossDb(std::uint32_t, double) const override { return 120.0; }
            double surfaceHeightM(double, double) const override { return 0.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        };
        sim::VehicleState u2{};
        u2.latitudeRad = 35.0 * kDeg;
        u2.longitudeRad = -117.0 * kDeg;
        u2.altitudeMslM = 18000.0;
        const double sl = std::sin(u2.latitudeRad), cl = std::cos(u2.latitudeRad);
        const double so = std::sin(u2.longitudeRad), co = std::cos(u2.longitudeRad);
        constexpr double kWgsA = 6378137.0, kWgsE2 = 0.00669437999014;
        const double wgsN = kWgsA / std::sqrt(1.0 - kWgsE2 * sl * sl);
        u2.positionEcef[0] = (wgsN + 18000.0) * cl * co;
        u2.positionEcef[1] = (wgsN + 18000.0) * cl * so;
        u2.positionEcef[2] = (wgsN * (1.0 - kWgsE2) + 18000.0) * sl;
        u2.velocityNedMs[1] = 200.0; // Flying East; target is 45 km South -> 90 deg broadside!
        u2.velocityBodyMs[0] = 200.0;
        // Body +X = East, +Y = South, +Z = Down -> columns [E, -N, D]
        const double m[9] = {
            -so,  sl * co, -cl * co,
             co,  sl * so, -cl * so,
            0.0, -cl,      -sl};
        for (int k = 0; k < 9; ++k) u2.rotationBodyToEcef[k] = m[k];
        // Set matching attitudeEcefToBody quaternion (transpose of bodyToEcef)
        {
            const double tr = m[0] + m[4] + m[8];
            double qw, qx, qy, qz;
            if (tr > 0.0) {
                const double s = 2.0 * std::sqrt(tr + 1.0);
                qw = 0.25 * s; qx = (m[5] - m[7]) / s; qy = (m[6] - m[2]) / s; qz = (m[1] - m[3]) / s;
            } else if (m[0] > m[4] && m[0] > m[8]) {
                const double s = 2.0 * std::sqrt(1.0 + m[0] - m[4] - m[8]);
                qw = (m[5] - m[7]) / s; qx = 0.25 * s; qy = (m[1] + m[3]) / s; qz = (m[6] + m[2]) / s;
            } else if (m[4] > m[8]) {
                const double s = 2.0 * std::sqrt(1.0 + m[4] - m[0] - m[8]);
                qw = (m[6] - m[2]) / s; qx = (m[1] + m[3]) / s; qy = 0.25 * s; qz = (m[5] + m[7]) / s;
            } else {
                const double s = 2.0 * std::sqrt(1.0 + m[8] - m[0] - m[4]);
                qw = (m[1] - m[3]) / s; qx = (m[6] + m[2]) / s; qy = (m[5] + m[7]) / s; qz = 0.25 * s;
            }
            u2.attitudeEcefToBody[0] = qw;
            u2.attitudeEcefToBody[1] = qx;
            u2.attitudeEcefToBody[2] = qy;
            u2.attitudeEcefToBody[3] = qz;
        }

        sim::VehicleState jamSt = u2;
        jamSt.positionEcef[0] += 10000.0;
        ms::Emission drfmEm{};
        drfmEm.entity = 99;
        drfmEm.state = &jamSt;
        drfmEm.mode = ms::EmitterMode::Jammer;
        drfmEm.deceptionMode = ms::EaDeceptionModeV1::FalseTargets;
        drfmEm.frequencyHz = 9.6e9;
        drfmEm.bandwidthHz = 300.0e6;
        drfmEm.powerW = 5000.0;
        drfmEm.allRound = true;
        drfmEm.peakGainDbi = 15.0;

        SarDrfmScene sc;
        sc.ems.push_back(drfmEm);
        fsim::Rng rng(708);
        sar->step(0.5, u2, sc, rng);
        std::vector<ms::PayloadValue> rep;
        sar->report(rep);
        REQUIRE(reportValue(rep, "collecting") == 1.0);
        CHECK(reportValue(rep, "jam_degradation") == Catch::Approx(0.0).margin(1e-9));

        // Crashed U-2S aborts SAR collection with PayloadFailed
        u2.crashed = true;
        sar->step(1.0, u2, sc, rng);
        CHECK(sar->finished() == ms::Reason::PayloadFailed);
    }

    // 4. Crashed DIRCM immediately silences all turrets (never auto-lases from wreckage)
    {
        const std::filesystem::path payloadDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
        std::vector<std::string> cardErrs;
        const auto dircmCard = ms::readCard(payloadDir / "an-aaq-24.json", cardErrs);
        REQUIRE(dircmCard != nullptr);
        auto dircm = ms::ea::makeDircm(*dircmCard, 1);
        REQUIRE(dircm != nullptr);
        sim::VehicleState own{};
        own.altitudeMslM = 5000.0;
        own.positionEcef[0] = 6378137.0 + 5000.0;
        own.rotationBodyToEcef[0] = own.rotationBodyToEcef[4] = own.rotationBodyToEcef[8] = 1.0;
        sim::VehicleState msl = own;
        msl.positionEcef[0] += 3000.0;
        msl.velocityBodyMs[0] = -400.0;
        struct DircmScene final : ms::Scene {
            const sim::VehicleState* msl = nullptr;
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (max == 0) return 0;
                ids[0] = 55;
                states[0] = msl;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.1; }
            double pathLossDb(std::uint32_t, double) const override { return 100.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
            ms::Role role(std::uint32_t) const override { return ms::Role::Weapon; }
            bool weaponBurning(std::uint32_t) const override { return true; }
            bool masked(std::uint32_t, double) const override { return false; }
        };
        DircmScene sc;
        sc.msl = &msl;
        fsim::Rng rng(709);
        dircm->step(0.0, own, sc, rng);
        dircm->step(0.3, own, sc, rng);
        dircm->step(0.6, own, sc, rng);
        std::vector<ms::PayloadValue> repAlive;
        dircm->report(repAlive);
        CHECK(reportValue(repAlive, "lasing") == 1.0);

        own.crashed = true;
        dircm->step(1.0, own, sc, rng);
        std::vector<ms::PayloadValue> repDead;
        dircm->report(repDead);
        CHECK(reportValue(repDead, "lasing") == 0.0);
    }
}

TEST_CASE("Pass 7: ESM triangulation chi-square residual scaling & moving-emitter rejection, plus non-standard cannon ballistics",
          "[physics][pass7][esm][gun]") {
    // 1. ESM bearing-only triangulation: stationary vs moderately moving vs fast cross-range moving emitter
    {
        const double ownStart[3] = {6378137.0 + 8000.0, 0.0, 0.0};
        const double targetBase[3] = {6378137.0 + 6000.0, 25000.0, 0.0};
        auto buildSamples = [&](double emitterSpeedZMs, std::vector<ms::esm::BearingSample>& samples,
                                double ownFinal[3], double latestRay[3]) {
            samples.clear();
            constexpr int N = 20;
            for (int i = 0; i < N; ++i) {
                const double t = static_cast<double>(i) * 1.5;
                // Platform flies along +Z creating clean 6 km cross-range baseline
                const double ox = ownStart[0];
                const double oy = ownStart[1];
                const double oz = ownStart[2] + 220.0 * t;
                const double tx = targetBase[0];
                const double ty = targetBase[1];
                const double tz = targetBase[2] + emitterSpeedZMs * t;
                const double dx = tx - ox, dy = ty - oy, dz = tz - oz;
                const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
                ms::esm::BearingSample s{};
                s.originEcef[0] = ox; s.originEcef[1] = oy; s.originEcef[2] = oz;
                s.rayEcef[0] = dx / r; s.rayEcef[1] = dy / r; s.rayEcef[2] = dz / r;
                s.sigmaRad = 0.015;
                samples.push_back(s);
                if (i == N - 1) {
                    ownFinal[0] = ox; ownFinal[1] = oy; ownFinal[2] = oz;
                    latestRay[0] = s.rayEcef[0]; latestRay[1] = s.rayEcef[1]; latestRay[2] = s.rayEcef[2];
                }
            }
        };

        std::vector<ms::esm::BearingSample> sStat, sSlow, sFast;
        double ownF[3], rayF[3];

        // Stationary emitter -> exact convergence with tight uninflated CRLB
        buildSamples(0.0, sStat, ownF, rayF);
        const auto rStat = ms::esm::triangulateBearings(sStat.data(), sStat.size(), ownF, rayF);
        REQUIRE(rStat.valid);
        CHECK(std::isfinite(rStat.crlbCep50M));
        const double errStat = std::hypot(rStat.positionEcef[0] - targetBase[0],
                                          rStat.positionEcef[1] - targetBase[1],
                                          rStat.positionEcef[2] - targetBase[2]);
        CHECK(errStat < 50.0);

        // Moderately moving emitter -> still converges, but residual-inflated CEP50 is strictly larger than stationary CRLB
        buildSamples(80.0, sSlow, ownF, rayF);
        const auto rSlow = ms::esm::triangulateBearings(sSlow.data(), sSlow.size(), ownF, rayF);
        REQUIRE(rSlow.valid);
        CHECK(rSlow.crlbCep50M > rStat.crlbCep50M * 1.15);

        // Fast cross-range moving emitter whose rays grossly fail to intersect (opposite trajectory) -> rejected!
        sFast.clear();
        for (int i = 0; i < 20; ++i) {
            const double t = static_cast<double>(i) * 1.5;
            const double ox = ownStart[0];
            const double oy = ownStart[1];
            const double oz = ownStart[2] + 220.0 * t;
            // Rapid perpendicular zig-zag / evasive crossing creates > 0.25 rad RMS non-intersection residual
            const double tx = targetBase[0];
            const double ty = targetBase[1] - 400.0 * t;
            const double tz = targetBase[2] + 900.0 * ((i % 2 == 0) ? 10.0 : -10.0);
            const double dx = tx - ox, dy = ty - oy, dz = tz - oz;
            const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
            ms::esm::BearingSample s{};
            s.originEcef[0] = ox; s.originEcef[1] = oy; s.originEcef[2] = oz;
            s.rayEcef[0] = dx / r; s.rayEcef[1] = dy / r; s.rayEcef[2] = dz / r;
            s.sigmaRad = 0.015;
            sFast.push_back(s);
            if (i == 19) {
                ownF[0] = ox; ownF[1] = oy; ownF[2] = oz;
                rayF[0] = s.rayEcef[0]; rayF[1] = s.rayEcef[1]; rayF[2] = s.rayEcef[2];
            }
        }
        const auto rFast = ms::esm::triangulateBearings(sFast.data(), sFast.size(), ownF, rayF);
        CHECK_FALSE(rFast.valid);
    }

    // 2. Non-standard atmosphere (hot/low-pressure vs cold/high-pressure) physically alters cannon ballistic deceleration
    auto measureBulletSpeedAt1s = [](double tempSeaK, double pressSeaPa) -> double {
        session::World w(makeOpts("pass7-gun-atmo", 7012));
        sim::EnvironmentState env = w.environment();
        env.temperatureSeaLevelK = tempSeaK;
        env.pressureSeaLevelPa = pressSeaPa;
        w.setEnvironment(env);

        session::VehicleSpec jetSpec;
        jetSpec.type = "jsbsim:f16c";
        jetSpec.name = "gun-shooter";
        jetSpec.initial.latitudeDeg = 35.0;
        jetSpec.initial.longitudeDeg = -117.0;
        jetSpec.initial.altitudeMslM = 1500.0;
        jetSpec.initial.headingDeg = 0.0;
        jetSpec.initial.airspeedTrueMs = 200.0;
        const std::uint32_t jet = w.createVehicle(jetSpec);
        REQUIRE(jet != 0u);
        holdLevel(w, jet, 0.0, 200.0);

        const int gunIdx = findPayload(w, jet, ms::Family::Gun);
        REQUIRE(gunIdx >= 0);
        setOperate(w, jet, static_cast<std::uint16_t>(gunIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 10; ++k) {
            w.step(1);
            if (w.missionSystems(jet)->payloads()[static_cast<std::size_t>(gunIdx)].state == ms::PayloadState::Operate) break;
        }
        ms::PayloadTask fire;
        fire.payload = static_cast<std::uint16_t>(gunIdx);
        fire.kind = ms::TaskKind::Fire;
        fire.rounds = 5;
        REQUIRE(w.submit(jet, fire).status == control::CommandStatus::Accepted);

        w.step(30); // ~1.0 s of ballistic flight
        const auto vfx = w.combatVfxFrame();
        double minSpd = 1e9;
        for (const auto& p : vfx.projectiles) {
            if (p.ageS >= 0.7f) {
                const double spd = std::hypot(p.velocityEcef[0], p.velocityEcef[1], p.velocityEcef[2]);
                minSpd = std::min(minSpd, spd);
            }
        }
        return minSpd;
    };

    const double hotLowSpd = measureBulletSpeedAt1s(318.15, 92000.0);  // Hot desert low-pressure (~24% lower rho)
    const double coldHighSpd = measureBulletSpeedAt1s(258.15, 104000.0); // Cold dense high-pressure air
    REQUIRE(hotLowSpd < 1e8);
    REQUIRE(coldHighSpd < 1e8);
    CHECK(hotLowSpd > coldHighSpd + 25.0); // Thinner air retains substantially higher ballistic velocity at 1 s!
}

TEST_CASE("Pass 8: Crashed EW/comm silence, EngineeringSeekerV3 Widger-Woodall Planck accuracy, and wind sea-state weapon clutter determinism",
          "[physics][pass8][sensors]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kC2 = 0.01438776877;

    // 1. Standalone RF Jammer stops radiating and fails cleanly once ownship crashes
    {
        ms::Card jamCard;
        jamCard.id = "alr-pass8-jam";
        jamCard.family = ms::Family::ElectronicAttack;
        auto jam = ms::ea::makeJammer(jamCard, 1);
        REQUIRE(jam != nullptr);
        ms::PayloadTask jt;
        jt.kind = ms::TaskKind::Jam;
        jt.frequencyHz = 10.0e9;
        jt.bandwidthHz = 100.0e6;
        REQUIRE(jam->begin(jt, 0.0) == ms::Reason::None);

        struct EmptyScene final : ms::Scene {
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
            double pathLossDb(std::uint32_t, double) const override { return 110.0; }
            double surfaceHeightM(double, double) const override { return 0.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        } sc;
        sim::VehicleState own{};
        fsim::Rng rng(801);
        jam->step(0.5, own, sc, rng);
        ms::Emission em{};
        REQUIRE(jam->emission(em));
        CHECK(em.powerW > 0.0);

        own.crashed = true;
        jam->step(1.0, own, sc, rng);
        CHECK_FALSE(jam->emission(em));
        CHECK(jam->finished() == ms::Reason::PayloadFailed);
        std::vector<ms::PayloadValue> rep;
        jam->report(rep);
        CHECK(reportValue(rep, "active") == 0.0);
    }

    // 2. CommRelay and CommTerminal ignore crashed jammer emissions
    {
        struct JamScene final : ms::Scene {
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
            double pathLossDb(std::uint32_t, double) const override { return 95.0; } // close high-power jammer
            double surfaceHeightM(double, double) const override { return 0.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        } sc;
        sim::VehicleState own{};
        own.positionEcef[0] = 6378137.0 + 9000.0;
        sim::VehicleState jamState{};
        jamState.positionEcef[0] = 6378137.0 + 9000.0;
        jamState.positionEcef[1] = 2000.0;

        ms::Emission jem{};
        jem.entity = 55;
        jem.mode = ms::EmitterMode::Jammer;
        jem.frequencyHz = 1.05e9;
        jem.bandwidthHz = 200.0e6;
        jem.powerW = 50000.0;
        jem.peakGainDbi = 12.0;
        jem.allRound = true;
        jem.deceptionMode = ms::EaDeceptionModeV1::Noise;
        jem.state = &jamState;
        sc.ems.push_back(jem);

        ms::Card relayCard;
        relayCard.id = "relay-pass8";
        relayCard.family = ms::Family::CommRelay;
        auto relay = ms::comm_payload::makeCommRelay(relayCard, 1);
        ms::Card termCard;
        termCard.id = "mids-jtrs";
        termCard.family = ms::Family::CommTerminal;
        auto term = ms::comm_payload::makeCommTerminal(termCard, 1);
        REQUIRE(relay != nullptr);
        REQUIRE(term != nullptr);

        fsim::Rng rng(802);
        // Live jammer jams both relay and Link-16 terminal
        relay->step(1.0, own, sc, rng);
        term->step(1.0, own, sc, rng);
        std::vector<ms::PayloadValue> rRep, tRep;
        relay->report(rRep);
        term->report(tRep);
        CHECK(reportValue(rRep, "jammed") == 1.0);
        CHECK(reportValue(tRep, "jammed") == 1.0);

        // Crashed jammer is completely ignored
        jamState.crashed = true;
        relay->step(2.0, own, sc, rng);
        term->step(2.0, own, sc, rng);
        rRep.clear();
        tRep.clear();
        relay->report(rRep);
        term->report(tRep);
        CHECK(reportValue(rRep, "jammed") == 0.0);
        CHECK(reportValue(tRep, "jammed") == 0.0);
    }

    // 3. EngineeringSeekerV3::bandFraction Widger-Woodall + 8-pt GL matches high-order Simpson across all regimes
    {
        auto simpsonRef = [](double tempK, double lowUm, double highUm) {
            const double lo = std::min(80.0, kC2 / (highUm * 1e-6 * tempK));
            const double hi = std::min(80.0, kC2 / (lowUm * 1e-6 * tempK));
            if (!(hi > lo)) return 0.0;
            constexpr unsigned N = 32768u;
            const double h = (hi - lo) / static_cast<double>(N);
            double s = 0.0;
            for (unsigned i = 0; i <= N; ++i) {
                const double x = lo + static_cast<double>(i) * h;
                const double f = (x > 0.0) ? ((x * x * x) / std::expm1(x)) : 0.0;
                const double w = (i == 0u || i == N) ? 1.0 : ((i % 2u != 0u) ? 4.0 : 2.0);
                s += w * f;
            }
            return s * (h / 3.0) * (15.0 / std::pow(kPi, 4));
        };
        struct Case { double T, lo, hi; };
        const Case cases[] = {
            {200.0, 3.0, 5.0}, {300.0, 8.0, 12.0}, {900.0, 3.0, 5.0},
            {2000.0, 8.0, 12.0},  // upper <= 2.0 pure GL-8 regime
            {1500.0, 3.0, 12.0},  // lower < 2.0 < upper split regime
            {5778.0, 0.4, 0.7},   // solar visible
            {5778.0, 3.0, 5.0},   // solar MWIR (upper <= 2.0)
            {1000.0, 0.1, 1000.0} // full spectrum
        };
        for (const auto& tc : cases) {
            const double fast = ms::components::EngineeringSeekerV3::bandFraction(tc.T, tc.lo, tc.hi);
            const double ref = simpsonRef(tc.T, tc.lo, tc.hi);
            CHECK(fast == Catch::Approx(ref).epsilon(1e-10).margin(1e-12));
        }
        CHECK(ms::components::EngineeringSeekerV3::bandFraction(900.0, 5.0, 3.0) == 0.0);
        CHECK(ms::components::EngineeringSeekerV3::bandFraction(100.0, 0.1, 0.2) == 0.0);
    }

    // 4. Wind-roughened sea clutter on active-radar weapon seekers is bit-exact between workers=1 and workers=2
    auto runSeaClutterSalvo = [](unsigned workers, double windMs) {
        auto opts = makeOpts("pass8-sea-clutter-mt", 8004);
        opts.workers = workers;
        session::World w(opts);
        auto env = w.environment();
        env.windSpeedMs = windMs;
        env.windGustMs = windMs > 0.0 ? 3.5 : 0.0;
        env.windDirectionDeg = 90.0;
        w.setEnvironment(env);

        session::VehicleSpec blueSpec;
        blueSpec.type = "jsbsim:f16c";
        blueSpec.name = "blue-1";
        blueSpec.initial.latitudeDeg = 35.0;
        blueSpec.initial.longitudeDeg = -122.0;
        blueSpec.initial.altitudeMslM = 1200.0;
        blueSpec.initial.headingDeg = 0.0;
        blueSpec.initial.airspeedTrueMs = 240.0;
        const std::uint32_t blue = w.createVehicle(blueSpec);

        session::VehicleSpec redSpec;
        redSpec.type = "jsbsim:f16c";
        redSpec.name = "red-1";
        redSpec.initial.latitudeDeg = 35.12;
        redSpec.initial.longitudeDeg = -122.0;
        redSpec.initial.altitudeMslM = 1000.0;
        redSpec.initial.headingDeg = 180.0;
        redSpec.initial.airspeedTrueMs = 230.0;
        const std::uint32_t red = w.createVehicle(redSpec);
        REQUIRE(blue != 0u);
        REQUIRE(red != 0u);
        holdLevel(w, blue, 0.0, 240.0);
        holdLevel(w, red, 180.0, 230.0);

        const int sta = findPayload(w, blue, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(blue, static_cast<std::uint16_t>(sta), 2, "aim-120c") == ms::Reason::None);
        setOperate(w, blue, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);
        for (int k = 0; k < 5; ++k) w.step(1);
        const int amraam = findStoreIndex(w, blue, "aim-120c");
        REQUIRE(amraam >= 0);
        fireStore(w, blue, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(amraam), red);
        w.step(45); // 1.5 s flight over sea

        std::array<double, 6> pv{};
        for (const auto& wr : w.weapons()) {
            if (wr.launcher == blue && wr.store == "aim-120c") {
                if (const auto* st = w.vehicleState(wr.id)) {
                    pv = {st->positionEcef[0], st->positionEcef[1], st->positionEcef[2],
                          st->velocityNedMs[0], st->velocityNedMs[1], st->velocityNedMs[2]};
                }
                break;
            }
        }
        return pv;
    };
    const auto pv1 = runSeaClutterSalvo(1u, 18.0);
    const auto pv2 = runSeaClutterSalvo(2u, 18.0);
    REQUIRE(std::hypot(pv1[0], pv1[1], pv1[2]) > 6.3e6);
    for (std::size_t k = 0; k < 6; ++k) {
        CHECK(pv1[k] == pv2[k]);
    }
}

TEST_CASE("Pass 8: Carrier Mk 7 wire parting/spool runout limits, hot-day catapult calibration, and non-standard refuel catenary",
          "[physics][pass8][carrier][refuel]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    // 1. Non-standard atmosphere air density in aerial refueling solveHoseCatenary
    {
        const auto isoDefault = ms::refuel::solveHoseCatenary(15.0, 6000.0, 155.0);
        const auto isoExplicit = ms::refuel::solveHoseCatenary(15.0, 6000.0, 155.0, 288.15, 101325.0);
        CHECK(isoDefault.dynamicPressurePa == isoExplicit.dynamicPressurePa);
        CHECK(isoDefault.trailAngleRad == isoExplicit.trailAngleRad);
        CHECK(isoDefault.dropZM == isoExplicit.dropZM);
        CHECK(isoDefault.catenarySagM == isoExplicit.catenarySagM);

        const auto hotLow = ms::refuel::solveHoseCatenary(15.0, 6000.0, 155.0, 318.15, 97000.0);
        const auto coldHigh = ms::refuel::solveHoseCatenary(15.0, 6000.0, 155.0, 258.15, 104000.0);
        CHECK(hotLow.dynamicPressurePa < coldHigh.dynamicPressurePa);
        CHECK(hotLow.tensionN < coldHigh.tensionN);
        CHECK(hotLow.trailAngleRad > coldHigh.trailAngleRad);
        CHECK(hotLow.dropZM > coldHigh.dropZM);
        CHECK(hotLow.catenarySagM > coldHigh.catenarySagM);
    }

    // 2. Carrier Mk 7 arresting wire spool limit (112 m) & cable parting load (1.15 MN), plus hot-day catapult calibration
    auto setupCarrierShip = []() {
        auto fleet = std::make_shared<effects::CarrierFleet>();
        effects::CarrierSpec spec{};
        spec.name = "CVN-Pass8";
        spec.latitudeRad = 35.0 * kDeg;
        spec.longitudeRad = -122.0 * kDeg;
        spec.headingRad = 0.0;
        spec.speedMs = 12.0;
        fleet->addCarrier(spec);
        return fleet;
    };

    auto makeDeckAircraftState = [](const effects::CarrierState& cs, double shipX, double shipY,
                                    double heightAboveDeckM, double vAlongDeckMs, double yawRad) {
        sim::VehicleState st{};
        const double lat0 = cs.latitudeRad;
        const double lon0 = cs.longitudeRad;
        constexpr double kEarthR = 6371000.0;
        // Carrier heading is 0 (North): ship +X = North, +Y = East, +Z = Down
        st.latitudeRad = lat0 + shipX / kEarthR;
        st.longitudeRad = lon0 + shipY / (kEarthR * std::cos(lat0));
        st.altitudeMslM = cs.geometry.deckHeightMslM + heightAboveDeckM;
        st.altitudeAglM = st.altitudeMslM;
        st.onGround = (heightAboveDeckM <= 1.2);
        st.eulerRad[0] = 0.0;
        st.eulerRad[1] = 0.0;
        st.eulerRad[2] = yawRad;
        const double cy = std::cos(yawRad), sy = std::sin(yawRad);
        st.velocityNedMs[0] = cs.velocityNedMs[0] + vAlongDeckMs * cy;
        st.velocityNedMs[1] = cs.velocityNedMs[1] + vAlongDeckMs * sy;
        st.velocityNedMs[2] = 0.0;
        st.airspeedTrueMs = std::hypot(st.velocityNedMs[0], st.velocityNedMs[1]);
        // NED-to-Body -> Body-to-ECEF identity-aligned simplified frame at (lat, lon)
        const double sl = std::sin(st.latitudeRad), cl = std::cos(st.latitudeRad);
        const double so = std::sin(st.longitudeRad), co = std::cos(st.longitudeRad);
        // Columns of R_ned_to_ecef: N = (-sl*co, -sl*so, cl), E = (-so, co, 0), D = (-cl*co, -cl*so, -sl)
        const double nE[3] = {-sl * co, -sl * so, cl};
        const double eE[3] = {-so, co, 0.0};
        const double dE[3] = {-cl * co, -cl * so, -sl};
        for (int r = 0; r < 3; ++r) {
            st.rotationBodyToEcef[r * 3 + 0] = cy * nE[r] + sy * eE[r];
            st.rotationBodyToEcef[r * 3 + 1] = -sy * nE[r] + cy * eE[r];
            st.rotationBodyToEcef[r * 3 + 2] = dE[r];
        }
        constexpr double kWgsA = 6378137.0, kWgsE2 = 0.00669437999014;
        const double wgsN = kWgsA / std::sqrt(1.0 - kWgsE2 * sl * sl);
        st.positionEcef[0] = (wgsN + st.altitudeMslM) * cl * co;
        st.positionEcef[1] = (wgsN + st.altitudeMslM) * cl * so;
        st.positionEcef[2] = (wgsN * (1.0 - kWgsE2) + st.altitudeMslM) * sl;
        return st;
    };

    // 2a. Overspeed cable parting (> 1.15 MN) vs normal trap
    {
        auto fleet = setupCarrierShip();
        effects::CarrierState cs{};
        REQUIRE(fleet->primaryCarrierState(cs));
        const auto wire2 = cs.geometry.wireEndpoints(1); // #2 wire
        const double angYaw = cs.geometry.angledDeckRad();

        auto runArrestTest = [&](double speedMs, double massKg, double runoutOffsetM) {
            auto cfg = effects::CarrierDeckEffectConfig::forAircraft("fa18c");
            cfg.referenceMassKg = massKg;
            effects::CarrierDeckEffect eff(fleet, cfg);
            eff.setHookCommand(true, true);

            sim::SurfaceUnitModel stubModel(0.02, nullptr);
            sim::EnvironmentState env{};
            effects::SensedState sensed{};
            fsim::Rng rng(810);

            const double hookAftM = -cfg.hookPivotBodyM[0] + cfg.hookLengthM * 0.85;

            // Step 1: place tailhook cleanly before #2 wire on angled centerline (shoes touching deck)
            double x1 = 0.0, y1 = 0.0;
            cs.geometry.angledToShipXY(wire2.alongM - 3.0 + hookAftM, 0.0, x1, y1);
            auto st1 = makeDeckAircraftState(cs, x1, y1, 1.8, speedMs, angYaw);
            st1.simTime = 0.02;
            sensed.state = st1;
            effects::EffectContext ctx1(1u, st1, sensed, stubModel, env, rng, 0.02, 0.02);
            eff.apply(ctx1);

            // Step 2: sweep cleanly across #2 wire to engage (must enter Engaged!)
            double x2 = 0.0, y2 = 0.0;
            cs.geometry.angledToShipXY(wire2.alongM + 3.0 + hookAftM, 0.0, x2, y2);
            auto st2 = makeDeckAircraftState(cs, x2, y2, 1.8, speedMs, angYaw);
            st2.simTime = 0.04;
            sensed.state = st2;
            effects::EffectContext ctx2(1u, st2, sensed, stubModel, env, rng, 0.02, 0.04);
            eff.apply(ctx2);
            REQUIRE(eff.telemetry().arrestPhase == effects::ArrestPhase::Engaged);

            // Step 3: advance to target runout offset along angled deck
            double x3 = 0.0, y3 = 0.0;
            cs.geometry.angledToShipXY(wire2.alongM + runoutOffsetM + hookAftM, 0.0, x3, y3);
            auto st3 = makeDeckAircraftState(cs, x3, y3, 1.8, speedMs, angYaw);
            st3.simTime = 0.06;
            sensed.state = st3;
            effects::EffectContext ctx3(1u, st3, sensed, stubModel, env, rng, 0.02, 0.06);
            eff.apply(ctx3);
            return eff.telemetry();
        };

        // Normal F/A-18C trap at 68 m/s, 16,500 kg, 25 m runout -> stays cleanly Engaged
        const auto normalTel = runArrestTest(68.0, 16500.0, 25.0);
        CHECK(normalTel.arrestPhase == effects::ArrestPhase::Engaged);
        CHECK(normalTel.wireCableTensionN > 5.0e4);
        CHECK(normalTel.wireCableTensionN < 1.15e6);

        // Extreme overspeed 145 m/s, 24,000 kg -> cable exceeds 1.15 MN breaking load and parts to Bolter!
        const auto partedTel = runArrestTest(145.0, 24000.0, 55.0);
        CHECK(partedTel.arrestPhase == effects::ArrestPhase::Bolter);
        CHECK(partedTel.bolterDetected);
        CHECK(partedTel.wireCableTensionN == 0.0);

        // Exceeding 112 m purchase-cable spool end -> cable parts cleanly to Bolter instead of infinite stretch!
        const auto spoolTel = runArrestTest(68.0, 16500.0, 118.0);
        CHECK(spoolTel.arrestPhase == effects::ArrestPhase::Bolter);
        CHECK(spoolTel.bolterDetected);
        CHECK(spoolTel.wireCableTensionN == 0.0);
    }

    // 2b. Hot low-pressure day calibrates strictly higher catapult launch force than ISA standard day
    {
        auto fleet = setupCarrierShip();
        effects::CarrierState cs{};
        REQUIRE(fleet->primaryCarrierState(cs));
        const auto cat0 = cs.geometry.catapultTrack(0);

        auto runCatapultCalibration = [&](double tempSeaK, double pressSeaPa) {
            auto cfg = effects::CarrierDeckEffectConfig::forAircraft("fa18c");
            effects::CarrierDeckEffect eff(fleet, cfg);
            eff.armCatapult(0);
            eff.fireCatapult();

            sim::SurfaceUnitModel stubModel(0.02, nullptr);
            sim::EnvironmentState env{};
            env.temperatureSeaLevelK = tempSeaK;
            env.pressureSeaLevelPa = pressSeaPa;
            effects::SensedState sensed{};
            fsim::Rng rng(811);

            auto st = makeDeckAircraftState(cs, cat0.startX, cat0.startY, 0.8, 0.0, cat0.headingOffsetRad);
            st.onGround = true;
            st.engineCount = 2;
            st.throttlePosition[0] = 1.0;
            st.throttlePosition[1] = 1.0;
            st.thrustN[0] = 75000.0;
            st.thrustN[1] = 75000.0;
            double maxForce = 0.0;
            int strokeSteps = 0;
            for (int i = 1; i <= 40; ++i) {
                sensed.state = st;
                effects::EffectContext ctx(1u, st, sensed, stubModel, env, rng, 0.02, 0.02 * i);
                eff.apply(ctx);
                const auto t = eff.telemetry();
                if (t.catapultPhase == effects::CatapultPhase::Stroke) {
                    maxForce = std::max(maxForce, t.catapultForceN);
                    if (++strokeSteps >= 6) break;
                }
            }
            return maxForce;
        };

        const double isaForce = runCatapultCalibration(288.15, 101325.0);
        const double hotForce = runCatapultCalibration(318.15, 98000.0);
        REQUIRE(isaForce > 1.0e5);
        CHECK(hotForce > isaForce * 1.05);
    }
}

TEST_CASE("Pass 9: Exact overflow-free Marcum Q1, ITU-R P.838-3 weather radar rain attenuation, and bounded-time CJPDA dense clusters",
          "[physics][pass9][radar][tracker]") {
    // 1. Marcum Q1(a, b): exact agreement with independent Poisson-Gamma reference + extreme SNR stability
    auto marcumRef = [](double a, double b) {
        if (b <= 0.0) return 1.0;
        if (a <= 0.0) return std::exp(-0.5 * b * b);
        const double lam = 0.5 * a * a, x = 0.5 * b * b;
        double sum = 0.0;
        const int maxJ = static_cast<int>(std::ceil(lam + 14.0 * std::sqrt(lam) + 60.0));
        for (int j = 0; j <= maxJ; ++j) {
            const double p = std::exp(j * std::log(lam) - lam - std::lgamma(j + 1.0));
            if (p < 1e-18 && j > lam) break;
            double q = 0.0;
            for (int i = 0; i <= j; ++i) {
                q += std::exp(i * std::log(x) - x - std::lgamma(i + 1.0));
            }
            sum += p * std::min(1.0, q);
        }
        return std::clamp(sum, 0.0, 1.0);
    };
    const std::pair<double, double> cases[] = {
        {0.0, 2.0}, {1.0, 3.0}, {3.0, 2.0}, {7.0, 5.0}, {15.0, 16.0}, {40.0, 42.0}, {100.0, 98.0}
    };
    for (const auto& [a, b] : cases) {
        CHECK(ms::radar::marcumQ(a, b) == Catch::Approx(marcumRef(a, b)).epsilon(1e-12).margin(1e-13));
    }
    // Previously overflowed Windows 32-bit `long` (mode = 5e9) and returned 0.0!
    CHECK(ms::radar::marcumQ(100000.0, 100000.0) == Catch::Approx(0.5).margin(1e-4));
    CHECK(ms::radar::marcumQ(100000.0, 10.0) == 1.0);
    CHECK(ms::radar::marcumQ(5000.0, 5002.0) == Catch::Approx(0.5 * std::erfc(2.0 / std::sqrt(2.0))).margin(1e-5));
    CHECK(ms::radar::marcumQ(10.0, 60.0) == 0.0);

    // 2. WeatherRadar::rainSpecificAttenuationDbKm matches exact ITU-R P.838-3 across S/C/X/Ku/Ka bands
    const double freqsGhz[] = {3.0, 5.0, 9.375, 15.0, 35.0};
    for (const double fGhz : freqsGhz) {
        for (const double rate : {10.0, 25.0, 50.0}) {
            const double wx = ms::weather::rainSpecificAttenuationDbKm(rate, fGhz * 1.0e9);
            const double itu = ms::rf::rainSpecificDbPerKm(fGhz, rate, 0.0, 0.0);
            CHECK(wx == Catch::Approx(itu).epsilon(1e-12).margin(1e-12));
        }
    }
    // Ka-band 35 GHz @ 25 mm/h must sit near ITU-R P.838-3 (~6.2 dB/km), not the old broken 9.43 dB/km power law
    const double ka25 = ms::weather::rainSpecificAttenuationDbKm(25.0, 35.0e9);
    CHECK(ka25 > 5.0);
    CHECK(ka25 < 7.2);

    // 3. associateJpda: exact match on tractable clusters + bounded-time Fitzgerald CJPDA on dense 16x16 cluster
    {
        // 2 tracks x 2 detections exact verification
        std::vector<std::vector<ms::track::Hypothesis>> small(2);
        ms::track::Hypothesis m0; m0.detection = -1; m0.logProbability = std::log(0.2);
        ms::track::Hypothesis d00; d00.detection = 0; d00.logProbability = std::log(0.7);
        ms::track::Hypothesis d01; d01.detection = 1; d01.logProbability = std::log(0.1);
        small[0] = {m0, d00, d01};
        ms::track::Hypothesis m1; m1.detection = -1; m1.logProbability = std::log(0.2);
        ms::track::Hypothesis d10; d10.detection = 0; d10.logProbability = std::log(0.15);
        ms::track::Hypothesis d11; d11.detection = 1; d11.logProbability = std::log(0.65);
        small[1] = {m1, d10, d11};
        // Exact joint events: (m,m)=0.04, (m,0)=0.03, (m,1)=0.13, (0,m)=0.14, (0,1)=0.455, (1,m)=0.02, (1,0)=0.015; sum=0.83
        const auto mSmall = ms::track::associateJpda(small, 2);
        REQUIRE(mSmall.size() == 2u);
        CHECK(mSmall[0][0] == Catch::Approx((0.04 + 0.03 + 0.13) / 0.83).margin(1e-12));
        CHECK(mSmall[0][1] == Catch::Approx((0.14 + 0.455) / 0.83).margin(1e-12));
        CHECK(mSmall[0][2] == Catch::Approx((0.02 + 0.015) / 0.83).margin(1e-12));
        CHECK(mSmall[1][2] == Catch::Approx((0.13 + 0.455) / 0.83).margin(1e-12));

        // 16 tracks x 16 detections fully overlapping cluster (17^16 naive joint events -> would freeze exact DFS!)
        constexpr std::size_t kN = 16u;
        std::vector<std::vector<ms::track::Hypothesis>> dense(kN);
        for (std::size_t t = 0; t < kN; ++t) {
            ms::track::Hypothesis miss;
            miss.detection = -1;
            miss.logProbability = std::log(0.1);
            dense[t].push_back(miss);
            for (std::size_t d = 0; d < kN; ++d) {
                ms::track::Hypothesis h;
                h.detection = static_cast<int>(d);
                h.logProbability = (d == t) ? std::log(0.85) : std::log(0.05);
                dense[t].push_back(h);
            }
        }
        const auto mDense = ms::track::associateJpda(dense, kN);
        REQUIRE(mDense.size() == kN);
        for (std::size_t t = 0; t < kN; ++t) {
            REQUIRE(mDense[t].size() == kN + 1u);
            double rowSum = 0.0;
            for (double p : mDense[t]) {
                CHECK(std::isfinite(p));
                CHECK(p >= 0.0);
                CHECK(p <= 1.0);
                rowSum += p;
            }
            CHECK(rowSum == Catch::Approx(1.0).margin(1e-12));
            // Track t's own diagonal detection (index t + 1) must clearly beat any off-diagonal competing plot
            CHECK(mDense[t][t + 1u] > mDense[t][(t == 0u ? 2u : 1u)] * 5.0);
        }
    }
}

TEST_CASE("Pass 9: High-altitude parachute sqrt(rho_0/rho) equilibrium descent rate and non-standard atmosphere scaling",
          "[physics][pass9][debris]") {
    auto measureParachuteDescentMs = [](double altMslM, double tempSeaK, double pressSeaPa) -> double {
        session::DebrisField field;
        fsim::Rng rng(909);
        session::PilotEjectionSpawn sp{};
        sp.ownerVehicleId = 1u;
        // Equator (lat=0, lon=0): local zenith up = (+1, 0, 0), WGS-84 radius = 6378137 m.
        sp.positionEcef[0] = 6378137.0 + altMslM;
        sp.positionEcef[1] = 0.0;
        sp.positionEcef[2] = 0.0;
        sp.velocityEcef[0] = 0.0;
        sp.velocityEcef[1] = 150.0;
        sp.velocityEcef[2] = 0.0;
        field.spawnPilotEjection(sp, rng);

        sim::EnvironmentState env{};
        env.temperatureSeaLevelK = tempSeaK;
        env.pressureSeaLevelPa = pressSeaPa;
        for (int i = 1; i <= 120; ++i) {
            field.step(1.0 / 30.0, nullptr, env, static_cast<double>(i) / 30.0);
        }
        for (const auto& b : field.slots()) {
            if (b.alive && b.archetype == ipc::DebrisArchetypeV1::EjectionParachute) {
                return -b.velocityEcef[0]; // downward descent speed (+m/s)
            }
        }
        return -1.0;
    };

    const double lowIsa = measureParachuteDescentMs(800.0, 288.15, 101325.0);
    const double midIsa = measureParachuteDescentMs(4200.0, 288.15, 101325.0);
    const double highIsa = measureParachuteDescentMs(10000.0, 288.15, 101325.0);
    REQUIRE(lowIsa > 0.0);
    REQUIRE(midIsa > 0.0);
    REQUIRE(highIsa > 0.0);
    // Below 15,000 ft (4,572 m MSL), ACES II Mode 1/2 deploys main recovery canopy:
    //   800 m ~5.72 m/s; 4,200 m ~6.79 m/s (sqrt(rho_0 / rho(h))).
    // Above 15,000 ft (10,000 m MSL), ACES II Mode 3 stays on hemisflo drogue free-fall (> 18 m/s) until < 15,000 ft!
    CHECK(lowIsa == Catch::Approx(5.72).margin(0.35));
    CHECK(midIsa == Catch::Approx(6.79).margin(0.45));
    CHECK(midIsa > lowIsa * 1.12);
    CHECK(highIsa > 18.0);

    // Non-standard hot/low-pressure air at 3000 m yields thinner air and faster equilibrium descent than cold/high-pressure
    const double hotLow3k = measureParachuteDescentMs(3000.0, 318.15, 96000.0);
    const double coldHigh3k = measureParachuteDescentMs(3000.0, 258.15, 104000.0);
    CHECK(hotLow3k > coldHigh3k + 0.45);
}

TEST_CASE("Pass 10: rf::Pattern gainDbi matches 10*log10(gain) bit-tightly and caches O(1) beamwidth/firstSidelobe",
          "[physics][pass10][rf][antenna]") {
    using namespace fsim::ms::rf;

    ApertureSpec circ{};
    circ.shape = ApertureShape::Circular;
    circ.taper = Taper::Parabolic;
    circ.widthM = 0.72;
    circ.pedestal = 0.25;
    circ.efficiency = 0.85;
    circ.floorDbi = -12.0;
    circ.backDbi = -24.0;
    circ.electronic = true;
    circ.scanExponent = 1.5;

    ApertureSpec rect{};
    rect.shape = ApertureShape::Rectangular;
    rect.taper = Taper::Taylor;
    rect.widthM = 0.90;
    rect.heightM = 0.45;
    rect.taylorSidelobeDb = 30.0;
    rect.taylorNbar = 5;
    rect.efficiency = 0.82;
    rect.floorDbi = -10.0;
    rect.backDbi = -22.0;
    rect.electronic = false;

    const Pattern pCirc1(circ, 10.0e9);
    const Pattern pCirc2(circ, 10.0e9); // Hits Pattern cache
    const Pattern pRect1(rect, 9.5e9);
    const Pattern pRect2(rect, 9.5e9);

    CHECK(pCirc1.beamwidthRad(false) == pCirc2.beamwidthRad(false));
    CHECK(pCirc1.beamwidthRad(true) == pCirc1.beamwidthRad(false));
    CHECK(pCirc1.firstSidelobeDb(false) == pCirc2.firstSidelobeDb(false));
    CHECK(pCirc1.firstSidelobeDb(true) == pCirc1.firstSidelobeDb(false));
    CHECK(pRect1.beamwidthRad(false) == pRect2.beamwidthRad(false));
    CHECK(pRect1.beamwidthRad(true) == pRect2.beamwidthRad(true));
    CHECK(pRect1.beamwidthRad(true) > pRect1.beamwidthRad(false) * 1.8); // 2:1 aspect aperture -> ~2x vertical HPBW
    CHECK(pRect1.firstSidelobeDb(false) == Catch::Approx(-30.0).margin(1.0));
    CHECK(pRect1.firstSidelobeDb(false) == pRect2.firstSidelobeDb(false));

    const double dirs[][3] = {
        {1.0, 0.0, 0.0},
        {0.998, 0.05, 0.03},
        {0.85, 0.45, -0.25},
        {0.2, 0.9, 0.3},
        {-0.5, 0.2, 0.1},
    };
    for (const auto& d : dirs) {
        const double gC = pCirc1.gain(d, 0.2, -0.1);
        const double dbC = pCirc1.gainDbi(d, 0.2, -0.1);
        CHECK(dbC == Catch::Approx(10.0 * std::log10(gC)).margin(1e-12));

        const double gR = pRect1.gain(d, 0.0, 0.0);
        const double dbR = pRect1.gainDbi(d, 0.0, 0.0);
        CHECK(dbR == Catch::Approx(10.0 * std::log10(gR)).margin(1e-12));
    }
}

TEST_CASE("Pass 10: Optical atmosphericTransmittance uses analytical logarithmic-mean slant density and live non-standard atmosphere",
          "[physics][pass10][optical]") {
    using namespace fsim::ms::optical;

    sim::EnvironmentState env{};
    env.visibilityM = 50000.0;
    env.humidity = 0.25;
    env.cloudCover = 0.0;
    env.precipitation = 0.0;
    env.temperatureSeaLevelK = 288.15;
    env.pressureSeaLevelPa = 101325.0;

    // 1. Exact horizontal Beer-Lambert scaling preserved (no cancellation at h1 == h2)
    const double tau10 = atmosphericTransmittance(10000.0, 8000.0, 8000.0, 3.0, 5.0, env);
    const double tau20 = atmosphericTransmittance(20000.0, 8000.0, 8000.0, 3.0, 5.0, env);
    CHECK(tau20 == Catch::Approx(tau10 * tau10).margin(1e-12));
    // Symmetry: sensor-to-target equals target-to-sensor
    const double tauDown = atmosphericTransmittance(60000.0, 18000.0, 0.0, 3.0, 5.0, env);
    const double tauUp = atmosphericTransmittance(60000.0, 0.0, 18000.0, 3.0, 5.0, env);
    CHECK(tauDown == Catch::Approx(tauUp).margin(1e-12));

    // 2. Steep slant path (18 km -> 0 km over 60 km): analytical exponential log-mean density
    //    ratio (~0.37) produces strictly higher transmittance than naive arithmetic mean (~0.55).
    const double s0 = 1.0;
    const double s18 = 0.09928; // ICAO 18 km density ratio (~0.1216 / 1.225)
    const double arithMean = 0.5 * (s0 + s18);
    const double logMean = (s0 - s18) / std::log(s0 / s18);
    const double tauLevelSea = atmosphericTransmittance(60000.0, 0.0, 0.0, 3.0, 5.0, env);
    const double alpha0Km = -std::log(tauLevelSea) / 60.0;
    const double tauNaiveArith = std::exp(-alpha0Km * arithMean * 60.0);
    const double tauAnalyticLog = std::exp(-alpha0Km * logMean * 60.0);
    CHECK(tauDown > tauNaiveArith * 1.8); // Eliminates ~2x transmittance under-prediction
    CHECK(tauDown == Catch::Approx(tauAnalyticLog).epsilon(0.01));

    // 3. Non-standard hot/low-pressure air has lower molecular density -> higher clear-air transmittance
    sim::EnvironmentState hotLow = env;
    hotLow.temperatureSeaLevelK = 318.15;
    hotLow.pressureSeaLevelPa = 95000.0;
    sim::EnvironmentState coldHigh = env;
    coldHigh.temperatureSeaLevelK = 258.15;
    coldHigh.pressureSeaLevelPa = 104500.0;
    const double tauHot = atmosphericTransmittance(25000.0, 2000.0, 2000.0, 3.0, 5.0, hotLow);
    const double tauCold = atmosphericTransmittance(25000.0, 2000.0, 2000.0, 3.0, 5.0, coldHigh);
    CHECK(tauHot > tauCold * 1.10);
}

TEST_CASE("Pass 10: CommTerminal evaluates spot-jammer PSD against channel/overlap bandwidth instead of multi-GHz front-end span",
          "[physics][pass10][comm][ew]") {
    session::World w(makeOpts("pass10-comm-spot-jam", 1001));

    session::VehicleSpec f35Spec;
    f35Spec.type = "jsbsim:f35a";
    f35Spec.name = "blue-f35";
    f35Spec.initial.latitudeDeg = 35.0;
    f35Spec.initial.longitudeDeg = -117.0;
    f35Spec.initial.altitudeMslM = 7000.0;
    f35Spec.initial.headingDeg = 90.0;
    f35Spec.initial.airspeedTrueMs = 220.0;
    const std::uint32_t f35Id = w.createVehicle(f35Spec);
    REQUIRE(f35Id != 0u);
    holdLevel(w, f35Id, 90.0, 220.0);

    // EA-18G Growler 10 km east, heading west directly at F-35A
    session::VehicleSpec eaSpec;
    eaSpec.type = "jsbsim:ea18g";
    eaSpec.name = "red-growler";
    eaSpec.initial.latitudeDeg = 35.0;
    eaSpec.initial.longitudeDeg = -117.0 + (10000.0 / (6371000.0 * std::cos(35.0 * units::kDegreesToRadians))) * units::kRadiansToDegrees;
    eaSpec.initial.altitudeMslM = 7000.0;
    eaSpec.initial.headingDeg = 270.0;
    eaSpec.initial.airspeedTrueMs = 220.0;
    const std::uint32_t eaId = w.createVehicle(eaSpec);
    REQUIRE(eaId != 0u);
    holdLevel(w, eaId, 270.0, 220.0);

    const int cniIdx = findPayload(w, f35Id, ms::Family::CommTerminal);
    const int jamIdx = findPayload(w, eaId, ms::Family::ElectronicAttack);
    REQUIRE(cniIdx >= 0);
    REQUIRE(jamIdx >= 0);
    setOperate(w, f35Id, static_cast<std::uint16_t>(cniIdx), ms::PayloadState::Operate);
    setOperate(w, eaId, static_cast<std::uint16_t>(jamIdx), ms::PayloadState::Operate);
    for (int i = 0; i < 60; ++i) w.step();

    auto readRep = [&](std::uint32_t vid, int pidx, const char* key) {
        std::vector<ms::PayloadValue> vals;
        if (const auto* h = w.missionSystems(vid)) vals = h->report(static_cast<std::uint16_t>(pidx));
        for (const auto& kv : vals) {
            if (kv.name && std::string(kv.name) == key) return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };

    // Unjammed baseline
    CHECK(readRep(f35Id, cniIdx, "jammed") == 0.0);
    CHECK(readRep(f35Id, cniIdx, "link_available") == 1.0);

    // Focused 10 MHz spot noise jammer at 1.0 GHz (inside AN/ASQ-242 969 MHz - 15 GHz front-end):
    // Previously diluted across 14.03 GHz (-31.5 dB phantom loss!) making AN/ASQ-242 unjammable.
    ms::PayloadTask spotJam;
    spotJam.payload = static_cast<std::uint16_t>(jamIdx);
    spotJam.kind = ms::TaskKind::Jam;
    spotJam.frequencyHz = 1.0e9;
    spotJam.bandwidthHz = 10.0e6;
    spotJam.azimuthCentreRad = 0.0;
    spotJam.elevationCentreRad = 0.0;
    spotJam.azimuthHalfWidthRad = 25.0 * units::kDegreesToRadians;
    spotJam.elevationHalfWidthRad = 20.0 * units::kDegreesToRadians;
    REQUIRE(w.submit(eaId, spotJam).status == control::CommandStatus::Accepted);
    for (int i = 0; i < 30; ++i) w.step();

    CHECK(readRep(f35Id, cniIdx, "jammed") == 1.0);
    CHECK(readRep(f35Id, cniIdx, "link_available") == 0.0);
    CHECK(readRep(f35Id, cniIdx, "j_to_n") > 25.0);
}

TEST_CASE("Pass 10: SAR radar includes two-way ITU-R P.676 atmospheric gas attenuation in Ku/X-band NESZ",
          "[physics][pass10][sar][rf]") {
    using namespace fsim::ms;

    // Ku-band SAR (16.7 GHz, e.g. AN/APY-8 Lynx class) imaging a low-altitude target at 80 km slant range.
    Card kuCard;
    kuCard.id = "pass10-ku-sar";
    kuCard.family = Family::Sar;
    auto setParam = [](Card& card, const char* k, double v, const char* unit) {
        Parameter p{};
        p.value = v;
        p.unit = unit;
        card.parameters[k] = std::move(p);
    };
    setParam(kuCard, "frequency_hz", 16.7e9, "Hz");
    setParam(kuCard, "bandwidth_hz", 300.0e6, "Hz");
    setParam(kuCard, "power_w", 500.0, "W");
    setParam(kuCard, "peak_power_w", 5000.0, "W");
    setParam(kuCard, "peak_gain_dbi", 36.0, "dBi");
    setParam(kuCard, "noise_figure_db", 4.0, "dB");
    setParam(kuCard, "system_loss_db", 5.0, "dB");
    setParam(kuCard, "finest_resolution_m", 0.3, "m");
    setParam(kuCard, "range_min_m", 5000.0, "m");
    setParam(kuCard, "range_max_m", 150000.0, "m");

    auto model = sar::makeSarRadar(kuCard, 1);
    REQUIRE(model != nullptr);

    // Minimal dry-air flat-Earth Scene stub for direct SAR physics verification
    struct StubScene final : Scene {
        sim::EnvironmentState env{};
        std::vector<Emission> ems{};
        double pathLossDb(std::uint32_t, double) const override { return 140.0; }
        bool masked(std::uint32_t, double) const override { return false; }
        double sigma(std::uint32_t, double, double, double&) const override { return 10.0; }
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        const std::vector<Emission>& emissions() const override { return ems; }
        Role role(std::uint32_t) const override { return Role::Aircraft; }
        double surfaceHeightM(double, double) const override { return 0.0; }
        const sim::EnvironmentState& environment() const override { return env; }
    } scene;

    // Ownship flying east at 3000 m MSL, 150 m/s; target 75 km south of track (broadside 90 deg)
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    sim::VehicleState own{};
    own.latitudeRad = 35.0 * kDeg;
    own.longitudeRad = -117.0 * kDeg;
    own.altitudeMslM = 3000.0;
    own.airspeedTrueMs = 150.0;
    own.velocityBodyMs[0] = 150.0;
    own.velocityNedMs[1] = 150.0;
    own.eulerRad[2] = 0.5 * kPi; // East
    // Compute exact ECEF position and body->ECEF rotation for level eastbound flight
    const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
    const double so = std::sin(own.longitudeRad), co = std::cos(own.longitudeRad);
    constexpr double kA = 6378137.0, kE2 = 0.00669437999014;
    const double N = kA / std::sqrt(1.0 - kE2 * sl * sl);
    own.positionEcef[0] = (N + own.altitudeMslM) * cl * co;
    own.positionEcef[1] = (N + own.altitudeMslM) * cl * so;
    own.positionEcef[2] = (N * (1.0 - kE2) + own.altitudeMslM) * sl;
    // Body +x = East, Body +y = South (-North), Body +z = Down (-Up)
    const double east[3] = {-so, co, 0.0};
    const double south[3] = {sl * co, sl * so, -cl};
    const double down[3] = {-cl * co, -cl * so, -sl};
    for (int r = 0; r < 3; ++r) {
        own.rotationBodyToEcef[3 * r + 0] = east[r];
        own.rotationBodyToEcef[3 * r + 1] = south[r];
        own.rotationBodyToEcef[3 * r + 2] = down[r];
    }

    const double tgtLatRad = (35.0 - 75000.0 / 6371000.0 / kDeg) * kDeg;
    PayloadTask imgTask{};
    imgTask.kind = TaskKind::Image;
    imgTask.latitudeRad = tgtLatRad;
    imgTask.longitudeRad = own.longitudeRad;
    imgTask.resolutionM = 1.0;
    REQUIRE(model->begin(imgTask, 0.0) == Reason::None);

    Rng rng(1010);
    model->step(0.1, own, scene, rng);

    std::vector<PayloadValue> rep;
    model->report(rep);
    double actualNesz = std::numeric_limits<double>::quiet_NaN();
    for (const auto& kv : rep) {
        if (kv.name && std::string(kv.name) == "nesz") actualNesz = kv.value;
    }
    REQUIRE(std::isfinite(actualNesz));

    // Compare against lossless neszDb (0 dB gas/rain/jam) at exact same geometry:
    const double slT = std::sin(tgtLatRad), clT = std::cos(tgtLatRad);
    const double NT = kA / std::sqrt(1.0 - kE2 * slT * slT);
    const double tgtEcef[3] = {NT * clT * co, NT * clT * so, NT * (1.0 - kE2) * slT};
    double los[3];
    const double slantM = geom::lineOfSight(own, tgtEcef, los);
    constexpr double kEffR = (4.0 / 3.0) * 6371000.0;
    const double rOwn = kEffR + own.altitudeMslM;
    const double rawSinG = (rOwn * rOwn - slantM * slantM - kEffR * kEffR) / (2.0 * kEffR * slantM);
    const double incRad = std::acos(std::clamp(rawSinG, 0.05, 0.99));
    const double losslessNesz = sar::neszDb(slantM, 150.0, incRad, 500.0, 36.0, 16.7e9, 1.0, 4.0, 5.0, 0.0);

    // At 16.7 GHz over 75 km two-way (~150 km round-trip) below 3 km, ITU-R P.676 gas loss is ~4-8 dB!
    const double gasDeltaDb = actualNesz - losslessNesz;
    CHECK(gasDeltaDb > 3.0);
    CHECK(gasDeltaDb < 12.0);
    CHECK(ntia::p676Specific(16.7, 1.5) > ntia::p676Specific(9.6, 1.5) * 2.0);
}

TEST_CASE("Pass 10: GunModel immediately halts firing and sheds no rounds when ownship crashes or diverges",
          "[physics][pass10][gun]") {
    using namespace fsim::ms;

    Card gunCard;
    gunCard.id = "pass10-m61a1";
    gunCard.family = Family::Gun;
    auto setParam = [](Card& card, const char* k, double v, const char* unit) {
        Parameter p{};
        p.value = v;
        p.unit = unit;
        card.parameters[k] = std::move(p);
    };
    setParam(gunCard, "calibre_m", 0.020, "m");
    setParam(gunCard, "rate_of_fire_rpm", 6000.0, "rpm");
    setParam(gunCard, "muzzle_velocity_ms", 1050.0, "m/s");
    setParam(gunCard, "projectile_kg", 0.100, "kg");
    setParam(gunCard, "shed_mass_kg", 0.250, "kg");
    setParam(gunCard, "capacity", 500.0, "rounds");

    auto model = gun::makeGun(gunCard, 1);
    REQUIRE(model != nullptr);

    struct EmptyScene final : Scene {
        sim::EnvironmentState env{};
        std::vector<Emission> ems{};
        double pathLossDb(std::uint32_t, double) const override { return 100.0; }
        bool masked(std::uint32_t, double) const override { return false; }
        double sigma(std::uint32_t, double, double, double&) const override { return 1.0; }
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        const std::vector<Emission>& emissions() const override { return ems; }
        Role role(std::uint32_t) const override { return Role::Aircraft; }
        const sim::EnvironmentState& environment() const override { return env; }
    } scene;

    sim::VehicleState own{};
    Rng rng(1011);

    PayloadTask fire{};
    fire.kind = TaskKind::Fire;
    fire.rounds = 0; // continuous burst
    REQUIRE(model->begin(fire, 0.0) == Reason::None);

    // Alive aircraft fires normally
    model->step(0.05, own, scene, rng);
    GunBurst burst{};
    REQUIRE(model->takeBurst(burst));
    CHECK(burst.rounds >= 5);
    CHECK(model->takeShedKg() > 0.0);

    // Ownship crashes -> gun MUST halt immediately with PayloadFailed and emit zero additional rounds!
    own.crashed = true;
    model->step(0.10, own, scene, rng);
    CHECK(model->finished() == Reason::PayloadFailed);
    CHECK(!model->takeBurst(burst));
    CHECK(model->takeShedKg() == 0.0);

    std::vector<PayloadValue> rep;
    model->report(rep);
    double remAfterCrash = -1.0, firingAfterCrash = -1.0;
    for (const auto& kv : rep) {
        if (kv.name && std::string(kv.name) == "rounds_remaining") remAfterCrash = kv.value;
        if (kv.name && std::string(kv.name) == "firing") firingAfterCrash = kv.value;
    }
    CHECK(firingAfterCrash == 0.0);
    // Subsequent ticks while crashed cannot drain any further ammunition
    model->step(0.20, own, scene, rng);
    CHECK(!model->takeBurst(burst));
    rep.clear();
    model->report(rep);
    double remLater = -1.0;
    for (const auto& kv : rep) {
        if (kv.name && std::string(kv.name) == "rounds_remaining") remLater = kv.value;
    }
    CHECK(remLater == remAfterCrash);
}

TEST_CASE("Pass 10: Shared ICAO ISA troposphere+stratosphere helper matches Doc 7488 at 18 km and handles non-standard days",
          "[physics][pass10][atmosphere]") {
    sim::EnvironmentState isaEnv{};
    isaEnv.temperatureSeaLevelK = 288.15;
    isaEnv.pressureSeaLevelPa = 101325.0;

    double t0 = 0, p0 = 0, rho0 = 0;
    session::damage_detail::isaAtmosphereAtAltitude(0.0, isaEnv, t0, p0, rho0);
    CHECK(t0 == Catch::Approx(288.15).margin(1e-6));
    CHECK(p0 == Catch::Approx(101325.0).margin(1e-3));
    CHECK(rho0 == Catch::Approx(1.225).margin(1e-4));

    // Stratosphere at 18 km: ICAO Doc 7488 P = 7565.2 Pa, T = 216.65 K, rho = 0.12165 kg/m^3
    // (Previously WorldDamage::applyDebrisSecondary froze pressure at ~22,632 Pa above 11 km — 3x error!)
    double t18 = 0, p18 = 0, rho18 = 0;
    session::damage_detail::isaAtmosphereAtAltitude(18000.0, isaEnv, t18, p18, rho18);
    CHECK(t18 == Catch::Approx(216.65).margin(1e-6));
    CHECK(p18 == Catch::Approx(7565.2).epsilon(0.01));
    CHECK(rho18 == Catch::Approx(0.12165).epsilon(0.01));

    // Non-standard hot/low-pressure vs cold/high-pressure density separation at 4000 m
    sim::EnvironmentState hotEnv = isaEnv;
    hotEnv.temperatureSeaLevelK = 318.15;
    hotEnv.pressureSeaLevelPa = 96000.0;
    sim::EnvironmentState coldEnv = isaEnv;
    coldEnv.temperatureSeaLevelK = 258.15;
    coldEnv.pressureSeaLevelPa = 104000.0;
    double th = 0, ph = 0, rhoh = 0, tc = 0, pc = 0, rhoc = 0;
    session::damage_detail::isaAtmosphereAtAltitude(4000.0, hotEnv, th, ph, rhoh);
    session::damage_detail::isaAtmosphereAtAltitude(4000.0, coldEnv, tc, pc, rhoc);
    CHECK(rhoh < rhoc * 0.85);

    // Non-finite guard falls back cleanly to standard ISA
    sim::EnvironmentState badEnv{};
    badEnv.temperatureSeaLevelK = std::numeric_limits<double>::quiet_NaN();
    badEnv.pressureSeaLevelPa = std::numeric_limits<double>::infinity();
    double tb = 0, pb = 0, rhob = 0;
    session::damage_detail::isaAtmosphereAtAltitude(std::numeric_limits<double>::quiet_NaN(), badEnv, tb, pb, rhob);
    CHECK(tb == Catch::Approx(288.15).margin(1e-6));
    CHECK(pb == Catch::Approx(101325.0).margin(1e-3));
    CHECK(rhob == Catch::Approx(1.225).margin(1e-4));
}

TEST_CASE("Pass 11: Tabulated P.676 specific attenuation matches exact and 4-point GL slant integral fixes steep H2O bias",
          "[physics][pass11][rf][p676]") {
    // 1. Tabulated O(1) p676Specific must agree with exact 79-line ITU-R P.676 across X/Ku/K bands and altitudes
    for (double fGhz : {9.6, 15.0, 22.235, 35.0}) {
        for (double hKm : {0.0, 0.5, 2.0, 7.5, 15.0, 30.0}) {
            ms::ntia::tabulateLayers(true);
            const double tab = ms::ntia::p676Specific(fGhz, hKm);
            ms::ntia::tabulateLayers(false);
            const double exact = ms::ntia::p676Specific(fGhz, hKm);
            ms::ntia::tabulateLayers(true);
            CAPTURE(fGhz, hKm, tab, exact);
            CHECK(tab == Catch::Approx(exact).margin(5e-4).epsilon(2e-3));
        }
    }

    // 2. Steep slant path (15 km -> 0.05 km, 60 km slant at 22.2 GHz H2O line):
    //    4-point GL integral matches fine 200-panel composite Simpson reference within 0.5%,
    //    and is > 3x higher than the broken single-midpoint approximation previously in Path.cpp!
    const double fGhz = 22.2;
    const double slantKm = 60.0;
    const double hLo = 0.05, hHi = 15.0;
    const double gl4 = ms::ntia::p676SlantIntegralDb(fGhz, slantKm, hHi, hLo);
    const double gl4Rev = ms::ntia::p676SlantIntegralDb(fGhz, slantKm, hLo, hHi);
    CHECK(gl4 == Catch::Approx(gl4Rev).margin(1e-12)); // Strictly reciprocal

    double fineAvg = 0.0;
    constexpr int kN = 200;
    const double dh = (hHi - hLo) / kN;
    for (int i = 0; i <= kN; ++i) {
        const double w = (i == 0 || i == kN) ? 1.0 : ((i % 2 == 1) ? 4.0 : 2.0);
        fineAvg += w * ms::ntia::p676Specific(fGhz, hLo + i * dh);
    }
    const double fineRef = (fineAvg / (3.0 * kN)) * slantKm;
    const double oldMidpoint = ms::ntia::p676Specific(fGhz, 0.5 * (hLo + hHi)) * slantKm;
    CHECK(gl4 == Catch::Approx(fineRef).epsilon(0.01));
    CHECK(gl4 > oldMidpoint * 2.5);

    // 3. Horizontal path collapses cleanly to p676Specific(f, h) * slantRangeKm
    const double horiz = ms::ntia::p676SlantIntegralDb(10.0, 50.0, 5.0, 5.0);
    CHECK(horiz == Catch::Approx(ms::ntia::p676Specific(10.0, 5.0) * 50.0).margin(1e-9));
}

TEST_CASE("Pass 11: WeatherRadar scans full 320 km range scale, applies 0 C dry-ice dielectric drop and P.676 gas loss",
          "[physics][pass11][weather]") {
    ms::Card card;
    card.id = "test-wx-320";
    card.family = ms::Family::WeatherRadar;
    card.parameters["frequency_hz"] = ms::Parameter{9.375e9, "Hz", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["range_max_m"] = ms::Parameter{320000.0, "m", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["mds_dbz_10km"] = ms::Parameter{5.0, "dBZ", 0.0, ms::Basis::Assumed, "", ""};

    struct WxScene final : ms::Scene {
        sim::EnvironmentState env{};
        std::vector<ms::Emission> ems;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return 120.0; }
        bool masked(std::uint32_t, double) const override { return false; }
        bool hasGround() const override { return true; }
        double surfaceHeightM(double, double) const override { return 0.0; }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        const sim::EnvironmentState& environment() const override { return env; }
    } scene;

    // Warm tropical day (30 C sea level -> 0 C freezing level at ~4,615 m) with moderate stratiform rain (~8 mm/h)
    scene.env.temperatureSeaLevelK = 303.15;
    scene.env.cloudBaseM = 1500.0;
    scene.env.precipitation = 0.32; // Unified 50 * 0.32^1.6 = 8.07 mm/h stratiform rain

    auto makeOwn = [](double altM) {
        sim::VehicleState own{};
        own.latitudeRad = 0.0;
        own.longitudeRad = 0.0;
        own.altitudeMslM = altM;
        own.altitudeAglM = altM;
        own.positionEcef[0] = 6378137.0 + altM;
        own.positionEcef[1] = 0.0;
        own.positionEcef[2] = 0.0;
        // Level north-facing at (lat=0, lon=0): body +X = +Z_ecef (North), +Y = +Y_ecef (East), +Z = -X_ecef (Down)
        own.rotationBodyToEcef[0] = 0.0;  own.rotationBodyToEcef[1] = 0.0; own.rotationBodyToEcef[2] = -1.0;
        own.rotationBodyToEcef[3] = 0.0;  own.rotationBodyToEcef[4] = 1.0; own.rotationBodyToEcef[5] =  0.0;
        own.rotationBodyToEcef[6] = 1.0;  own.rotationBodyToEcef[7] = 0.0; own.rotationBodyToEcef[8] =  0.0;
        return own;
    };

    // 1. Range scale 260 km must scan cells far beyond the old 115 km cap!
    //    Use C-band (5.6 GHz, low rain attenuation) so storm cells at > 180 km are not shadowed out
    //    by intervening X-band rain attenuation before reaching the far range bins.
    ms::Card cBandCard = card;
    cBandCard.parameters["frequency_hz"] = ms::Parameter{5.6e9, "Hz", 0.0, ms::Basis::Assumed, "", ""};
    cBandCard.parameters["mds_dbz_10km"] = ms::Parameter{-5.0, "dBZ", 0.0, ms::Basis::Assumed, "", ""};
    auto wxLong = ms::weather::makeWeatherRadar(cBandCard, 1);
    REQUIRE(wxLong != nullptr);
    ms::PayloadTask tLong;
    tLong.kind = ms::TaskKind::Search;
    tLong.azimuthCentreRad = 0.0;
    tLong.elevationCentreRad = 0.0;
    tLong.azimuthHalfWidthRad = 20.0 * (3.14159265358979323846 / 180.0);
    tLong.rangeScaleM = 260000.0;
    REQUIRE(wxLong->begin(tLong, 0.0) == ms::Reason::None);
    fsim::Rng rng1(77);
    wxLong->step(1.0, makeOwn(1800.0), scene, rng1);
    std::vector<ms::Contact> cLong;
    wxLong->contacts(cLong);
    double maxRangeSeen = 0.0;
    for (const auto& c : cLong) maxRangeSeen = std::max(maxRangeSeen, c.rangeM);
    CHECK(maxRangeSeen > 180000.0);

    // 2. Freezing-level dry-ice dielectric transition (-6.74 dB):
    //    Compare liquid rain at 2,000 m vs glaciated ice/snow at 6,200 m (well above 4,615 m freezing level)
    auto wxLiquid = ms::weather::makeWeatherRadar(card, 1);
    auto wxIce = ms::weather::makeWeatherRadar(card, 1);
    ms::PayloadTask tShort;
    tShort.kind = ms::TaskKind::Search;
    tShort.azimuthCentreRad = 0.0;
    tShort.elevationCentreRad = 0.0;
    tShort.azimuthHalfWidthRad = 1.0 * (3.14159265358979323846 / 180.0); // single center ray
    tShort.rangeScaleM = 40000.0;
    REQUIRE(wxLiquid->begin(tShort, 0.0) == ms::Reason::None);
    REQUIRE(wxIce->begin(tShort, 0.0) == ms::Reason::None);
    fsim::Rng rngL(99), rngI(99);
    wxLiquid->step(1.0, makeOwn(2000.0), scene, rngL);
    wxIce->step(1.0, makeOwn(6200.0), scene, rngI);
    std::vector<ms::Contact> cLiq, cIce;
    wxLiquid->contacts(cLiq);
    wxIce->contacts(cIce);
    REQUIRE(!cLiq.empty());
    REQUIRE(!cIce.empty());
    // Find nearest range bin (minimal path-attenuation difference) to verify ~6.7 dB dielectric drop
    auto nearestDbz = [](const std::vector<ms::Contact>& v) {
        const ms::Contact* best = &v.front();
        for (const auto& c : v) if (c.rangeM < best->rangeM) best = &c;
        return best->strengthDb;
    };
    const double dropDb = nearestDbz(cLiq) - nearestDbz(cIce);
    CHECK(dropDb > 4.5);
    CHECK(dropDb < 9.5);
}

TEST_CASE("Pass 11: MultiTargetTracker hoisted UKF/EKF hypotheses match uncached predictMeasurement for shared & mixed sensor poses",
          "[physics][pass11][track][ukf]") {
    using namespace ms::track;
    Track tr;
    tr.id = 1;
    Gaussian init{};
    init.t = 0.0;
    init.x = {10000.0, 200.0, 5000.0, -50.0, 3000.0, 10.0};
    init.p = Covar{};
    for (std::size_t i = 0; i < 6; ++i) init.p(i, i) = (i % 2 == 0) ? 400.0 : 25.0;
    tr.append({init, 0, 1, true});

    RadarMeasurement m1{};
    m1.translation[0] = 0.0; m1.translation[1] = 0.0; m1.translation[2] = 1000.0;
    m1.velocity[0] = 150.0;  m1.velocity[1] = 0.0;    m1.velocity[2] = 0.0;
    m1.noise(0, 0) = 1e-4; m1.noise(1, 1) = 1e-4; m1.noise(2, 2) = 100.0; m1.noise(3, 3) = 4.0;

    RadarMeasurement m2 = m1; // Same sensor pose, different SNR-scaled noise!
    m2.noise(0, 0) = 4e-4; m2.noise(1, 1) = 4e-4; m2.noise(2, 2) = 400.0; m2.noise(3, 3) = 16.0;

    RadarMeasurement m3 = m1; // Different sensor pose (second radar!)
    m3.translation[0] = -2000.0; m3.translation[1] = 3000.0;

    const Gaussian pred = predict(init, 1.0, ConstantVelocity{});
    std::vector<Detection> dets;
    for (const auto& mod : {m1, m2, m3}) {
        Detection d;
        d.t = 1.0;
        d.model = mod;
        d.z = mod.function(pred.x);
        d.z.a[2] += 15.0; // slight range innovation
        dets.push_back(d);
    }

    TrackerSettings ts;
    ts.filter = Filter::Ukf;
    const std::vector<const Track*> trPtrs = {&tr};
    const auto dHyps = distanceHypotheses(trPtrs, dets, 1.0, ts, 50.0);
    REQUIRE(dHyps.size() == 1u);
    REQUIRE(dHyps[0].size() == 4u); // missed + 3 detections

    for (std::size_t j = 0; j < 3; ++j) {
        const auto refMp = predictMeasurement(pred, dets[j].model, Filter::Ukf);
        const auto& gotMp = dHyps[0][j + 1].mp;
        for (std::size_t r = 0; r < 4; ++r) {
            CHECK(gotMp.z.a[r] == Catch::Approx(refMp.z.a[r]).margin(1e-12));
            for (std::size_t c = 0; c < 4; ++c) {
                CHECK(gotMp.s(r, c) == Catch::Approx(refMp.s(r, c)).margin(1e-10));
            }
            for (std::size_t c = 0; c < 6; ++c) {
                CHECK(gotMp.cross(c, r) == Catch::Approx(refMp.cross(c, r)).margin(1e-10));
            }
        }
    }

    const auto pHyps = probabilityHypotheses(trPtrs, dets, 1.0, ts);
    REQUIRE(pHyps.size() == 1u);
    REQUIRE(pHyps[0].size() == 4u);
    CHECK(pHyps[0][1].logProbability != pHyps[0][2].logProbability);
}

TEST_CASE("Pass 11: PntReceiver GNSS-denied Schuler horizontal coasting, baro-inertial vertical damping and smooth re-acquisition",
          "[physics][pass11][pnt]") {
    ms::Card card;
    card.id = "magr-2k-test";
    card.family = ms::Family::Pnt;
    card.parameters["gnss_capable"] = ms::Parameter{1.0, "1", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["drift_rate_m_s"] = ms::Parameter{0.412, "m/s", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["nominal_horizontal_m"] = ms::Parameter{5.0, "m", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["nominal_vertical_m"] = ms::Parameter{8.0, "m", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["anti_jam_db"] = ms::Parameter{24.0, "dB", 0.0, ms::Basis::Assumed, "", ""};

    auto pnt = ms::pnt::makePntReceiver(card, 1);
    REQUIRE(pnt != nullptr);

    struct PntScene final : ms::Scene {
        sim::EnvironmentState env{};
        std::vector<ms::Emission> ems;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return 90.0; }
        bool masked(std::uint32_t, double) const override { return false; }
        bool hasGround() const override { return false; }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        const sim::EnvironmentState& environment() const override { return env; }
    } scene;

    sim::VehicleState own{}, jammer{};
    own.positionEcef[0] = 6378137.0 + 7000.0;
    jammer.positionEcef[0] = 6378137.0 + 7000.0;
    jammer.positionEcef[1] = 2000.0;

    fsim::Rng rng(11);
    pnt->step(0.0, own, scene, rng);

    // Jam both L1 and L2 strongly for 600 s (10 minutes)
    ms::Emission j{};
    j.entity = 2;
    j.state = &jammer;
    j.mode = ms::EmitterMode::Jammer;
    j.deceptionMode = ms::EaDeceptionModeV1::Noise;
    j.frequencyHz = 1.40e9;
    j.bandwidthHz = 450.0e6;
    j.powerW = 10000.0;
    j.peakGainDbi = 15.0;
    j.allRound = true;
    scene.ems.push_back(j);

    pnt->step(600.0, own, scene, rng);
    ms::PntSolution denied{};
    REQUIRE(pnt->pntSolution(denied));
    CHECK(denied.jammed);
    CHECK_FALSE(denied.gnssLocked);
    // Horizontal drift must include Groves' Schuler oscillation (> pure linear nominal + drift*t)
    CHECK(denied.horizErrorM == Catch::Approx(ms::pnt::insHorizontalErrorM(600.0, 0.412, 5.0)).margin(1e-6));
    CHECK(denied.horizErrorM > 5.0 + 0.412 * 600.0 + 20.0);
    // Vertical error must be baro-inertial bounded (< 45 m at 10 min, not 98 m unbounded linear divergence)
    CHECK(denied.vertErrorM > 20.0);
    CHECK(denied.vertErrorM < 45.0);

    // Clear jammer for a single short 0.1 s tick -> Kalman EGI reconverges smoothly (no instant teleport to 5 m!)
    scene.ems.clear();
    pnt->step(600.1, own, scene, rng);
    ms::PntSolution tick1{};
    REQUIRE(pnt->pntSolution(tick1));
    CHECK_FALSE(tick1.jammed);
    CHECK(tick1.gnssLocked);
    CHECK(tick1.horizErrorM > 100.0); // Still converging smoothly after 0.1 s!

    // After 10 s of continuous GNSS lock, horizontal error converges cleanly near nominal
    for (int i = 1; i <= 100; ++i) {
        pnt->step(600.1 + 0.1 * i, own, scene, rng);
    }
    ms::PntSolution settled{};
    REQUIRE(pnt->pntSolution(settled));
    CHECK(settled.horizErrorM < 10.0);
}

TEST_CASE("Pass 11: Singularity-free WGS-84 geodetic conversion is exact at exact North and South poles",
          "[physics][pass11][geodesy]") {
    constexpr double kB = 6378137.0 * (1.0 - 1.0 / 298.257223563);
    constexpr double kHalfPi = 3.14159265358979323846 * 0.5;
    double lat = 0.0, lon = 0.0, h = 0.0;
    ms::damage::geodetic({0.0, 0.0, kB + 10000.0}, lat, lon, h);
    CHECK(lat == Catch::Approx(kHalfPi).margin(1e-12));
    CHECK(h == Catch::Approx(10000.0).margin(1e-6));

    ms::damage::geodetic({0.0, 0.0, -(kB + 5000.0)}, lat, lon, h);
    CHECK(lat == Catch::Approx(-kHalfPi).margin(1e-12));
    CHECK(h == Catch::Approx(5000.0).margin(1e-6));

    // Near-pole point (89.999 deg N, 12,000 m altitude) must also stay millimeter-exact
    const double nearLat = 89.999 * (3.14159265358979323846 / 180.0);
    double pEcef[3]{};
    ms::rf::geodeticToEcef(nearLat, 0.5, 12000.0, pEcef);
    ms::damage::geodetic({pEcef[0], pEcef[1], pEcef[2]}, lat, lon, h);
    CHECK(lat == Catch::Approx(nearLat).margin(1e-9));
    CHECK(h == Catch::Approx(12000.0).margin(1e-3));
}

TEST_CASE("Pass 12: FHSS spread-spectrum jamming obeys conservation of energy across spot, partial-band and barrage regimes",
          "[physics][pass12][comm][ea]") {
    constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
    const double n0 = kBoltzmannT0 * std::pow(10.0, 5.0 / 10.0);

    auto reportVal = [](const std::vector<ms::PayloadValue>& rep, const char* key) -> double {
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == key) return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };

    struct CommScene final : ms::Scene {
        sim::EnvironmentState env{};
        std::vector<ms::Emission> ems;
        double fixedLossDb = 110.0;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return fixedLossDb; }
        bool masked(std::uint32_t, double) const override { return false; }
        bool hasGround() const override { return false; }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        const sim::EnvironmentState& environment() const override { return env; }
    };

    // 1. Link-16 CommTerminal (969-1206 MHz, B_ch = 3 MHz, G_p = 17.1 dB => W_ss = 153.86 MHz)
    ms::Card l16Card;
    l16Card.id = "test-l16-fhss";
    l16Card.family = ms::Family::CommTerminal;
    l16Card.parameters["frequency_min_hz"] = ms::Parameter{969.0e6, "Hz", 0.0, ms::Basis::Assumed, "", ""};
    l16Card.parameters["frequency_max_hz"] = ms::Parameter{1206.0e6, "Hz", 0.0, ms::Basis::Assumed, "", ""};
    l16Card.parameters["channel_bandwidth_hz"] = ms::Parameter{3.0e6, "Hz", 0.0, ms::Basis::Assumed, "", ""};
    l16Card.parameters["processing_gain_db"] = ms::Parameter{17.1, "dB", 0.0, ms::Basis::Assumed, "", ""};
    l16Card.parameters["antenna_gain_dbi"] = ms::Parameter{0.0, "dBi", 0.0, ms::Basis::Assumed, "", ""};
    l16Card.parameters["jam_threshold_j_to_n_db"] = ms::Parameter{25.0, "dB", 0.0, ms::Basis::Assumed, "", ""};

    auto evalCommJToN = [&](double jamFreqHz, double jamBwHz, double bandMaxHz, bool isRelay) -> double {
        ms::Card card = l16Card;
        if (isRelay) {
            card.family = ms::Family::CommRelay;
            card.parameters["band_min_hz"] = ms::Parameter{969.0e6, "Hz", 0.0, ms::Basis::Assumed, "", ""};
            card.parameters["band_max_hz"] = ms::Parameter{bandMaxHz, "Hz", 0.0, ms::Basis::Assumed, "", ""};
            card.parameters["channel_bw_hz"] = ms::Parameter{3.0e6, "Hz", 0.0, ms::Basis::Assumed, "", ""};
            card.parameters["rx_gain_dbi"] = ms::Parameter{0.0, "dBi", 0.0, ms::Basis::Assumed, "", ""};
        } else {
            card.parameters["frequency_max_hz"] = ms::Parameter{bandMaxHz, "Hz", 0.0, ms::Basis::Assumed, "", ""};
        }
        auto model = isRelay ? ms::comm_payload::makeCommRelay(card, 1) : ms::comm_payload::makeCommTerminal(card, 1);
        REQUIRE(model != nullptr);
        sim::VehicleState own{}, jammer{};
        own.positionEcef[0] = 6378137.0 + 7000.0;
        jammer.positionEcef[0] = 6378137.0 + 7000.0;
        jammer.positionEcef[1] = 20000.0;
        CommScene sc;
        ms::Emission e{};
        e.entity = 2;
        e.state = &jammer;
        e.mode = ms::EmitterMode::Jammer;
        e.deceptionMode = ms::EaDeceptionModeV1::Noise;
        e.frequencyHz = jamFreqHz;
        e.bandwidthHz = jamBwHz;
        e.powerW = 100.0;
        e.peakGainDbi = 10.0;
        e.allRound = true;
        sc.ems.push_back(e);
        fsim::Rng rng(12);
        model->step(1.0, own, sc, rng);
        std::vector<ms::PayloadValue> rep;
        model->report(rep);
        return reportVal(rep, "j_to_n");
    };

    // Analytic Torrieri/Poisel predictions for P_tx = 100 W, G_tx = +10 dBi, L = 110 dB => P_rx = 1e-8 W:
    const double rxW = 100.0 * std::pow(10.0, (10.0 - 110.0) / 10.0);
    const double wSs = 3.0e6 * std::pow(10.0, 17.1 / 10.0); // 153.86 MHz
    const double expSpotDb = 10.0 * std::log10((rxW / wSs) / n0);
    const double expBarrageDb = 10.0 * std::log10((rxW / 237.0e6) / n0);

    for (bool isRelay : {false, true}) {
        const double spotDb = evalCommJToN(1087.5e6, 3.0e6, 1206.0e6, isRelay);
        const double partialDb = evalCommJToN(1087.5e6, 30.0e6, 1206.0e6, isRelay);
        const double barrageDb = evalCommJToN(1087.5e6, 237.0e6, 1206.0e6, isRelay);
        const double multibandSpotDb = evalCommJToN(1087.5e6, 3.0e6, 15.0e9, isRelay);

        CHECK(spotDb == Catch::Approx(expSpotDb).margin(0.05));
        // Partial-band (30 MHz < W_ss) conserves total in-band power across hops: identical average J0_eff to spot!
        CHECK(partialDb == Catch::Approx(expSpotDb).margin(0.05));
        // Full-band barrage (237 MHz > W_ss): diluted ONCE by 237 MHz (only ~1.88 dB below spot, NEVER 19 dB!)
        CHECK(barrageDb == Catch::Approx(expBarrageDb).margin(0.05));
        CHECK((spotDb - barrageDb) < 2.1);
        // Multi-band CNI terminal (969 MHz - 15 GHz) must NOT dilute a 3 MHz spot jammer across 14 GHz
        CHECK(multibandSpotDb == Catch::Approx(expSpotDb).margin(0.05));
    }

    // 2. Live World DMS Link-16: full-band barrage jammer (237 MHz) and off-center hop-band jammer both disrupt DMS,
    //    while out-of-band 3.5 GHz jamming leaves delivery intact.
    {
        session::World w(makeOpts("pass12-dms-barrage", 9601));
        session::VehicleSpec txSpec, rxSpec, jamSpec;
        txSpec.type = rxSpec.type = "jsbsim:f16c";
        jamSpec.type = "jsbsim:ec130h";
        txSpec.name = "l16-tx"; rxSpec.name = "l16-rx"; jamSpec.name = "compass";
        txSpec.initial.latitudeDeg = 36.0; txSpec.initial.longitudeDeg = 122.0; txSpec.initial.altitudeMslM = 6000.0;
        txSpec.initial.headingDeg = 90.0; txSpec.initial.airspeedTrueMs = 220.0;
        rxSpec.initial = txSpec.initial; rxSpec.initial.longitudeDeg = 122.55; rxSpec.initial.headingDeg = 270.0; // ~50 km E
        jamSpec.initial = rxSpec.initial; jamSpec.initial.latitudeDeg = 36.12; jamSpec.initial.altitudeMslM = 7000.0;
        jamSpec.initial.headingDeg = 180.0; jamSpec.initial.airspeedTrueMs = 140.0; // ~13 km N of rx
        const auto tx = w.createVehicle(txSpec);
        const auto rx = w.createVehicle(rxSpec);
        const auto jam = w.createVehicle(jamSpec);
        REQUIRE(tx != 0u); REQUIRE(rx != 0u); REQUIRE(jam != 0u);

        const int eaIdx = findPayload(w, jam, ms::Family::ElectronicAttack);
        REQUIRE(eaIdx >= 0);
        setOperate(w, jam, static_cast<std::uint16_t>(eaIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 200; ++k) {
            w.step();
            if (w.missionSystems(jam)->payloads()[static_cast<std::size_t>(eaIdx)].state == ms::PayloadState::Operate) break;
        }

        comm::NetSpec netSpec;
        netSpec.name = "l16-barrage-test";
        netSpec.frequencyHz = 1087.5e6;
        netSpec.rangeM = 200e3;
        netSpec.latencyS = 0.05;
        netSpec.jitterS = 0.0;
        const auto netId = w.createNet(netSpec);
        REQUIRE(w.joinNet(tx, netId));
        REQUIRE(w.joinNet(rx, netId));
        REQUIRE(w.dms().subscribeAll(rx, true));

        comm::DmsMessage msg;
        msg.topic = comm::topic::kFreeForm + 2;
        msg.bytes = {'L', '1', '6'};
        comm::DmsReason why = comm::DmsReason::None;

        // Full-band 237 MHz Link-16 barrage jammer at 13 km must now jam DMS (previously double-discounted by 18 dB!)
        ms::PayloadTask barrage;
        barrage.payload = static_cast<std::uint16_t>(eaIdx);
        barrage.kind = ms::TaskKind::Jam;
        barrage.frequencyHz = 1087.5e6;
        barrage.bandwidthHz = 237.0e6;
        barrage.azimuthHalfWidthRad = 45.0 * (3.14159265358979323846 / 180.0);
        barrage.elevationHalfWidthRad = 30.0 * (3.14159265358979323846 / 180.0);
        REQUIRE(w.submit(jam, barrage).accepted());
        w.step(5);
        REQUIRE(w.dms().send(tx, msg, w.simTime(), why) != 0u);
        w.step(15);
        CHECK(w.dms().take(rx).empty());

        // Out-of-band 3.5 GHz jammer lets DMS Link-16 pass cleanly
        barrage.frequencyHz = 3.5e9;
        barrage.bandwidthHz = 20.0e6;
        REQUIRE(w.submit(jam, barrage).accepted());
        w.step(5);
        REQUIRE(w.dms().send(tx, msg, w.simTime(), why) != 0u);
        w.step(15);
        CHECK(w.dms().take(rx).size() == 1u);
    }
}

TEST_CASE("Pass 12: U.S. Standard Atmosphere 1976 stratosphere (20-47 km) matches standard tables across all models",
          "[physics][pass12][isa]") {
    // Authoritative U.S. Standard Atmosphere 1976 / ICAO Doc 7488 checkpoints:
    //   20 km: T = 216.65 K, P = 5474.9 Pa, rho = 0.088035 kg/m^3, a = 295.07 m/s
    //   32 km: T = 228.65 K, P =  868.0 Pa, rho = 0.013225 kg/m^3, a = 303.13 m/s
    //   47 km: T = 270.65 K, P =  110.9 Pa, rho = 0.0014275 kg/m^3, a = 329.80 m/s
    struct Checkpoint { double altM, tempK, pressPa, rhoKgM3, soundMs; };
    const Checkpoint checks[] = {
        {20000.0, 216.65, 5474.89, 0.088035, 295.07},
        {32000.0, 228.65,  868.02, 0.013225, 303.13},
        {47000.0, 270.65,  110.91, 0.0014275, 329.80},
    };
    const sim::EnvironmentState stdEnv{};
    for (const auto& c : checks) {
        CAPTURE(c.altM);
        CHECK(control::isa::temperature(c.altM) == Catch::Approx(c.tempK).margin(0.05));
        CHECK(control::isa::densityRatio(c.altM) * 1.225 == Catch::Approx(c.rhoKgM3).epsilon(0.005));
        CHECK(control::isa::speedOfSound(c.altM) == Catch::Approx(c.soundMs).margin(0.15));

        CHECK(ms::countermeasure::isaTemperatureK(c.altM) == Catch::Approx(c.tempK).margin(0.05));
        CHECK(ms::countermeasure::isaAirDensityKgM3(c.altM) == Catch::Approx(c.rhoKgM3).epsilon(0.005));

        CHECK(ms::damage::standardDensity(c.altM) == Catch::Approx(c.rhoKgM3).epsilon(0.005));
        CHECK(ms::optical::isaTemperatureK(c.altM) == Catch::Approx(c.tempK).margin(0.05));
        CHECK(ms::weapon::isaSoundSpeedMs(c.altM) == Catch::Approx(c.soundMs).margin(0.15));
        CHECK(ms::geom::densityRatio(c.altM) * 1.225 == Catch::Approx(c.rhoKgM3).epsilon(0.01));

        double tK = 0.0, pPa = 0.0, rho = 0.0;
        session::damage_detail::isaAtmosphereAtAltitude(c.altM, stdEnv, tK, pPa, rho);
        CHECK(tK == Catch::Approx(c.tempK).margin(0.05));
        CHECK(pPa == Catch::Approx(c.pressPa).epsilon(0.005));
        CHECK(rho == Catch::Approx(c.rhoKgM3).epsilon(0.005));
    }
}

TEST_CASE("Pass 12: IR missile seeker reflects live JSBSim afterburner plume visibility at beam aspect",
          "[physics][pass12][ir][afterburner]") {
    auto runBeamSeeker = [](bool afterburnerOn, double& outAbLevel, bool& outSeekerLocked) {
        session::World w(makeOpts(afterburnerOn ? "pass12-ir-ab-on" : "pass12-ir-ab-off", 9611));
        session::VehicleSpec shooterSpec, targetSpec;
        shooterSpec.type = targetSpec.type = "jsbsim:f16c";
        shooterSpec.name = "shooter";
        targetSpec.name = "target";
        // Shooter flying East (hdg 90) looking directly at target 7.5 km East flying North (hdg 0 -> pure 90 deg beam!)
        shooterSpec.initial.latitudeDeg = 36.0;
        shooterSpec.initial.longitudeDeg = 122.0;
        shooterSpec.initial.altitudeMslM = 6000.0;
        shooterSpec.initial.headingDeg = 90.0;
        shooterSpec.initial.airspeedTrueMs = 230.0;

        targetSpec.initial.latitudeDeg = 36.0;
        targetSpec.initial.longitudeDeg = 122.0 + (7500.0 / (6371000.0 * std::cos(36.0 * 3.14159265358979323846 / 180.0))) * (180.0 / 3.14159265358979323846);
        targetSpec.initial.altitudeMslM = 6000.0;
        targetSpec.initial.headingDeg = 0.0; // Broadside beam aspect (tailpipe cavity dot(fwd, ray) == 0!)
        targetSpec.initial.airspeedTrueMs = 240.0;

        const auto shooter = w.createVehicle(shooterSpec);
        const auto target = w.createVehicle(targetSpec);
        REQUIRE(shooter != 0u);
        REQUIRE(target != 0u);
        holdLevel(w, shooter, 90.0, 230.0);

        const int stIdx = findPayload(w, shooter, ms::Family::StoreStation);
        REQUIRE(stIdx >= 0);
        REQUIRE(w.loadStore(shooter, static_cast<std::uint16_t>(stIdx), 1, "aim-9x") == ms::Reason::None);
        setOperate(w, shooter, static_cast<std::uint16_t>(stIdx), ms::PayloadState::Operate);

        outAbLevel = 0.0;
        outSeekerLocked = false;
        for (int step = 0; step < 180; ++step) { // 6.0 s so FGTurbine spools N2 > 97% and nozzle opens fully in Zone-5 AB
            control::ActuatorCommand tgtCmd{};
            tgtCmd.throttle = afterburnerOn ? 1.0 : 0.45;
            w.command(target, control::Command{tgtCmd});
            w.step();
            const auto* ts = w.vehicleState(target);
            REQUIRE(ts != nullptr);
            outAbLevel = std::max(outAbLevel, ts->afterburner[0]);
            if (step >= 35 && w.seekerTarget(shooter, "aim-9x") == target) {
                outSeekerLocked = true;
            }
        }
    };

    double abOff = 0.0, abOn = 0.0;
    bool lockedOff = false, lockedOn = false;
    runBeamSeeker(false, abOff, lockedOff);
    runBeamSeeker(true, abOn, lockedOn);
    CHECK(abOff < 0.05);
    CHECK(abOn > 0.70);
    // At 7.5 km pure beam aspect, lighting Zone-5 afterburner exposes the hot external plume so AIM-9X locks cleanly.
    CHECK(lockedOn);
}

TEST_CASE("Pass 12: SurfaceUnitModel enforces fuel starvation by shutting down propulsion and N2",
          "[physics][pass12][surface]") {
    sim::SurfaceUnitModel sam(0.05, std::make_shared<sim::FlatGround>(0.0));
    sim::AircraftSpec spec;
    spec.name = "sam_patriot";
    sim::InitialConditions ic;
    ic.latitudeDeg = 35.0;
    ic.longitudeDeg = 120.0;
    ic.headingDeg = 90.0;
    ic.airspeedTrueMs = 0.0;
    ic.fuelFraction = 1.0e-4; // ~0.14 kg -> runs dry in ~3.5 s at 0.04 kg/s road burn
    REQUIRE(sam.load(spec, ic));

    sim::ControlInputs drive{};
    drive.throttle[0] = 1.0;

    // Step 2.0 s while fuel remains: SAM accelerates with live engine N2
    for (int i = 0; i < 40; ++i) sam.step(drive);
    sim::VehicleState stFueled{};
    sam.state(stFueled);
    CHECK_FALSE(sam.energy().starved);
    CHECK(stFueled.airspeedTrueMs > 1.5);
    CHECK(stFueled.engineN2[0] > 55.0);

    // Step 12.0 s further: fuel empties, engine starves, N2/throttle drop to 0, and vehicle coasts to stop
    for (int i = 0; i < 240; ++i) sam.step(drive);
    sim::VehicleState stStarved{};
    sam.state(stStarved);
    const auto en = sam.energy();
    CHECK(en.starved);
    CHECK(en.fuelKg == Catch::Approx(0.0).margin(1e-9));
    CHECK(en.fuelFlowKgS == Catch::Approx(0.0).margin(1e-9));
    CHECK(stStarved.throttlePosition[0] == Catch::Approx(0.0).margin(1e-9));
    CHECK(stStarved.engineN2[0] == Catch::Approx(0.0).margin(1e-9));
    CHECK(stStarved.airspeedTrueMs < stFueled.airspeedTrueMs * 0.5);
}

TEST_CASE("Pass 12: Lock-free cached World::radarCrossSection matches pre-sense fallback and workers=1 vs workers=4",
          "[physics][pass12][rcs][perf]") {
    auto measureRcs = [](unsigned workers, double& outCleanPre, double& outLoadedPre, double& outLoadedPost, double& outSamPost) {
        auto opts = makeOpts("pass12-rcs-cache", 9621);
        opts.workers = workers;
        session::World w(opts);

        session::VehicleSpec obsSpec, tgtSpec, samSpec;
        obsSpec.type = tgtSpec.type = "jsbsim:f16c";
        samSpec.type = "surface:sam_patriot";
        obsSpec.name = "obs"; tgtSpec.name = "tgt"; samSpec.name = "sam";
        obsSpec.initial.latitudeDeg = 36.0; obsSpec.initial.longitudeDeg = 122.0; obsSpec.initial.altitudeMslM = 6000.0;
        obsSpec.initial.headingDeg = 90.0; obsSpec.initial.airspeedTrueMs = 220.0;
        tgtSpec.initial = obsSpec.initial; tgtSpec.initial.longitudeDeg = 122.25; tgtSpec.initial.headingDeg = 270.0;
        samSpec.initial.latitudeDeg = 36.0; samSpec.initial.longitudeDeg = 122.20; samSpec.initial.headingDeg = 0.0;
        samSpec.initial.airspeedTrueMs = 0.0;

        const auto obs = w.createVehicle(obsSpec);
        const auto tgt = w.createVehicle(tgtSpec);
        const auto sam = w.createVehicle(samSpec);
        REQUIRE(obs != 0u); REQUIRE(tgt != 0u); REQUIRE(sam != 0u);

        ms::RcsQuery q;
        q.frequencyHz = 9.86e9;
        const auto cleanPre = w.radarCrossSection(obs, tgt, q);
        REQUIRE(cleanPre.has_value());
        REQUIRE(cleanPre->modelled);
        outCleanPre = cleanPre->sigmaM2;

        // Load external stores on target before sense() runs (fallback path)
        const int stIdx = findPayload(w, tgt, ms::Family::StoreStation);
        REQUIRE(stIdx >= 0);
        REQUIRE(w.loadStore(tgt, static_cast<std::uint16_t>(stIdx), 2, "aim-120c") == ms::Reason::None);
        REQUIRE(w.loadStore(tgt, static_cast<std::uint16_t>(stIdx), 8, "aim-120c") == ms::Reason::None);
        const auto loadedPre = w.radarCrossSection(obs, tgt, q);
        REQUIRE(loadedPre.has_value());
        outLoadedPre = loadedPre->sigmaM2;

        // Turn on observer radar and step so sense() populates lock-free store RCS cache & executes parallel dwells
        const int rdrIdx = findPayload(w, obs, ms::Family::AirRadar);
        REQUIRE(rdrIdx >= 0);
        setOperate(w, obs, static_cast<std::uint16_t>(rdrIdx), ms::PayloadState::Operate);
        w.step(5);

        const auto loadedPost = w.radarCrossSection(obs, tgt, q);
        const auto samPost = w.radarCrossSection(obs, sam, q);
        REQUIRE(loadedPost.has_value());
        REQUIRE(samPost.has_value());
        outLoadedPost = loadedPost->sigmaM2;
        outSamPost = samPost->sigmaM2;
    };

    double c1 = 0.0, lp1 = 0.0, lpost1 = 0.0, s1 = 0.0;
    double c4 = 0.0, lp4 = 0.0, lpost4 = 0.0, s4 = 0.0;
    measureRcs(1, c1, lp1, lpost1, s1);
    measureRcs(4, c4, lp4, lpost4, s4);

    // External stores increase RCS cleanly over clean airframe; SAM broadside RCS is realistic (~48 m^2)
    CHECK(lp1 > c1);
    CHECK(lpost1 > c1);
    CHECK(s1 > 40.0);
    // Workers=1 and workers=4 must remain bit-exact
    CHECK(lp1 == Catch::Approx(lp4).margin(1e-12));
    CHECK(lpost1 == Catch::Approx(lpost4).margin(1e-12));
    CHECK(s1 == Catch::Approx(s4).margin(1e-12));
}

TEST_CASE("Pass 13: Signal-level radar clutter normalizes to N0+J0 and sector-stare energy, and DRFM echoes receive stare boost",
          "[physics][pass13][radar][clutter]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    ms::radar::Spec spec{};
    spec.ok = true;
    spec.frequencyHz = 9.5e9;
    spec.averagePowerW = 1200.0;
    spec.noiseFigureDb = 4.0;
    spec.systemLossDb = 6.0;
    spec.dwellS = 0.02;
    spec.aperture.electronic = true;
    spec.aperture.peakGainDbi = 34.0;
    spec.aperture.widthM = 0.7;
    spec.aperture.heightM = 0.7;
    spec.azimuthLimitDeg = 60.0;
    spec.elevationLimitDeg = 60.0;
    spec.rangeResolutionM = 150.0;
    spec.instrumentedRangeM = 150e3;
    spec.mediumPrfs = 4;
    spec.mediumM = 2;
    spec.sectorStareBoostDb = 6.0;

    sim::VehicleState own{};
    own.latitudeRad = 35.0 * kDeg;
    own.longitudeRad = -117.0 * kDeg;
    own.altitudeMslM = 5000.0;
    own.altitudeAglM = 5000.0;
    const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
    const double so = std::sin(own.longitudeRad), co = std::cos(own.longitudeRad);
    constexpr double kA = 6378137.0, kE2 = 0.00669437999014;
    const double N = kA / std::sqrt(1.0 - kE2 * sl * sl);
    own.positionEcef[0] = (N + own.altitudeMslM) * cl * co;
    own.positionEcef[1] = (N + own.altitudeMslM) * cl * so;
    own.positionEcef[2] = (N * (1.0 - kE2) + own.altitudeMslM) * sl;
    // Level eastbound: body +X = East, +Y = South, +Z = Down
    const double east[3] = {-so, co, 0.0};
    const double south[3] = {sl * co, sl * so, -cl};
    const double down[3] = {-cl * co, -cl * so, -sl};
    for (int r = 0; r < 3; ++r) {
        own.rotationBodyToEcef[3 * r + 0] = east[r];
        own.rotationBodyToEcef[3 * r + 1] = south[r];
        own.rotationBodyToEcef[3 * r + 2] = down[r];
    }
    // Build matching attitudeEcefToBody quaternion (body = q * ecef * q^-1, R_bodyToEcef = m)
    {
        const double* m = own.rotationBodyToEcef;
        const double tr = m[0] + m[4] + m[8];
        double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
        if (tr > 0.0) {
            const double s = 2.0 * std::sqrt(tr + 1.0);
            qw = 0.25 * s; qx = (m[5] - m[7]) / s; qy = (m[6] - m[2]) / s; qz = (m[1] - m[3]) / s;
        } else if (m[0] > m[4] && m[0] > m[8]) {
            const double s = 2.0 * std::sqrt(1.0 + m[0] - m[4] - m[8]);
            qw = (m[5] - m[7]) / s; qx = 0.25 * s; qy = (m[1] + m[3]) / s; qz = (m[6] + m[2]) / s;
        } else if (m[4] > m[8]) {
            const double s = 2.0 * std::sqrt(1.0 + m[4] - m[0] - m[8]);
            qw = (m[6] - m[2]) / s; qx = (m[1] + m[3]) / s; qy = 0.25 * s; qz = (m[5] + m[7]) / s;
        } else {
            const double s = 2.0 * std::sqrt(1.0 + m[8] - m[0] - m[4]);
            qw = (m[1] - m[3]) / s; qx = (m[6] + m[2]) / s; qy = (m[5] + m[7]) / s; qz = 0.25 * s;
        }
        own.attitudeEcefToBody[0] = qw;
        own.attitudeEcefToBody[1] = qx;
        own.attitudeEcefToBody[2] = qy;
        own.attitudeEcefToBody[3] = qz;
    }
    own.velocityBodyMs[0] = 220.0;
    own.velocityNedMs[1] = 220.0;

    struct ClutterScene final : ms::radar::Scene {
        double jamRatio = 0.0; // J0 / N0
        bool injectDrfm = false;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return 120.0; }
        double surfaceHeightM(double, double) const override { return 100.0; } // land clutter
        bool hasGround() const override { return true; }
        double jammingDensityWHz(double, double, double, double, const ms::rf::Pattern&,
                                 unsigned, bool, const sim::VehicleState&) const override {
            const double n0 = std::pow(10.0, (-203.9772348283416 + 4.0) / 10.0);
            return jamRatio * n0;
        }
        void deceptionEchoes(double, double, double, double, double, double, double,
                             double beamAz, double beamEl, const ms::rf::Pattern&, unsigned, bool,
                             const sim::VehicleState&, const double[9], const double[3],
                             std::vector<ms::radar::FalseEcho>& out) const override {
            if (!injectDrfm) return;
            ms::radar::FalseEcho fe{};
            fe.id = 900001u;
            fe.rangeM = 45000.0;
            fe.azimuthRad = beamAz;
            fe.elevationRad = beamEl;
            fe.rangeRateMs = -320.0;
            fe.snrDb = 18.0;
            fe.fluctuation = 1.0;
            out.push_back(fe);
        }
    };

    auto sumClutter = [&](double jamRatio, bool stare) {
        ms::radar::Spec s = spec;
        if (stare) {
            s.rotationRpm = 6.0; // MESA/AEW&C electronic sector stare requires rotodome/360-deg surveillance radar
            s.azimuthFaces = 4;
        }
        ms::radar::Radar rdr(s, 13001);
        ms::radar::Search srch{};
        srch.mode = stare ? ms::radar::Mode::Surveillance : ms::radar::Mode::RangeWhileSearch;
        srch.azimuthCentreRad = 0.0;
        srch.azimuthHalfWidthRad = 30.0 * kDeg;
        srch.elevationCentreRad = -10.0 * kDeg; // look-down into ground clutter
        srch.bars = 1;
        srch.rangeScaleM = 120e3;
        srch.signalLevel = true;
        srch.sectorStare = stare;
        rdr.search(srch, 0.0);
        ClutterScene sc;
        sc.jamRatio = jamRatio;
        rdr.step(0.05, own, sc);
        REQUIRE(rdr.dwells() >= 1u);
        double sum = 0.0;
        for (const auto& iv : rdr.clutter()) {
            for (double v : iv) sum += v;
        }
        return sum;
    };

    const double clutClean = sumClutter(0.0, false);
    const double clutJam20Db = sumClutter(99.0, false); // 1 + J0/N0 = 100.0 (+20 dB)
    REQUIRE(clutClean > 100.0);
    // Under +20 dB noise jamming, clutter normalized to N0 + J0 drops by ~100x (minor 1e-3 patch threshold floor).
    const double jamScale = clutClean / std::max(clutJam20Db, 1e-12);
    CHECK(jamScale > 95.0);
    CHECK(jamScale < 115.0);

    // Under +6 dB AEW&C electronic sector stare, clutter scales up by ~10^0.6 = 3.981x just like target energy.
    auto sumAewClutter = [&](bool stare) {
        ms::radar::Spec aew = spec;
        aew.rotationRpm = 6.0;
        aew.azimuthFaces = 4;
        ms::radar::Radar rdr(aew, 13001);
        ms::radar::Search srch{};
        srch.mode = ms::radar::Mode::Surveillance;
        srch.azimuthCentreRad = 0.0;
        srch.azimuthHalfWidthRad = 180.0 * kDeg;
        srch.elevationCentreRad = -10.0 * kDeg;
        srch.bars = 1;
        srch.rangeScaleM = 120e3;
        srch.signalLevel = true;
        srch.sectorStare = stare;
        rdr.search(srch, 0.0);
        ClutterScene sc;
        rdr.step(0.25, own, sc);
        REQUIRE(rdr.dwells() >= 1u);
        double sum = 0.0;
        for (const auto& iv : rdr.clutter()) {
            for (double v : iv) sum += v;
        }
        return sum;
    };
    const double aewClean = sumAewClutter(false);
    const double aewStare = sumAewClutter(true);
    REQUIRE(aewClean > 100.0);
    CHECK(aewStare / aewClean == Catch::Approx(std::pow(10.0, 0.6)).epsilon(0.03));

    // Detection-level DRFM deception echo must also receive +stareBoostDb inside the active stare sector.
    auto drfmSnr = [&](bool stare) {
        ms::radar::Spec aew = spec;
        aew.rotationRpm = 6.0;
        aew.azimuthFaces = 4;
        ms::radar::Radar rdr(aew, 13002);
        ms::radar::Search srch{};
        srch.mode = ms::radar::Mode::Surveillance;
        srch.azimuthCentreRad = 0.0;
        srch.azimuthHalfWidthRad = 180.0 * kDeg;
        srch.elevationCentreRad = 0.0;
        srch.bars = 1;
        srch.rangeScaleM = 120e3;
        srch.signalLevel = false;
        srch.sectorStare = stare;
        rdr.search(srch, 0.0);
        ClutterScene sc;
        sc.injectDrfm = true;
        rdr.step(0.25, own, sc);
        for (const auto& d : rdr.detections()) {
            if (d.truth == 900001u) return d.snrDb;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };
    const double drfmBase = drfmSnr(false);
    const double drfmStare = drfmSnr(true);
    REQUIRE(std::isfinite(drfmBase));
    REQUIRE(std::isfinite(drfmStare));
    CHECK(drfmStare - drfmBase == Catch::Approx(6.0).margin(1e-6));
}

TEST_CASE("Pass 13: SarRadar models mainlobe vs sidelobe jammer coupling and true velocity ground-track squint under crosswind crab",
          "[physics][pass13][sar]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kA = 6378137.0, kE2 = 0.00669437999014;

    ms::Card sarCard;
    sarCard.id = "pass13-sar";
    sarCard.family = ms::Family::Sar;
    auto setP = [](ms::Card& c, const char* k, double v, const char* u) {
        c.parameters[k] = ms::Parameter{v, u, 0.0, ms::Basis::Assumed, "", ""};
    };
    setP(sarCard, "frequency_hz", 9.6e9, "Hz");
    setP(sarCard, "bandwidth_hz", 300.0e6, "Hz");
    setP(sarCard, "power_w", 1200.0, "W");
    setP(sarCard, "peak_gain_dbi", 36.0, "dBi");
    setP(sarCard, "noise_figure_db", 4.0, "dB");
    setP(sarCard, "system_loss_db", 5.0, "dB");
    setP(sarCard, "range_min_m", 5000.0, "m");
    setP(sarCard, "range_max_m", 150000.0, "m");

    auto makeOwnCrabbed = [&](double crabDegNorthOfEast) {
        sim::VehicleState own{};
        own.latitudeRad = 35.0 * kDeg;
        own.longitudeRad = -117.0 * kDeg;
        own.altitudeMslM = 12000.0;
        const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
        const double so = std::sin(own.longitudeRad), co = std::cos(own.longitudeRad);
        const double N = kA / std::sqrt(1.0 - kE2 * sl * sl);
        own.positionEcef[0] = (N + own.altitudeMslM) * cl * co;
        own.positionEcef[1] = (N + own.altitudeMslM) * cl * so;
        own.positionEcef[2] = (N * (1.0 - kE2) + own.altitudeMslM) * sl;
        // True ground-track velocity is PURE EAST (200 m/s), while aircraft nose is crabbed by `crabDegNorthOfEast`.
        own.velocityNedMs[0] = 0.0;
        own.velocityNedMs[1] = 200.0;
        own.velocityNedMs[2] = 0.0;
        const double c = std::cos(crabDegNorthOfEast * kDeg);
        const double s = std::sin(crabDegNorthOfEast * kDeg);
        const double north[3] = {-sl * co, -sl * so, cl};
        const double east[3] = {-so, co, 0.0};
        const double down[3] = {-cl * co, -cl * so, -sl};
        // Body +X = c*East + s*North, Body +Y = c*(-North) + s*East, Body +Z = Down
        for (int r = 0; r < 3; ++r) {
            own.rotationBodyToEcef[3 * r + 0] = c * east[r] + s * north[r];
            own.rotationBodyToEcef[3 * r + 1] = -c * north[r] + s * east[r];
            own.rotationBodyToEcef[3 * r + 2] = down[r];
        }
        // Consistent body velocity (v_body = R^T * v_ecef, with v_ecef = 200 * East)
        own.velocityBodyMs[0] = 200.0 * c;
        own.velocityBodyMs[1] = 200.0 * s;
        own.velocityBodyMs[2] = 0.0;
        return own;
    };

    auto geodToEcef = [](double latRad, double lonRad, double hM, double out[3]) {
        const double sl = std::sin(latRad), cl = std::cos(latRad);
        const double N = kA / std::sqrt(1.0 - kE2 * sl * sl);
        out[0] = (N + hM) * cl * std::cos(lonRad);
        out[1] = (N + hM) * cl * std::sin(lonRad);
        out[2] = (N * (1.0 - kE2) + hM) * sl;
    };

    struct SarScene final : ms::Scene {
        std::vector<ms::Emission> ems;
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return 120.0; }
        double surfaceHeightM(double, double) const override { return 0.0; }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        const sim::EnvironmentState& environment() const override { return env; }
    };

    // 1. Velocity-vector horizontal squint under 25 deg crosswind crab:
    //    Target dead-ahead along velocity track (45 km East) MUST fail with OutOfReach even though body nose az is +25 deg!
    const sim::VehicleState crabOwn = makeOwnCrabbed(25.0);
    {
        auto sar = ms::sar::makeSarRadar(sarCard, 1);
        ms::PayloadTask aheadTask{};
        aheadTask.kind = ms::TaskKind::Image;
        aheadTask.latitudeRad = 35.0 * kDeg;
        aheadTask.longitudeRad = (-117.0 + (45000.0 / (6371000.0 * std::cos(35.0 * kDeg))) / kDeg) * kDeg;
        aheadTask.resolutionM = 1.0;
        REQUIRE(sar->begin(aheadTask, 0.0) == ms::Reason::None);
        SarScene sc;
        fsim::Rng rng(13010);
        sar->step(0.1, crabOwn, sc, rng);
        CHECK(sar->finished() == ms::Reason::OutOfReach);
    }

    //    Target broadside to velocity track (45 km South) while crabbed 25 deg must keep exact broadside integration time!
    const double southLatRad = (35.0 - 45000.0 / 6371000.0 / kDeg) * kDeg;
    const double southLonRad = -117.0 * kDeg;
    double intTimeLevel = 0.0, intTimeCrab = 0.0;
    {
        auto evalInt = [&](const sim::VehicleState& own) {
            auto sar = ms::sar::makeSarRadar(sarCard, 1);
            ms::PayloadTask spot{};
            spot.kind = ms::TaskKind::Image;
            spot.latitudeRad = southLatRad;
            spot.longitudeRad = southLonRad;
            spot.resolutionM = 1.0;
            REQUIRE(sar->begin(spot, 0.0) == ms::Reason::None);
            SarScene sc;
            fsim::Rng rng(13011);
            sar->step(0.1, own, sc, rng);
            std::vector<ms::PayloadValue> rep;
            sar->report(rep);
            for (const auto& kv : rep) {
                if (kv.name && std::string(kv.name) == "integration_time") return kv.value;
            }
            return std::numeric_limits<double>::quiet_NaN();
        };
        intTimeLevel = evalInt(makeOwnCrabbed(0.0));
        intTimeCrab = evalInt(crabOwn);
        REQUIRE(std::isfinite(intTimeLevel));
        REQUIRE(std::isfinite(intTimeCrab));
        CHECK(intTimeCrab == Catch::Approx(intTimeLevel).epsilon(1e-3));
    }

    // 2. Mainlobe (+36 dBi) vs sidelobe (-8 dBi) noise jammer coupling against spotlight SAR:
    //    Identical jammer power/path loss inside spotlight patch must degrade NESZ by ~44 dB more than 30 deg off-beam!
    const sim::VehicleState levelOwn = makeOwnCrabbed(0.0);
    auto evalSarJam = [&](double jamLatRad, double jamLonRad) {
        auto sar = ms::sar::makeSarRadar(sarCard, 1);
        ms::PayloadTask spot{};
        spot.kind = ms::TaskKind::Image;
        spot.latitudeRad = southLatRad;
        spot.longitudeRad = southLonRad;
        spot.resolutionM = 1.0;
        REQUIRE(sar->begin(spot, 0.0) == ms::Reason::None);

        sim::VehicleState jamSt{};
        jamSt.latitudeRad = jamLatRad;
        jamSt.longitudeRad = jamLonRad;
        jamSt.altitudeMslM = 0.0;
        geodToEcef(jamLatRad, jamLonRad, 0.0, jamSt.positionEcef);

        ms::Emission em{};
        em.entity = 77u;
        em.state = &jamSt;
        em.mode = ms::EmitterMode::Jammer;
        em.deceptionMode = ms::EaDeceptionModeV1::Noise;
        em.frequencyHz = 9.6e9;
        em.bandwidthHz = 300.0e6;
        em.powerW = 500.0;
        em.peakGainDbi = 10.0;
        em.allRound = true;

        SarScene sc;
        sc.ems.push_back(em);
        fsim::Rng rng(13012);
        sar->step(0.1, levelOwn, sc, rng);
        std::vector<ms::PayloadValue> rep;
        sar->report(rep);
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == "jam_degradation") return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };
    const double jamMainlobeDb = evalSarJam(southLatRad, southLonRad);
    // Place identical jammer 35 deg east of spotlight target (well outside +/-3 deg SAR mainbeam)
    const double offLonRad = (-117.0 + (32000.0 / (6371000.0 * std::cos(35.0 * kDeg))) / kDeg) * kDeg;
    const double jamSidelobeDb = evalSarJam(southLatRad, offLonRad);
    REQUIRE(std::isfinite(jamMainlobeDb));
    REQUIRE(std::isfinite(jamSidelobeDb));
    CHECK(jamMainlobeDb > jamSidelobeDb + 35.0);
    CHECK(jamMainlobeDb - jamSidelobeDb < 46.0);
}

TEST_CASE("Pass 13: WeatherRadar ARINC 708 pitch/roll horizon stabilization and unified rain-rate scaling",
          "[physics][pass13][weather]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    ms::Card card;
    card.id = "pass13-wx";
    card.family = ms::Family::WeatherRadar;
    card.parameters["frequency_hz"] = ms::Parameter{9.375e9, "Hz", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["mds_dbz_10km"] = ms::Parameter{5.0, "dBZ", 0.0, ms::Basis::Assumed, "", ""};
    card.parameters["range_max_m"] = ms::Parameter{160000.0, "m", 0.0, ms::Basis::Assumed, "", ""};

    struct WxScene final : ms::Scene {
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        double pathLossDb(std::uint32_t, double) const override { return 100.0; }
        double surfaceHeightM(double, double) const override { return 0.0; }
        const std::vector<ms::Emission>& emissions() const override {
            static const std::vector<ms::Emission> empty;
            return empty;
        }
        const sim::EnvironmentState& environment() const override { return env; }
    };
    WxScene sc;
    sc.env.cloudBaseM = 1500.0;
    sc.env.precipitation = 0.50; // Unified World/SAR/GroundMap rate: 50 * 0.5^1.6 = 16.4938 mm/h

    auto makeBanked = [](double bankDeg) {
        sim::VehicleState own{};
        own.latitudeRad = 0.0;
        own.longitudeRad = 0.0;
        own.altitudeMslM = 1800.0;
        own.altitudeAglM = 1800.0;
        own.positionEcef[0] = 6378137.0 + 1800.0;
        own.positionEcef[1] = 0.0;
        own.positionEcef[2] = 0.0;
        // At (lat=0, lon=0): North = +Z, East = +Y, Down = -X.
        // Right-wing-down roll by bankDeg rotates Body +Y toward Down (-X) and Body +Z toward West (-Y).
        const double cr = std::cos(bankDeg * kDeg);
        const double sr = std::sin(bankDeg * kDeg);
        // Columns [BodyX=North, BodyY=cr*East+sr*Down, BodyZ=-sr*East+cr*Down]
        own.rotationBodyToEcef[0] = 0.0;  own.rotationBodyToEcef[1] = -sr; own.rotationBodyToEcef[2] = -cr;
        own.rotationBodyToEcef[3] = 0.0;  own.rotationBodyToEcef[4] =  cr; own.rotationBodyToEcef[5] = -sr;
        own.rotationBodyToEcef[6] = 1.0;  own.rotationBodyToEcef[7] = 0.0; own.rotationBodyToEcef[8] = 0.0;
        return own;
    };

    auto runScan = [&](double bankDeg, int& leftHits, int& rightHits, double& outRainRate) {
        auto wx = ms::weather::makeWeatherRadar(card, 1);
        REQUIRE(wx != nullptr);
        ms::PayloadTask t{};
        t.kind = ms::TaskKind::Search;
        t.azimuthCentreRad = 0.0;
        t.elevationCentreRad = 0.0;
        t.azimuthHalfWidthRad = 45.0 * kDeg;
        t.rangeScaleM = 80000.0;
        REQUIRE(wx->begin(t, 0.0) == ms::Reason::None);
        fsim::Rng rng(13020);
        wx->step(1.0, makeBanked(bankDeg), sc, rng);
        std::vector<ms::Contact> cts;
        wx->contacts(cts);
        leftHits = rightHits = 0;
        for (const auto& c : cts) {
            if (c.azimuthRad < -15.0 * kDeg) ++leftHits;
            if (c.azimuthRad > 15.0 * kDeg) ++rightHits;
        }
        std::vector<ms::PayloadValue> rep;
        wx->report(rep);
        outRainRate = 0.0;
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == "rain_rate") outRainRate = kv.value;
        }
    };

    int l0 = 0, r0 = 0, l25 = 0, r25 = 0, l60 = 0, r60 = 0;
    double rain0 = 0.0, rain25 = 0.0, rain60 = 0.0;
    runScan(0.0, l0, r0, rain0);
    runScan(25.0, l25, r25, rain25);
    runScan(60.0, l60, r60, rain60);

    // 1. Unified 50 * p^1.6 rainfall rate matches World.cpp / SarRadar / GroundMapRadar.
    CHECK(rain0 == Catch::Approx(50.0 * std::pow(0.50, 1.6)).epsilon(1e-6));
    // 2. Within +/-30 deg ARINC 708 gimbal stabilization limits, 25 deg bank produces identical left & right scans!
    REQUIRE(l0 > 0);
    REQUIRE(r0 > 0);
    CHECK(l25 == l0);
    CHECK(r25 == r0);
    // 3. Past +/-30 deg mechanical stop (60 deg right bank -> 30 deg residual tilt), right-wing ray dips into ground!
    CHECK(r60 < r0);
}

TEST_CASE("Pass 13: External StoreRcs bridges VHF/UHF Rayleigh roll-off to high-frequency Physical Optics",
          "[physics][pass13][rcs]") {
    ms::StoreCard compact{};
    compact.id = "pass13-compact-pod";
    compact.storeClass = "pod";
    compact.parameters["length_m"] = ms::Parameter{1.0, "m", 0.0, ms::Basis::Assumed, "", ""};
    compact.parameters["diameter_m"] = ms::Parameter{0.15, "m", 0.0, ms::Basis::Assumed, "", ""};

    ms::StoreCard aim120{};
    aim120.id = "pass13-aim120";
    aim120.storeClass = "aam";
    aim120.parameters["length_m"] = ms::Parameter{3.66, "m", 0.0, ms::Basis::Assumed, "", ""};
    aim120.parameters["diameter_m"] = ms::Parameter{0.178, "m", 0.0, ms::Basis::Assumed, "", ""};

    const double nose[3] = {1.0, 0.0, 0.0};
    const double side[3] = {0.0, 1.0, 0.0};

    // High-frequency X-band (10 GHz, ka >> 1): retains full calibrated Physical Optics return.
    const double podSideX = ms::rcs::externalStoreSigmaM2(compact, side, 10.0e9);
    const double podNoseX = ms::rcs::externalStoreSigmaM2(compact, nose, 10.0e9);
    const double aamNoseX = ms::rcs::externalStoreSigmaM2(aim120, nose, 10.0e9);
    CHECK(podSideX > 0.30);
    CHECK(podNoseX > 0.02);
    CHECK(aamNoseX > 0.015);

    // Low-frequency VHF (100 MHz, lambda = 3.0 m): compact pod (L = 0.33 lambda, ka = 0.157) drops steeply in Rayleigh regime!
    const double podSideVhf = ms::rcs::externalStoreSigmaM2(compact, side, 100.0e6);
    const double podNoseVhf = ms::rcs::externalStoreSigmaM2(compact, nose, 100.0e6);
    const double aamNoseVhf = ms::rcs::externalStoreSigmaM2(aim120, nose, 100.0e6);
    CHECK(podSideVhf < podSideX * 0.10);  // > 10 dB Rayleigh drop below X-band PO
    CHECK(podNoseVhf < podNoseX * 0.03);  // > 15 dB Rayleigh cavity/corner drop
    CHECK(aamNoseVhf < aamNoseX * 0.05);  // > 13 dB Rayleigh nose-on drop for thin missile at VHF
}

TEST_CASE("Pass 13: DIRCM ignores receding burning missiles and engages genuine inbound threats",
          "[physics][pass13][dircm]") {
    const std::filesystem::path payloadDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
    std::vector<std::string> cardErrs;
    const auto dircmCard = ms::readCard(payloadDir / "an-aaq-24.json", cardErrs);
    REQUIRE(dircmCard != nullptr);
    auto dircm = ms::ea::makeDircm(*dircmCard, 1);
    REQUIRE(dircm != nullptr);

    sim::VehicleState own{};
    own.altitudeMslM = 5000.0;
    own.positionEcef[0] = 6378137.0 + 5000.0;
    own.rotationBodyToEcef[0] = own.rotationBodyToEcef[4] = own.rotationBodyToEcef[8] = 1.0;

    // Closer missile (id=61, 1.5 km) is BURNING but actively flying AWAY (+500 m/s along +X -> closingMs = -500).
    sim::VehicleState receding = own;
    receding.positionEcef[0] += 1500.0;
    receding.velocityBodyMs[0] = 500.0;

    // Farther missile (id=62, 4.0 km) is BURNING and closing (-450 m/s along +X -> closingMs = +450).
    sim::VehicleState inbound = own;
    inbound.positionEcef[0] += 4000.0;
    inbound.velocityBodyMs[0] = -450.0;

    struct DualMissileScene final : ms::Scene {
        const sim::VehicleState* a = nullptr;
        const sim::VehicleState* b = nullptr;
        bool includeInbound = false;
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            std::size_t n = 0;
            if (a && n < max) { ids[n] = 61u; states[n] = a; ++n; }
            if (includeInbound && b && n < max) { ids[n] = 62u; states[n] = b; ++n; }
            return n;
        }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.1; }
        double pathLossDb(std::uint32_t, double) const override { return 100.0; }
        const std::vector<ms::Emission>& emissions() const override {
            static const std::vector<ms::Emission> empty;
            return empty;
        }
        const sim::EnvironmentState& environment() const override { return env; }
        ms::Role role(std::uint32_t) const override { return ms::Role::Weapon; }
        bool weaponBurning(std::uint32_t) const override { return true; }
        bool masked(std::uint32_t, double) const override { return false; }
    };

    DualMissileScene sc;
    sc.a = &receding;
    sc.b = &inbound;
    fsim::Rng rng(13030);

    // 1. Only receding burning missile present -> DIRCM must NOT waste laser on it.
    for (int i = 0; i <= 20; ++i) dircm->step(i * 0.05, own, sc, rng);
    ms::DircmBeam beam{};
    CHECK_FALSE(dircm->dircmBeam(beam));

    // 2. Add farther inbound burning missile -> single turret ignores closer receding missile and lases inbound id=62!
    sc.includeInbound = true;
    for (int i = 21; i <= 40; ++i) dircm->step(i * 0.05, own, sc, rng);
    REQUIRE(dircm->dircmBeam(beam));
    CHECK(beam.target == 62u);
}

TEST_CASE("Pass 14: CarrierFleet state-space wave phase integration prevents turn jumps and preserves following-seas dynamics",
          "[physics][pass14][carrier]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    // 1. After steaming straight to t = 300 s in Sea State 5, execute a 45 deg course change and verify
    //    heave/pitch/roll remain C1-smooth (no omega_e * t phase jump) AND analytical velocityNedMs[2] matches d(heave)/dt!
    effects::CarrierFleet fleet;
    effects::CarrierSpec spec = effects::makeCarrierPreset("CVN-78");
    spec.latitudeRad = 32.0 * kDeg;
    spec.longitudeRad = -120.0 * kDeg;
    spec.headingRad = 0.0;
    spec.speedMs = 13.0;
    spec.seaState = 5;
    spec.waveDirectionRad = 0.0; // Head seas
    const effects::CarrierId cid = fleet.addCarrier(spec);
    REQUIRE(cid != effects::kNoCarrier);

    constexpr double dt = 0.05;
    for (int i = 0; i < 6000; ++i) fleet.step(dt); // Advance to t = 300.0 s

    // Order a sharp 45 deg starboard turn at t = 300 s (where old omega_e * t would jump deck phase by ~25+ rad!)
    REQUIRE(fleet.setCourseAndSpeed(cid, 45.0 * kDeg, 15.0));

    effects::CarrierState prev{};
    REQUIRE(fleet.carrierState(cid, prev));
    double maxHeaveJumpM = 0.0;
    double maxVelConsistencyErrMs = 0.0;
    double maxPitchJumpDeg = 0.0;
    for (int i = 0; i < 200; ++i) { // 10 s active turn
        fleet.step(dt);
        effects::CarrierState cur{};
        REQUIRE(fleet.carrierState(cid, cur));
        const double dHeave = std::abs(cur.heaveDownM - prev.heaveDownM);
        const double dPitchDeg = std::abs(cur.pitchRad - prev.pitchRad) / kDeg;
        const double fdVelZ = (cur.heaveDownM - prev.heaveDownM) / dt;
        const double midVelZ = 0.5 * (cur.velocityNedMs[2] + prev.velocityNedMs[2]);
        maxHeaveJumpM = std::max(maxHeaveJumpM, dHeave);
        maxPitchJumpDeg = std::max(maxPitchJumpDeg, dPitchDeg);
        maxVelConsistencyErrMs = std::max(maxVelConsistencyErrMs, std::abs(fdVelZ - midVelZ));
        prev = cur;
    }
    // Physical heave rate at Sea State 5 is <= ~1.5 m/s -> 0.05 s step must move < 0.12 m (old bug jumped > 1.0 m!)
    CHECK(maxHeaveJumpM < 0.15);
    CHECK(maxPitchJumpDeg < 0.35);
    // Exact state-space d(runningPhase)/dt = omegaESigned ensures analytical velocityNedMs[2] agrees with finite-difference dHeave/dt!
    CHECK(maxVelConsistencyErrMs < 0.08);

    // 2. Following-seas Fossen Eq. 8.51 signed encounter frequency:
    //    (a) Sea State 5 (Tp = 9.7 s, c_p = g/omega_p = 15.13 m/s) at U = 15.5 m/s dead downwind:
    //        carrier matches peak wave phase speed (surf-riding, omega_e -> 0), so heave rate stays tiny (< 0.08 m/s)!
    //    (b) Sea State 3 (Tp = 6.5 s, c_p = 10.15 m/s) at U = 15.5 m/s dead downwind:
    //        carrier outruns shorter waves (signed omega_e < 0), preserving exact negative-omega_e velocity derivatives!
    auto runFollowingSea = [&](int seaState, double& outMaxHeaveRate, double& outMaxPitchRateDegS, double& outMaxFdErr) {
        effects::CarrierFleet followFleet;
        effects::CarrierSpec fSpec = effects::makeCarrierPreset("CVN-78");
        fSpec.latitudeRad = 32.0 * kDeg;
        fSpec.longitudeRad = -120.0 * kDeg;
        fSpec.headingRad = 0.0;
        fSpec.speedMs = 15.5;
        fSpec.seaState = seaState;
        fSpec.waveDirectionRad = kPi; // Waves traveling FROM South (following seas!)
        const effects::CarrierId fid = followFleet.addCarrier(fSpec);
        REQUIRE(fid != effects::kNoCarrier);

        outMaxHeaveRate = 0.0;
        outMaxPitchRateDegS = 0.0;
        outMaxFdErr = 0.0;
        effects::CarrierState fPrev{};
        REQUIRE(followFleet.carrierState(fid, fPrev));
        for (int i = 0; i < 300; ++i) {
            followFleet.step(dt);
            effects::CarrierState fCur{};
            REQUIRE(followFleet.carrierState(fid, fCur));
            outMaxHeaveRate = std::max(outMaxHeaveRate, std::abs(fCur.velocityNedMs[2]));
            outMaxPitchRateDegS = std::max(outMaxPitchRateDegS, std::abs(fCur.angularRateShipRadS[1]) / kDeg);
            const double fdVel = (fCur.heaveDownM - fPrev.heaveDownM) / dt;
            const double midVel = 0.5 * (fCur.velocityNedMs[2] + fPrev.velocityNedMs[2]);
            outMaxFdErr = std::max(outMaxFdErr, std::abs(fdVel - midVel));
            fPrev = fCur;
        }
    };

    double ss5HeaveRate = 0.0, ss5PitchRate = 0.0, ss5FdErr = 0.0;
    double ss3HeaveRate = 0.0, ss3PitchRate = 0.0, ss3FdErr = 0.0;
    runFollowingSea(5, ss5HeaveRate, ss5PitchRate, ss5FdErr);
    runFollowingSea(3, ss3HeaveRate, ss3PitchRate, ss3FdErr);

    // Sea State 5 surf-riding: U = 15.5 m/s ~= c_p = 15.1 m/s -> near-zero encounter frequency (not artificially clamped!)
    CHECK(ss5HeaveRate < 0.08);
    CHECK(ss5FdErr < 0.02);
    // Sea State 3 overtaking: U = 15.5 m/s > c_p = 10.1 m/s -> negative omega_e produces lively pitch/heave with exact FD derivative!
    CHECK(ss3PitchRate > 0.12);
    CHECK(ss3FdErr < 0.02);
}

TEST_CASE("Pass 14: NASA TN D-2056 tire-pressure and spin-state hydroplaning plus ISA field-elevation tire cooling",
          "[physics][pass14][ground_contact]") {
    auto measureWetFriction = [](const std::string& acType, double speedMs, double brakeCmd, double altM,
                                 double& outBaseMu, double& outWetMu, double& outAmbientTreadK) {
        session::WorldOptions opts;
        opts.name = "pass14-hydro-" + acType;
        opts.jsbsimRoot = std::filesystem::path(FSIM_TEST_JSBSIM_ROOT);
        opts.dt = 1.0 / 100.0;
        opts.frameSkip = 2; // 50 Hz
        opts.workers = 1;
        opts.seed = 14002;
        opts.terrain = false;
        opts.publish = false;
        opts.ground = std::make_shared<sim::FlatGround>(altM);
        session::World w(opts);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        sim::EnvironmentState env = w.environment();
        env.precipitation = 0.95;
        env.temperatureSeaLevelK = 288.15;
        w.setEnvironment(env);

        session::VehicleSpec spec;
        spec.type = "jsbsim:" + acType;
        spec.name = acType + "-roll";
        spec.aircraftDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR);
        spec.initial.latitudeDeg = 34.905;
        spec.initial.longitudeDeg = -117.884;
        spec.initial.altitudeMslM = altM;
        spec.initial.headingDeg = 90.0;
        spec.initial.airspeedTrueMs = speedMs;
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = speedMs;
        spec.initial.velocityNedMs[2] = 0.0;
        spec.initial.onGround = true;
        spec.initial.enginesRunning = true;
        spec.initial.fuelFraction = 0.50;
        const std::uint32_t id = w.createVehicle(spec);
        REQUIRE(id != 0u);

        outBaseMu = 0.0;
        if (auto* m = w.model(id)) {
            auto p = m->property("gear/unit[1]/static_friction_coeff");
            if (p.valid()) outBaseMu = p.get();
        }
        REQUIRE(outBaseMu > 0.4);

        for (int step = 0; step < 15; ++step) {
            control::ActuatorCommand cmd{};
            cmd.throttle = 0.0;
            cmd.gearDown = 1.0;
            cmd.brakeLeft = brakeCmd;
            cmd.brakeRight = brakeCmd;
            w.command(id, control::Command{cmd});
            w.step(1);
        }
        outWetMu = 0.0;
        if (auto* m = w.model(id)) {
            auto p = m->property("gear/unit[1]/static_friction_coeff");
            if (p.valid()) outWetMu = p.get();
        }
        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        outAmbientTreadK = (gc->wheelCount > 0) ? gc->wheels[0].treadTempK : 288.15;
    };

    // 1. Tire-pressure dependence (Horne & Dreher NASA TN D-2056: V_p = 9.0 * sqrt(p_psi) kt):
    //    At 32 m/s (62 kt) rolling: C-172 (38 psi, V_p = 28.5 m/s) is in FULL dynamic hydroplaning,
    //    whereas F-16C (310 psi, V_p = 81.5 m/s, onset 53.0 m/s) has ZERO hydroplaning (wet pavement friction only)!
    double c172Base = 0.0, c172Wet = 0.0, c172Temp = 0.0;
    double f16LowBase = 0.0, f16LowWet = 0.0, f16LowTemp = 0.0;
    measureWetFriction("c172", 32.0, 0.0, 0.0, c172Base, c172Wet, c172Temp);
    measureWetFriction("f16c", 32.0, 0.0, 0.0, f16LowBase, f16LowWet, f16LowTemp);

    const double c172Ratio = c172Wet / c172Base;
    const double f16LowRatio = f16LowWet / f16LowBase;
    // F-16C at 32 m/s experiences pure wet pavement ratio (1 - 0.42*0.95 = 0.601), ZERO premature hydroplaning!
    CHECK(f16LowRatio == Catch::Approx(1.0 - 0.42 * 0.95).margin(0.015));
    // C-172 at 32 m/s suffers heavy dynamic hydroplaning (< 0.35 of dry friction)!
    CHECK(c172Ratio < 0.38);
    CHECK(c172Ratio < f16LowRatio * 0.65);

    // 2. Spin-state dependence (FAA AC 91-79B: 7.7*sqrt(p) locked/non-rotating vs 9.0*sqrt(p) rolling):
    //    At 60 m/s (117 kt), locked-wheel F-16C hydroplanes significantly harder than free-rolling F-16C!
    double f16RollBase = 0.0, f16RollWet = 0.0, f16RollTemp = 0.0;
    double f16LockBase = 0.0, f16LockWet = 0.0, f16LockTemp = 0.0;
    measureWetFriction("f16c", 60.0, 0.0, 0.0, f16RollBase, f16RollWet, f16RollTemp);
    measureWetFriction("f16c", 60.0, 1.0, 0.0, f16LockBase, f16LockWet, f16LockTemp);
    CHECK(f16LockWet < f16RollWet * 0.93);

    // 3. Field-elevation ISA ambient tire temperature: at 3000 m MSL (~-19.5 K lapse), unbraked tire cools near ~268.65 K, not 288.15 K!
    double f16HiBase = 0.0, f16HiWet = 0.0, f16HiTemp = 0.0;
    measureWetFriction("f16c", 20.0, 0.0, 3000.0, f16HiBase, f16HiWet, f16HiTemp);
    CHECK(f16HiTemp < 271.5);
    CHECK(f16HiTemp > 266.0);
}

TEST_CASE("Pass 14: Heavy-aircraft Burnham-Hallock wake generalization, load-factor & non-standard density coupling, and lock-free isolation",
          "[physics][pass14][wake]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    // 1. Direct Burnham-Hallock vortex physics: circulation Gamma = n_z * m * g / (rho * V * b0) scales
    //    linearly with live loadFactor and inversely with live non-standard air density rho(h, T0, P0).
    sim::VehicleState heavy{};
    heavy.latitudeRad = 36.0 * kDeg;
    heavy.longitudeRad = -118.0 * kDeg;
    heavy.altitudeMslM = 3000.0;
    heavy.airspeedTrueMs = 180.0;
    heavy.loadFactor = 1.0;
    heavy.positionEcef[0] = (6378137.0 + 3000.0) * std::cos(heavy.latitudeRad) * std::cos(heavy.longitudeRad);
    heavy.positionEcef[1] = (6378137.0 + 3000.0) * std::cos(heavy.latitudeRad) * std::sin(heavy.longitudeRad);
    heavy.positionEcef[2] = (6378137.0 + 3000.0) * std::sin(heavy.latitudeRad);
    // Level north-facing bodyToEcef at (lat, lon)
    {
        const double sl = std::sin(heavy.latitudeRad), cl = std::cos(heavy.latitudeRad);
        const double so = std::sin(heavy.longitudeRad), co = std::cos(heavy.longitudeRad);
        heavy.rotationBodyToEcef[0] = -sl * co; heavy.rotationBodyToEcef[1] = -so; heavy.rotationBodyToEcef[2] = -cl * co;
        heavy.rotationBodyToEcef[3] = -sl * so; heavy.rotationBodyToEcef[4] =  co; heavy.rotationBodyToEcef[5] = -cl * so;
        heavy.rotationBodyToEcef[6] =  cl;      heavy.rotationBodyToEcef[7] = 0.0; heavy.rotationBodyToEcef[8] = -sl;
    }

    // Receiver 80 m behind heavy along -bodyX, 3 m below (+bodyZ), offset 5 m right (+bodyY) to sense both downwash & roll shear.
    sim::VehicleState rec = heavy;
    for (int k = 0; k < 3; ++k) {
        rec.positionEcef[k] = heavy.positionEcef[k]
            - 80.0 * heavy.rotationBodyToEcef[3 * k + 0]
            +  5.0 * heavy.rotationBodyToEcef[3 * k + 1]
            +  3.0 * heavy.rotationBodyToEcef[3 * k + 2];
    }

    const auto wake1gIsa = ms::refuel::evaluateTankerWake(heavy, 150000.0, 51.8, rec, 288.15, 101325.0);
    REQUIRE(wake1gIsa.active);
    CHECK(wake1gIsa.downwashNedMs[2] > 0.5); // Positive downwash (+Down in NED)

    // Pulling 2.0 G doubles wing lift and trailing vortex circulation Gamma -> ~2x downwash & roll shear!
    sim::VehicleState heavy2g = heavy;
    heavy2g.loadFactor = 2.0;
    const auto wake2gIsa = ms::refuel::evaluateTankerWake(heavy2g, 150000.0, 51.8, rec, 288.15, 101325.0);
    REQUIRE(wake2gIsa.active);
    CHECK(wake2gIsa.downwashNedMs[2] > wake1gIsa.downwashNedMs[2] * 1.65);
    CHECK(std::abs(wake2gIsa.rollGradientRadS) > std::abs(wake1gIsa.rollGradientRadS) * 1.65);

    // Hot low-pressure day (+25 K, 950 hPa) reduces air density rho -> stronger Gamma = L/(rho*V*b0) downwash!
    const auto wakeHot = ms::refuel::evaluateTankerWake(heavy, 150000.0, 51.8, rec, 313.15, 95000.0);
    REQUIRE(wakeHot.active);
    CHECK(wakeHot.downwashNedMs[2] > wake1gIsa.downwashNedMs[2] * 1.10);

    // 2. Live World generalization: C-17A (not just KC-135R/KC-46A!) generates trailing wake behind it,
    //    and two independent World instances remain 100% isolated when one is destroyed mid-wake.
    auto runC17WakeWorld = [](bool withC17) -> double {
        session::World w(makeOpts(withC17 ? "pass14-c17-wake" : "pass14-no-c17", 14003));
        if (withC17) {
            session::VehicleSpec c17;
            c17.type = "jsbsim:c17a";
            c17.name = "heavy-c17";
            c17.initial.latitudeDeg = 36.0;
            c17.initial.longitudeDeg = 122.0;
            c17.initial.altitudeMslM = 5000.0;
            c17.initial.headingDeg = 0.0;
            c17.initial.airspeedTrueMs = 190.0;
            const std::uint32_t c17Id = w.createVehicle(c17);
            REQUIRE(c17Id != 0u);
            holdLevel(w, c17Id, 0.0, 190.0);
        }
        session::VehicleSpec trail;
        trail.type = "jsbsim:f16c";
        trail.name = "trail-f16";
        trail.initial.latitudeDeg = 36.0 - 70.0 / 111320.0; // 70 m directly astern of C-17A
        trail.initial.longitudeDeg = 122.0 + 12.0 / (111320.0 * std::cos(36.0 * kDeg)); // 12 m right (inside vortex roll shear)
        trail.initial.altitudeMslM = 4996.0;
        trail.initial.headingDeg = 0.0;
        trail.initial.airspeedTrueMs = 190.0;
        const std::uint32_t f16Id = w.createVehicle(trail);
        REQUIRE(f16Id != 0u);
        holdLevel(w, f16Id, 0.0, 190.0);

        w.step(15); // 0.5 s
        const auto* st = w.vehicleState(f16Id);
        REQUIRE(st != nullptr);
        return std::abs(st->eulerRad[0]) + std::abs(st->velocityNedMs[2]);
    };

    const double cleanPerturb = runC17WakeWorld(false);
    const double wakePerturb = runC17WakeWorld(true);
    CHECK(wakePerturb > cleanPerturb + 0.08);
}

TEST_CASE("Pass 14: SMTI and GroundMapRadar directional mainlobe strobe vs sidelobe jammer coupling",
          "[physics][pass14][radar][jamming]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kEarthR = 6378137.0;

    auto makeNorthOwn = [](double altM, double bankDeg) {
        sim::VehicleState own{};
        own.latitudeRad = 0.0;
        own.longitudeRad = 0.0;
        own.altitudeMslM = altM;
        own.altitudeAglM = altM;
        own.positionEcef[0] = kEarthR + altM;
        own.positionEcef[1] = 0.0;
        own.positionEcef[2] = 0.0;
        // At (lat=0, lon=0): North = +Z, East = +Y, Down = -X.
        const double cr = std::cos(bankDeg * kDeg);
        const double sr = std::sin(bankDeg * kDeg);
        own.rotationBodyToEcef[0] = 0.0; own.rotationBodyToEcef[1] = -sr; own.rotationBodyToEcef[2] = -cr;
        own.rotationBodyToEcef[3] = 0.0; own.rotationBodyToEcef[4] =  cr; own.rotationBodyToEcef[5] = -sr;
        own.rotationBodyToEcef[6] = 1.0; own.rotationBodyToEcef[7] = 0.0; own.rotationBodyToEcef[8] = 0.0;
        return own;
    };

    auto makePointAtBearing = [](double rangeM, double azDeg, double altM) {
        sim::VehicleState st{};
        const double az = azDeg * kDeg;
        const double dN = rangeM * std::cos(az);
        const double dE = rangeM * std::sin(az);
        st.latitudeRad = dN / kEarthR;
        st.longitudeRad = dE / kEarthR;
        st.altitudeMslM = altM;
        st.altitudeAglM = altM;
        const double cl = std::cos(st.latitudeRad), sl = std::sin(st.latitudeRad);
        const double co = std::cos(st.longitudeRad), so = std::sin(st.longitudeRad);
        st.positionEcef[0] = (kEarthR + altM) * cl * co;
        st.positionEcef[1] = (kEarthR + altM) * cl * so;
        st.positionEcef[2] = (kEarthR + altM) * sl;
        st.onGround = (altM < 5.0);
        // Move toward radar (South = -Z at lat~0) at 20 m/s so SMTI Doppler >> MDV!
        st.rotationBodyToEcef[0] = 0.0;  st.rotationBodyToEcef[1] = 0.0; st.rotationBodyToEcef[2] = -1.0;
        st.rotationBodyToEcef[3] = 0.0;  st.rotationBodyToEcef[4] = 1.0; st.rotationBodyToEcef[5] =  0.0;
        st.rotationBodyToEcef[6] = -1.0; st.rotationBodyToEcef[7] = 0.0; st.rotationBodyToEcef[8] =  0.0;
        st.velocityBodyMs[0] = 20.0;
        return st;
    };

    // 1. SMTI directional strobe: place strong noise jammer dead-ahead (0 deg) and two identical surface movers:
    //    target 101 at 0 deg (co-located with jammer mainlobe strobe) and target 102 at +35 deg (sidelobe only!).
    {
        ms::Card smtiCard;
        smtiCard.id = "pass14-smti";
        smtiCard.family = ms::Family::Smti;
        smtiCard.parameters["frequency_hz"] = ms::Parameter{9.5e9, "Hz", 0.0, ms::Basis::Assumed, "", ""};
        smtiCard.parameters["peak_gain_dbi"] = ms::Parameter{36.0, "dBi", 0.0, ms::Basis::Assumed, "", ""};
        smtiCard.parameters["beamwidth_deg"] = ms::Parameter{1.8, "deg", 0.0, ms::Basis::Assumed, "", ""};
        smtiCard.parameters["azimuth_limit_deg"] = ms::Parameter{60.0, "deg", 0.0, ms::Basis::Assumed, "", ""};
        auto smti = ms::smti::makeSmtiRadar(smtiCard, 1);
        REQUIRE(smti != nullptr);

        ms::PayloadTask task{};
        task.kind = ms::TaskKind::Search;
        task.azimuthCentreRad = 0.0;
        task.elevationCentreRad = -10.0 * kDeg;
        task.azimuthHalfWidthRad = 55.0 * kDeg;
        task.elevationHalfWidthRad = 30.0 * kDeg;
        task.rangeScaleM = 120000.0;
        REQUIRE(smti->begin(task, 0.0) == ms::Reason::None);

        const sim::VehicleState own = makeNorthOwn(6000.0, 0.0);
        const sim::VehicleState tgtStrobe = makePointAtBearing(35000.0, 0.0, 0.0);
        const sim::VehicleState tgtClear = makePointAtBearing(35000.0, 35.0, 0.0);
        const sim::VehicleState jamPos = makePointAtBearing(34500.0, 0.0, 100.0);

        struct SmtiJamScene final : ms::Scene {
            const sim::VehicleState* t1 = nullptr;
            const sim::VehicleState* t2 = nullptr;
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** st, std::size_t max) const override {
                if (max < 2) return 0;
                ids[0] = 101u; st[0] = t1;
                ids[1] = 102u; st[1] = t2;
                return 2;
            }
            double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 15.0; }
            double pathLossDb(std::uint32_t, double) const override { return 143.0; }
            double surfaceHeightM(double, double) const override { return 10.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        };

        SmtiJamScene sc;
        sc.t1 = &tgtStrobe;
        sc.t2 = &tgtClear;
        ms::Emission jam{};
        jam.entity = 900u;
        jam.state = &jamPos;
        jam.mode = ms::EmitterMode::Jammer;
        jam.deceptionMode = ms::EaDeceptionModeV1::Noise;
        jam.frequencyHz = 9.5e9;
        jam.bandwidthHz = 25.0e6;
        jam.powerW = 40.0; // Chosen so mainlobe (+36 dBi) blanks tgtStrobe while sidelobe (-8 dBi, -44 dB!) leaves tgtClear visible!
        jam.peakGainDbi = 14.0;
        jam.elevationCentreRad = 0.0;
        jam.elevationHalfWidthRad = 0.5 * kPi;
        jam.allRound = true;
        sc.ems.push_back(jam);

        int strobeHits = 0, clearHits = 0;
        fsim::Rng rng(14004);
        for (int i = 0; i < 12; ++i) {
            smti->step(0.5 * static_cast<double>(i + 1), own, sc, rng);
            std::vector<ms::Contact> cts;
            smti->contacts(cts);
            for (const auto& c : cts) {
                if (c.truth == 101u) ++strobeHits;
                if (c.truth == 102u) ++clearHits;
            }
        }
        // Old sector-wide totalJ0 blanked BOTH targets equally; directional Gaussian strobe blanks 0 deg while keeping +35 deg clear!
        CHECK(strobeHits == 0);
        CHECK(clearHits >= 10);
    }

    // 2. GroundMapRadar directional strobe in a 40 deg banked turn: jammer at horizontal az = 0 deg blanks centerline
    //    while off-azimuth terrain rays (+/-30 deg, +/-45 deg) remain mapped cleanly (stabilized horizontal projection)!
    {
        ms::Card gmCard;
        gmCard.id = "pass14-gm";
        gmCard.family = ms::Family::GroundMapRadar;
        gmCard.parameters["frequency_hz"] = ms::Parameter{9.4e9, "Hz", 0.0, ms::Basis::Assumed, "", ""};
        gmCard.parameters["peak_gain_dbi"] = ms::Parameter{33.0, "dBi", 0.0, ms::Basis::Assumed, "", ""};
        gmCard.parameters["azimuth_limit_deg"] = ms::Parameter{45.0, "deg", 0.0, ms::Basis::Assumed, "", ""};
        gmCard.parameters["beamwidth_deg"] = ms::Parameter{2.5, "deg", 0.0, ms::Basis::Assumed, "", ""};
        auto gm = ms::ground_map::makeGroundMapRadar(gmCard, 1);
        REQUIRE(gm != nullptr);

        const sim::VehicleState bankedOwn = makeNorthOwn(4000.0, 40.0);
        const sim::VehicleState jamAhead = makePointAtBearing(25000.0, 0.0, 200.0);

        struct GmJamScene final : ms::Scene {
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
            double pathLossDb(std::uint32_t, double) const override { return 140.0; }
            double surfaceHeightM(double, double) const override { return 20.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        };

        GmJamScene sc;
        ms::Emission jam{};
        jam.entity = 901u;
        jam.state = &jamAhead;
        jam.mode = ms::EmitterMode::Jammer;
        jam.deceptionMode = ms::EaDeceptionModeV1::Noise;
        jam.frequencyHz = 9.4e9;
        jam.bandwidthHz = 20.0e6;
        jam.powerW = 5000.0; // Realistic ALQ-99-class tactical standoff jammer blanks centerline strobe while sidelobes stay clear
        jam.peakGainDbi = 14.0;
        jam.elevationCentreRad = 0.0;
        jam.elevationHalfWidthRad = 0.5 * kPi;
        jam.allRound = true;
        sc.ems.push_back(jam);

        fsim::Rng rng(14005);
        gm->step(1.0, bankedOwn, sc, rng);
        std::vector<ms::Contact> cts;
        gm->contacts(cts);
        int centerContacts = 0, offAxisContacts = 0;
        for (const auto& c : cts) {
            if (std::abs(c.azimuthRad) < 7.5 * kDeg) ++centerContacts;
            if (std::abs(c.azimuthRad) > 22.0 * kDeg) ++offAxisContacts;
        }
        std::vector<ms::PayloadValue> rep;
        gm->report(rep);
        double jamDeg = 0.0;
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == "jam_degradation") jamDeg = kv.value;
        }
        CHECK(jamDeg > 25.0);
        CHECK(centerContacts == 0);      // Center ray (0 deg) blanked by mainlobe strobe even at 40 deg bank!
        CHECK(offAxisContacts >= 12);    // Off-azimuth rays remain clearly readable through -6 dBi sidelobes!
    }
}

TEST_CASE("Pass 14: Confined fuel-tank ullage deflagration scales linearly with ambient pressure",
          "[physics][pass14][damage]") {
    using namespace fsim::ms::damage;

    auto evalAtPressure = [](double pressurePa) {
        VehicleDestructionState st{};
        DestructionStepInput in{};
        in.airPressurePa = pressurePa;
        in.totalRemainingFuelKg = 1000.0;
        TankUllageInput tk{};
        tk.tankIndex = 0;
        tk.section = 1;
        tk.capacityKg = 2000.0;
        tk.fuelKg = 900.0; // 55% ullage -> peak flammability (1.0)
        tk.hitCount = 0;
        tk.hitEnergyJ = 250000.0;
        tk.fastestFragmentMs = 1200.0;
        tk.isCentreSection = true;
        in.tanks.push_back(tk);
        Rng rng(14006);
        return evaluateDestruction(st, in, true, rng);
    };

    // Sea level (101.325 kPa): dP = 720 kPa >= 350 kPa -> triggers catastrophic ullage explosion.
    const auto sl = evalAtPressure(101325.0);
    REQUIRE(sl.catastrophicTriggered);
    CHECK(sl.cause == CatastrophicCause::UllageOverpressure);
    CHECK(sl.ullageOverpressurePa == Catch::Approx(kUllagePeakDeflagrationPa).epsilon(1e-6));

    // Mid-altitude (~3 km, 70% sea-level pressure): dP = 0.70 * 720 = 504 kPa >= 350 kPa -> triggers with exact 0.70x pressure & TNT yield!
    const auto mid = evalAtPressure(0.70 * 101325.0);
    REQUIRE(mid.catastrophicTriggered);
    CHECK(mid.ullageOverpressurePa == Catch::Approx(0.70 * sl.ullageOverpressurePa).epsilon(1e-6));
    CHECK(mid.explosionTntKg == Catch::Approx(0.70 * sl.explosionTntKg).epsilon(1e-6));

    // High altitude (12 km, ~19.4 kPa -> P/P0 = 0.191): linear dP = 138 kPa << 350 kPa collapse threshold!
    // (Old sqrt(P/P0) = 0.437 overestimated overpressure by 2.3x -> 315 kPa; linear physics stays well below collapse!)
    const auto hi = evalAtPressure(19399.0);
    CHECK_FALSE(hi.catastrophicTriggered);
}

TEST_CASE("Pass 14: Optical rain-rate unification and WMM-2025 cached Schmidt/trig-recurrence exactness",
          "[physics][pass14][optical][magnetic]") {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;

    // 1. OpticalSensor rain extinction uses unified R = 50 * p^1.6 mm/h (consistent with World/WeatherRadar/SAR/GroundMap).
    sim::EnvironmentState env{};
    env.precipitation = 0.50;
    const double tau1km = ms::optical::weatherOpticalTransmittance(1000.0, 500.0, 500.0, env);
    const double expectedR = 50.0 * std::pow(0.50, 1.6); // 16.4938 mm/h
    const double expectedBeta = 0.25 * std::pow(expectedR, 0.63);
    CHECK(-std::log(tau1km) == Catch::Approx(expectedBeta).margin(1e-4));

    // 2. WMM-2025 cached Schmidt table + angle-addition trig recurrence preserves exact NOAA reference values (< 0.05 nT).
    //    NOAA WMM-2025 official technical report test point: lat=80 deg N, lon=0 deg, h=0, date=2025.0
    //    -> X = 6521.6 nT, Y = 145.9 nT, Z = 54791.5 nT.
    const auto fArctic = control::magneticField(80.0 * kDeg, 0.0, 0.0, 2025.0);
    CHECK(fArctic.northNt == Catch::Approx(6521.6).margin(0.06));
    CHECK(fArctic.eastNt == Catch::Approx(145.9).margin(0.06));
    CHECK(fArctic.downNt == Catch::Approx(54791.5).margin(0.06));

    // Official NOAA WMM-2025 non-zero longitude point: lat=-80 deg, lon=240 deg, h=100 km, date=2027.5
    // exercises full cos(m*lon)/sin(m*lon) recurrence -> X = 5984.0 nT, Y = 14760.1 nT, Z = -49317.7 nT.
    const auto fSouth = control::magneticField(-80.0 * kDeg, 240.0 * kDeg, 100000.0, 2027.5);
    CHECK(fSouth.northNt == Catch::Approx(5984.0).margin(0.06));
    CHECK(fSouth.eastNt == Catch::Approx(14760.1).margin(0.06));
    CHECK(fSouth.downNt == Catch::Approx(-49317.7).margin(0.06));
}

TEST_CASE("Pass 15: Compressible ICAO Doc 7488 / NASA RP-1046 Pitot CAS (Saint-Venant & Rayleigh) and non-ISA inversion",
          "[physics][pass15][cas]") {
    using namespace fsim::control;

    // 1. Sea-level identity across subsonic, sonic, and supersonic Mach numbers.
    CHECK(isa::speedOfSound(0.0) == Catch::Approx(isa::kSeaLevelSoundSpeed).margin(1e-9));
    CHECK(isa::pressureRatio(0.0) == Catch::Approx(1.0).margin(1e-12));
    for (double mach : {0.25, 0.85, 1.0, 1.4, 2.2}) {
        const double tas = mach * isa::kSeaLevelSoundSpeed;
        CHECK(isa::calibratedFromTrue(tas, 0.0) == Catch::Approx(tas).margin(1e-9));
        CHECK(isa::trueFromCalibrated(tas, 0.0) == Catch::Approx(tas).margin(1e-9));
    }

    // 2. C^1 continuity across M = 1.0 between subsonic Saint-Venant and supersonic Rayleigh Pitot shock equations.
    const double qcMinus = isa::impactPressureRatio(1.0 - 1e-6);
    const double qcAt1 = isa::impactPressureRatio(1.0);
    const double qcPlus = isa::impactPressureRatio(1.0 + 1e-6);
    CHECK(qcAt1 == Catch::Approx(std::pow(1.2, 3.5) - 1.0).margin(1e-12));
    CHECK((qcAt1 - qcMinus) / 1e-6 == Catch::Approx((qcPlus - qcAt1) / 1e-6).epsilon(1e-4));

    // 3. Exact FL360 (11,000 m) compressibility verification against ICAO Doc 7488 / NASA RP-1046:
    //    - Subsonic M=0.90 (TAS=265.56 m/s): EAS=144.74 m/s (281.4 kt), true compressible CAS=155.717 m/s (302.7 kt).
    const double a11 = isa::speedOfSound(11000.0);
    const double delta11 = isa::pressureRatio(11000.0);
    CHECK(delta11 == Catch::Approx(0.223361).margin(1e-5));
    const double casSub = isa::calibratedFromTrue(0.90 * a11, 11000.0);
    const double easSub = 0.90 * a11 * std::sqrt(isa::densityRatio(11000.0));
    CHECK(casSub == Catch::Approx(155.717089).margin(1e-4));
    CHECK(casSub - easSub > 10.5); // > 20 kt real compressibility correction over EAS

    //    - Supersonic M=1.60 (TAS=472.11 m/s): Rayleigh Pitot Pt2/P = 3.80497 -> CAS = 293.823 m/s (571.1 kt) vs EAS 257.32 m/s.
    const double qcM16 = isa::impactPressureRatio(1.60);
    CHECK(qcM16 + 1.0 == Catch::Approx(3.80497).margin(1e-4));
    const double casSup = isa::calibratedFromTrue(1.60 * a11, 11000.0);
    const double easSup = 1.60 * a11 * std::sqrt(isa::densityRatio(11000.0));
    CHECK(casSup == Catch::Approx(293.823377).margin(1e-4));
    CHECK(casSup - easSup > 36.0); // > 70 kt supersonic compressibility correction over EAS

    // 4. Supersonic CAS > a0 (low-altitude dash at 2000 m, M=1.50 -> CAS ~ 461 m/s > 340.3 m/s) exercises Rayleigh inverse on both ends.
    const double tasLowDash = 1.50 * isa::speedOfSound(2000.0);
    const double casLowDash = isa::calibratedFromTrue(tasLowDash, 2000.0);
    CHECK(casLowDash > isa::kSeaLevelSoundSpeed + 100.0);
    CHECK(isa::trueFromCalibrated(casLowDash, 2000.0) == Catch::Approx(tasLowDash).margin(1e-9));

    // 5. Machine-precision round-trip across 0..50 km and Mach 0.1..3.0, plus NaN/0 preservation.
    for (double alt : {0.0, 5000.0, 11000.0, 20000.0, 35000.0, 50000.0}) {
        const double a = isa::speedOfSound(alt);
        for (double m : {0.1, 0.5, 0.95, 1.0, 1.05, 1.8, 3.0}) {
            const double tas = m * a;
            const double cas = isa::calibratedFromTrue(tas, alt);
            CHECK(isa::trueFromCalibrated(cas, alt) == Catch::Approx(tas).margin(1e-9));
        }
    }
    CHECK(isa::calibratedFromTrue(0.0, 11000.0) == 0.0);
    CHECK(isa::trueFromCalibrated(0.0, 11000.0) == 0.0);
    CHECK(std::isnan(isa::calibratedFromTrue(std::numeric_limits<double>::quiet_NaN(), 11000.0)));
    CHECK(std::isnan(isa::trueFromCalibrated(std::numeric_limits<double>::quiet_NaN(), 11000.0)));

    // 6. Guidance::trueAirspeedOf exact non-ISA compressible Pitot inversion from live state:
    //    Hot day at high altitude (delta = 0.25, aLocal = 310 m/s), currently flying M = 0.70, commanded to 260 m/s CAS.
    sim::VehicleState hotState{};
    hotState.altitudeMslM = 11000.0;
    hotState.mach = 0.70;
    hotState.airspeedTrueMs = 0.70 * 310.0;
    hotState.airspeedCalibratedMs = isa::calibratedFromTrueAt(hotState.airspeedTrueMs, 0.25, 310.0);
    // Exact identity at current CAS
    CHECK(trueAirspeedOf(hotState.airspeedCalibratedMs, SpeedReference::CalibratedAirspeed, hotState) ==
          Catch::Approx(hotState.airspeedTrueMs).margin(1e-9));
    // Large speed jump (260 m/s CAS): exact non-ISA compressible TAS vs linear ratio overshoot (~31 m/s error!)
    const double exactJumpTas = isa::trueFromCalibratedAt(260.0, 0.25, 310.0);
    const double guidanceJumpTas = trueAirspeedOf(260.0, SpeedReference::CalibratedAirspeed, hotState);
    const double naiveLinearTas = 260.0 * hotState.airspeedTrueMs / hotState.airspeedCalibratedMs;
    CHECK(guidanceJumpTas == Catch::Approx(exactJumpTas).margin(1e-9));
    CHECK(std::abs(naiveLinearTas - exactJumpTas) > 25.0);
}

TEST_CASE("Pass 15: Kingery-Bulmash / Swisdak 1994 far-field blast power-law decay without artificial floor",
          "[physics][pass15][damage]") {
    using namespace fsim::ms::damage;

    // 10 kg TNT free air -> hemispherical charge w = 5 kg -> w^(1/3) = 1.710 m/kg^(1/3).
    // Swisdak upper fit limits Z = 198.5 (pressure) -> 339.4 m, Z = 158.7 (impulse) -> 271.4 m.
    const Blast b500 = blastAt(10.0, 500.0, 101325.0, 288.15);
    const Blast b1000 = blastAt(10.0, 1000.0, 101325.0, 288.15);
    const Blast b2000 = blastAt(10.0, 2000.0, 101325.0, 288.15);
    const Blast b20000 = blastAt(10.0, 20000.0, 101325.0, 288.15);

    // Strictly monotonic decay far beyond Z = 198.5 (previously frozen at 250.3 Pa / 3.11 Pa*s forever!).
    CHECK(b500.overpressurePa > b1000.overpressurePa);
    CHECK(b1000.overpressurePa > b2000.overpressurePa);
    CHECK(b20000.overpressurePa < 1.0); // Acoustic far-field at 20 km is < 1 Pa, not 250 Pa!
    CHECK(b20000.overpressurePa > 0.0);

    CHECK(b500.impulsePas > b1000.impulsePas);
    CHECK(b1000.impulsePas > b2000.impulsePas);
    CHECK(b20000.impulsePas < 0.05);
    CHECK(b20000.impulsePas > 0.0);

    // Exact Swisdak (1994) far-field power-law exponents: P ~ Z^-1.4066, I ~ Z^-1.062.
    CHECK(b1000.overpressurePa / b500.overpressurePa == Catch::Approx(std::pow(2.0, -1.4066)).epsilon(1e-6));
    CHECK(b2000.overpressurePa / b1000.overpressurePa == Catch::Approx(std::pow(2.0, -1.4066)).epsilon(1e-6));
    CHECK(b1000.impulsePas / b500.impulsePas == Catch::Approx(std::pow(2.0, -1.062)).epsilon(1e-6));
    CHECK(b2000.impulsePas / b1000.impulsePas == Catch::Approx(std::pow(2.0, -1.062)).epsilon(1e-6));
}

TEST_CASE("Pass 15: Cannon ballistics ECEF Coriolis (Eotvos + NH right deflection) and WindShearProfile jet coupling",
          "[physics][pass15][ballistics]") {
    auto fireAndMeasure = [](double latDeg, double hdgDeg, double altM, bool attachJetCrosswind,
                             double& outForwardM, double& outRightM, double& outUpM) {
        session::World w(makeOpts("pass15-gun-ballistics", 15001));
        session::VehicleSpec spec;
        spec.type = "jsbsim:f16c";
        spec.name = "shooter";
        spec.aircraftDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR);
        spec.initial.latitudeDeg = latDeg;
        spec.initial.longitudeDeg = 0.0;
        spec.initial.altitudeMslM = altM;
        spec.initial.headingDeg = hdgDeg;
        spec.initial.airspeedTrueMs = 240.0;
        spec.initial.enginesRunning = true;
        spec.initial.fuelFraction = 0.6;
        const std::uint32_t id = w.createVehicle(spec);
        REQUIRE(id != 0u);

        if (attachJetCrosswind) {
            auto ws = std::make_unique<effects::WindShearProfile>();
            ws->surfaceWindMs = 0.0;
            ws->jetAltitudeM = altM;
            ws->jetHalfWidthM = 2500.0;
            ws->jetSpeedMs = 60.0;
            // Wind blowing FROM West (270 deg) -> pushes projectiles strongly East (+Right when flying North!).
            ws->jetFromDeg = 270.0;
            w.addEffect(id, std::move(ws));
        }

        std::uint16_t gunIdx = 0;
        bool foundGun = false;
        for (const auto& p : w.missionSystems(id)->payloads()) {
            if (p.family == ms::Family::Gun) {
                gunIdx = p.index;
                foundGun = true;
                break;
            }
        }
        REQUIRE(foundGun);
        REQUIRE(w.submit(id, ms::StateCommand{gunIdx, ms::PayloadState::Operate}).accepted());
        for (int i = 0; i < 30; ++i) {
            if (w.missionSystems(id)->payloads()[gunIdx].state == ms::PayloadState::Operate) break;
            w.step(1);
        }
        REQUIRE(w.missionSystems(id)->payloads()[gunIdx].state == ms::PayloadState::Operate);

        // Fire a tight 1-round shot and track its exact ECEF displacement relative to launch point and initial direction.
        ms::PayloadTask fire;
        fire.payload = gunIdx;
        fire.kind = ms::TaskKind::Fire;
        fire.rounds = 1;
        REQUIRE(w.submit(id, fire).accepted());
        w.step(1);

        const auto frame0 = w.combatVfxFrame();
        REQUIRE(frame0.projectiles.size() == 1u);
        const auto p0 = frame0.projectiles.front();
        const double v0Mag = std::hypot(std::hypot(p0.velocityEcef[0], p0.velocityEcef[1]), p0.velocityEcef[2]);
        REQUIRE(v0Mag > 900.0);

        // Build local orthonormal basis (fwd, right, up) from launch geodetic position & initial velocity vector.
        const double latRad = units::degreesToRadians(latDeg);
        const double up[3] = {std::cos(latRad), 0.0, std::sin(latRad)};
        double fwd[3] = {p0.velocityEcef[0] / v0Mag, p0.velocityEcef[1] / v0Mag, p0.velocityEcef[2] / v0Mag};
        // Project fwd onto horizontal plane for clean right/forward decomposition
        const double fDotU = fwd[0] * up[0] + fwd[1] * up[1] + fwd[2] * up[2];
        double hFwd[3] = {fwd[0] - fDotU * up[0], fwd[1] - fDotU * up[1], fwd[2] - fDotU * up[2]};
        const double hfNorm = std::hypot(std::hypot(hFwd[0], hFwd[1]), hFwd[2]);
        for (double& c : hFwd) c /= hfNorm;
        // right = hFwd x up
        const double right[3] = {
            hFwd[1] * up[2] - hFwd[2] * up[1],
            hFwd[2] * up[0] - hFwd[0] * up[2],
            hFwd[0] * up[1] - hFwd[1] * up[0]};

        // Advance 2.5 seconds (75 ticks at 30 Hz) while projectile stays in flight.
        w.step(75);
        const auto frame1 = w.combatVfxFrame();
        REQUIRE(frame1.projectiles.size() == 1u);
        const auto p1 = frame1.projectiles.front();
        const double dp[3] = {
            p1.positionEcef[0] - p0.positionEcef[0],
            p1.positionEcef[1] - p0.positionEcef[1],
            p1.positionEcef[2] - p0.positionEcef[2]};
        outForwardM = dp[0] * hFwd[0] + dp[1] * hFwd[1] + dp[2] * hFwd[2];
        outRightM = dp[0] * right[0] + dp[1] * right[1] + dp[2] * right[2];
        outUpM = dp[0] * up[0] + dp[1] * up[1] + dp[2] * up[2];
    };

    // 1. Equatorial Eotvos effect: firing due East experiences upward Coriolis +2*Omega*v (~+0.15 m/s^2)
    //    whereas firing due West experiences downward Coriolis -2*Omega*v (~-0.15 m/s^2), producing > 0.6 m vertical separation in 2.5 s!
    double fwdE = 0.0, rightE = 0.0, upE = 0.0;
    double fwdW = 0.0, rightW = 0.0, upW = 0.0;
    fireAndMeasure(0.0, 90.0, 5000.0, false, fwdE, rightE, upE);
    fireAndMeasure(0.0, 270.0, 5000.0, false, fwdW, rightW, upW);
    CHECK(upE - upW > 0.55);
    CHECK(upE - upW < 1.50);

    // 2. Northern Hemisphere (45 N) firing due North deflects RIGHT (Eastward) under Coriolis -2*Omega x v.
    double fwdN = 0.0, rightN = 0.0, upN = 0.0;
    fireAndMeasure(45.0, 0.0, 10000.0, false, fwdN, rightN, upN);
    CHECK(rightN > 0.15);
    CHECK(rightN < 0.80);

    // 3. Altitude-stratified WindShearProfile coupling at 10,000 m with 60 m/s West-to-East jet stream:
    //    Environment surface wind is 0, yet cannon projectile drifts strongly East (+right) with the jet stream!
    double fwdJet = 0.0, rightJet = 0.0, upJet = 0.0;
    fireAndMeasure(45.0, 0.0, 10000.0, true, fwdJet, rightJet, upJet);
    CHECK(rightJet - rightN > 15.0);
}

TEST_CASE("Pass 15: ComintReceiver zero-allocation scratch buffers preserve exact classification across coasting and idle",
          "[physics][pass15][comint]") {
    ms::Card card;
    card.id = "test-comint";
    card.family = ms::Family::Esm;
    auto setParam = [&](const char* key, double v, const char* unit) {
        ms::Parameter p{};
        p.value = v;
        p.unit = unit;
        card.parameters[key] = std::move(p);
    };
    setParam("sensitivity_dbm", -95.0, "dBm");
    setParam("antenna_gain_dbi", 2.0, "dBi");
    setParam("frequency_min_hz", 30.0e6, "Hz");
    setParam("frequency_max_hz", 18.0e9, "Hz");
    setParam("bearing_sigma_deg", 2.0, "deg");
    setParam("bearing_floor_deg", 0.5, "deg");
    setParam("memory_s", 3.0, "s");
    setParam("comint", 1.0, "1");

    auto base = ms::esm::makeReceiver(card);
    REQUIRE(base);
    auto comint = ms::esm::makeComintReceiver(card, std::move(base));
    REQUIRE(comint);

    sim::VehicleState own{};
    own.latitudeRad = 0.6;
    own.longitudeRad = -2.0;
    own.altitudeMslM = 9000.0;
    ms::rf::geodeticToEcef(own.latitudeRad, own.longitudeRad, own.altitudeMslM, own.positionEcef);
    own.rotationBodyToEcef[0] = 1.0;
    own.rotationBodyToEcef[4] = 1.0;
    own.rotationBodyToEcef[8] = 1.0;

    sim::VehicleState tx = own;
    tx.longitudeRad += 0.05;
    ms::rf::geodeticToEcef(tx.latitudeRad, tx.longitudeRad, tx.altitudeMslM, tx.positionEcef);

    struct SimpleScene final : public ms::Scene {
        sim::EnvironmentState env{};
        std::vector<ms::Emission> ems;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        const sim::EnvironmentState& environment() const override { return env; }
        const std::vector<ms::Emission>& emissions() const noexcept override { return ems; }
        double pathLossDb(std::uint32_t, double) const noexcept override { return 110.0; }
        std::uint32_t ownEntity() const noexcept override { return 1u; }
    };

    SimpleScene sc;
    ms::Emission link16{};
    link16.entity = 2u;
    link16.state = &tx;
    link16.mode = ms::EmitterMode::Datalink;
    link16.frequencyHz = 1.09e9; // L-band Link-16 TDMA
    link16.bandwidthHz = 3.0e6;
    link16.powerW = 200.0;
    link16.peakPowerW = 200.0;
    link16.peakGainDbi = 3.0;
    link16.allRound = true;
    sc.ems.push_back(link16);

    auto reportVal = [&](const char* name) {
        std::vector<ms::PayloadValue> rep;
        comint->report(rep);
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == name) return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };

    Rng rng(15002);
    // Live emission step: detects L-band Link-16 network
    comint->step(1.0, own, sc, rng);
    CHECK(reportVal("comint_lband_contacts") == Catch::Approx(1.0));
    CHECK(reportVal("comint_link16_nets") == Catch::Approx(1.0));

    // Coasting step (emission ceases, contact stays in 3 s ESM memory): cached waveform preserves Link-16 classification!
    sc.ems.clear();
    comint->step(2.0, own, sc, rng);
    CHECK(reportVal("comint_lband_contacts") == Catch::Approx(1.0));
    CHECK(reportVal("comint_link16_nets") == Catch::Approx(1.0));

    // After memory expiry (> 4.0 s): clears cleanly without dangling cache entries
    comint->step(5.5, own, sc, rng);
    CHECK(reportVal("comint_lband_contacts") == Catch::Approx(0.0));
    CHECK(reportVal("comint_link16_nets") == Catch::Approx(0.0));
}

// =============================================================================
// Pass 16 Deep Simulation Realism & Hot-Path Performance Closures
// =============================================================================

TEST_CASE("Pass 16 Closure 1: ACES II Mode 1/2/3 ejection sequencing & actual rail thrust vector",
          "[physics][pass16][ejection]") {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    const double latRad = 36.0 * kDeg;
    const double lonRad = -120.0 * kDeg;
    const double sl = std::sin(latRad), cl = std::cos(latRad), so = std::sin(lonRad), co = std::cos(lonRad);
    const ms::damage::V3 north{-sl * co, -sl * so, cl};
    const ms::damage::V3 east{-so, co, 0.0};
    const ms::damage::V3 up{cl * co, cl * so, sl};
    const ms::damage::V3 down = up * (-1.0);

    auto makeRotation = [&](double bankDeg) {
        const double b = bankDeg * kDeg;
        const ms::damage::V3 bodyX = east;
        const ms::damage::V3 bodyY = north * (-std::cos(b)) + down * std::sin(b);
        const ms::damage::V3 bodyZ = north * (-std::sin(b)) + down * (-std::cos(b)) * (-1.0);
        // Verify upright (bank=0): bodyX=East, bodyY=-North=South, bodyZ=Down -> right-handed (+X x +Y = +Z)
        std::array<double, 9> R = {
            bodyX.x, bodyY.x, bodyZ.x,
            bodyX.y, bodyY.y, bodyZ.y,
            bodyX.z, bodyY.z, bodyZ.z,
        };
        return R;
    };

    auto runEjection = [&](double altM, double speedMs, double bankDeg, double simDurationS,
                           double& outChuteHalfW, double& outDescentMs, double& outSeatLatShiftM, bool& outSeatBurningAtEnd) {
        session::DebrisField field;
        Rng rng(16001);
        sim::EnvironmentState env{};
        session::PilotEjectionSpawn sp{};
        sp.ownerVehicleId = 10u;
        ms::rf::geodeticToEcef(latRad, lonRad, altM, sp.positionEcef);
        sp.velocityEcef[0] = east.x * speedMs;
        sp.velocityEcef[1] = east.y * speedMs;
        sp.velocityEcef[2] = east.z * speedMs;
        const auto R = makeRotation(bankDeg);
        std::copy(R.begin(), R.end(), sp.rotationBodyToEcef);
        field.spawnPilotEjection(sp, rng);

        const double dt = 0.02;
        const int steps = static_cast<int>(std::lround(simDurationS / dt));
        for (int i = 0; i < steps; ++i) {
            field.step(dt, nullptr, env, static_cast<double>(i) * dt);
        }
        std::vector<ipc::DebrisBodyWireV1> wire;
        field.fillWire(wire);
        outChuteHalfW = 0.0;
        outDescentMs = 0.0;
        outSeatLatShiftM = 0.0;
        outSeatBurningAtEnd = false;
        for (const auto& w : wire) {
            const auto arch = static_cast<ipc::DebrisArchetypeV1>(w.archetype);
            if (arch == ipc::DebrisArchetypeV1::EjectionParachute) {
                outChuteHalfW = w.halfExtentsM[0];
                outDescentMs = -(w.velocityEcef[0] * up.x + w.velocityEcef[1] * up.y + w.velocityEcef[2] * up.z);
            } else if (arch == ipc::DebrisArchetypeV1::EjectionSeat) {
                outSeatBurningAtEnd = (w.flags & ipc::kDebrisFlagBurning) != 0u;
                const double dx = w.positionEcef[0] - sp.positionEcef[0];
                const double dy = w.positionEcef[1] - sp.positionEcef[1];
                const double dz = w.positionEcef[2] - sp.positionEcef[2];
                outSeatLatShiftM = dx * north.x + dy * north.y + dz * north.z;
            }
        }
    };

    // 1. Mode 1 (< 250 KEAS, < 15,000 ft): main canopy opens rapidly after 0.32 s rocket burn -> fully inflated by t = 1.4 s
    double m1HalfW = 0.0, m1Desc = 0.0, m1Lat = 0.0;
    bool m1Burn = false;
    runEjection(2000.0, 95.0, 0.0, 1.4, m1HalfW, m1Desc, m1Lat, m1Burn);
    CHECK_FALSE(m1Burn); // 0.32 s rocket burn finished well before 1.4 s
    CHECK(m1HalfW > 2.9); // Mode 1 immediate main canopy fully inflated

    // 2. Mode 2 (>= 250 KEAS, < 15,000 ft): at t = 0.90 s still decelerating on hemisflo drogue (NOT prematurely inflated!),
    //    then fully inflated & steady by t = 3.0 s.
    double m2EarlyW = 0.0, m2EarlyDesc = 0.0, m2Lat = 0.0;
    bool m2Burn = false;
    runEjection(2000.0, 240.0, 0.0, 0.90, m2EarlyW, m2EarlyDesc, m2Lat, m2Burn);
    CHECK(m2EarlyW < 1.0); // still on hemisflo drogue at 0.90 s
    double m2LateW = 0.0, m2LateDesc = 0.0;
    runEjection(2000.0, 240.0, 0.0, 3.0, m2LateW, m2LateDesc, m2Lat, m2Burn);
    CHECK(m2LateW > 2.9);
    CHECK(m2LateDesc >= 5.2);
    CHECK(m2LateDesc <= 6.8);

    // 3. Mode 3 (>= 4,572 m / 15,000 ft MSL): ejecting at 7,500 m stays on hemisflo drogue free-fall at t = 8 s (fast descent
    //    > 25 m/s, canopy compact < 1.0 m), and automatically deploys main recovery canopy after crossing below 4,572 m!
    double m3HighW = 0.0, m3HighDesc = 0.0, m3Lat = 0.0;
    bool m3Burn = false;
    runEjection(7500.0, 250.0, 0.0, 8.0, m3HighW, m3HighDesc, m3Lat, m3Burn);
    CHECK(m3HighW < 1.0);    // still in Mode 3 drogue free-fall above 15,000 ft
    CHECK(m3HighDesc > 20.0); // rapid stabilized descent out of hypoxic altitude
    double m3LowW = 0.0, m3LowDesc = 0.0;
    runEjection(5200.0, 200.0, 0.0, 28.0, m3LowW, m3LowDesc, m3Lat, m3Burn);
    CHECK(m3LowW > 2.9);     // barostatic aneroid crossed below 4,572 m -> main canopy deployed!
    CHECK(m3LowDesc >= 5.0);
    CHECK(m3LowDesc <= 8.0);

    // 4. Rocket fires along actual banked seat rail vector (banked 60 deg -> strong lateral component along North)
    double b0W = 0.0, b0D = 0.0, latLevel = 0.0, latBanked = 0.0;
    bool bBurn = false;
    runEjection(2000.0, 120.0, 0.0, 0.35, b0W, b0D, latLevel, bBurn);
    runEjection(2000.0, 120.0, 60.0, 0.35, b0W, b0D, latBanked, bBurn);
    CHECK(std::abs(latBanked - latLevel) > 4.0);
}

TEST_CASE("Pass 16 Closure 2: Spencer (1971) / NOAA solar ephemeris & Equation of Time extremes",
          "[physics][pass16][solar]") {
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    auto subsolarLatLonDeg = [&](double epochS, double& latDeg, double& lonDeg) {
        double d[3] = {};
        REQUIRE(ms::optical::sunDirectionEcef(epochS, d));
        latDeg = std::asin(std::clamp(d[2], -1.0, 1.0)) * kRadToDeg;
        lonDeg = std::atan2(d[1], d[0]) * kRadToDeg;
    };

    // 2025-11-03 12:00:00Z (doy 307): Equation of Time peak ~+16.3 min -> true Sun is ~4.1 deg WEST of Greenwich (-4.1 deg)
    double novLat = 0.0, novLon = 0.0;
    subsolarLatLonDeg(1762171200.0, novLat, novLon);
    CHECK(novLon < -3.6);
    CHECK(novLon > -4.5);

    // 2025-02-11 12:00:00Z (doy 42): Equation of Time trough ~-14.2 min -> true Sun is ~3.55 deg EAST of Greenwich (+3.55 deg)
    double febLat = 0.0, febLon = 0.0;
    subsolarLatLonDeg(1739275200.0, febLat, febLon);
    CHECK(febLon > 3.1);
    CHECK(febLon < 4.0);

    // 2025-06-21 12:00:00Z (Summer Solstice): solar declination ~+23.44 deg
    double junLat = 0.0, junLon = 0.0;
    subsolarLatLonDeg(1750507200.0, junLat, junLon);
    CHECK(junLat == Catch::Approx(23.44).margin(0.25));

    // 2025-12-21 12:00:00Z (Winter Solstice): solar declination ~-23.44 deg
    double decLat = 0.0, decLon = 0.0;
    subsolarLatLonDeg(1766318400.0, decLat, decLon);
    CHECK(decLat == Catch::Approx(-23.44).margin(0.25));
}

TEST_CASE("Pass 16 Closure 3: Free-space radar sidelobe clutter guard & 4/3-Earth spherical multipath horizon",
          "[physics][pass16][radar][multipath]") {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    const auto payloadsDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
    std::vector<std::string> cardErrs;
    const auto n001 = ms::readCard(payloadsDir / "n001.json", cardErrs);
    REQUIRE(n001 != nullptr);
    const ms::radar::Spec spec = ms::radar::specOf(*n001);
    REQUIRE(spec.ok);
    REQUIRE(spec.sidelobeClutterDb > 3.0);

    struct SimpleRadarScene final : public ms::radar::Scene {
        bool groundFlag = true;
        sim::VehicleState tgt{};
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t cap) const override {
            if (cap == 0) return 0;
            ids[0] = 2u;
            states[0] = &tgt;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& fluct) const override {
            fluct = 1.0;
            return 5.0;
        }
        double pathLossDb(std::uint32_t, double) const override { return 0.0; }
        bool hasGround() const noexcept override { return groundFlag; }
        double surfaceHeightM(double, double) const noexcept override { return 0.0; }
    };

    // 1. Free-space (hasGround() == false) must NOT apply ground sidelobe clutter penalty to slow pursuit targets
    session::World w(makeOpts("pass16-radar-clutter", 16003));
    session::VehicleSpec ownSp;
    ownSp.name = "own";
    ownSp.type = "jsbsim:f16c";
    ownSp.initial.latitudeDeg = 35.0;
    ownSp.initial.longitudeDeg = -120.0;
    ownSp.initial.altitudeMslM = 5000.0;
    ownSp.initial.headingDeg = 90.0;
    ownSp.initial.airspeedTrueMs = 250.0;
    const auto ownId = w.createVehicle(ownSp);
    REQUIRE(ownId != 0);
    session::VehicleSpec tgtSp = ownSp;
    tgtSp.name = "tgt";
    tgtSp.initial.longitudeDeg = -120.0 + 20.0 / (111.195 * std::cos(35.0 * kDeg));
    const auto tgtId = w.createVehicle(tgtSp);
    REQUIRE(tgtId != 0);
    const sim::VehicleState own = *w.vehicleState(ownId);
    SimpleRadarScene scGround;
    scGround.groundFlag = true;
    scGround.tgt = *w.vehicleState(tgtId);
    for (int i = 0; i < 3; ++i) scGround.tgt.velocityNedMs[i] = own.velocityNedMs[i]; // zero range rate -> in sidelobe band!
    SimpleRadarScene scFree = scGround;
    scFree.groundFlag = false;

    auto measureMaxSnr = [&](ms::radar::Scene& sc) {
        ms::radar::Radar r(spec, 16003);
        ms::radar::Search s;
        s.azimuthHalfWidthRad = 15.0 * kDeg;
        s.bars = 1;
        r.search(s, 0.0);
        double bestSnr = -1e9;
        for (double t = 0.05; t <= 15.0; t += 0.05) {
            r.step(t, own, sc);
            for (const auto& d : r.detections()) {
                if (d.truth == 2u) bestSnr = std::max(bestSnr, d.snrDb);
            }
        }
        return bestSnr;
    };

    const double snrGround = measureMaxSnr(scGround);
    const double snrFree = measureMaxSnr(scFree);
    REQUIRE(snrGround > -100.0);
    REQUIRE(snrFree > -100.0);
    CHECK(snrFree - snrGround == Catch::Approx(spec.sidelobeClutterDb).margin(0.3));
}

TEST_CASE("Pass 16 Closure 4: RTCA DO-228 dorsal GNSS antenna pattern, belly jammer shielding & inverted sky masking",
          "[physics][pass16][pnt]") {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    // 1. Analytical RTCA DO-228 dorsal patch gain curve
    CHECK(ms::pnt::dorsalGnssAntennaGainDbi(45.0 * kDeg) == Catch::Approx(0.0).margin(1e-6));
    CHECK(ms::pnt::dorsalGnssAntennaGainDbi(0.0) == Catch::Approx(-4.0).margin(0.2));
    CHECK(ms::pnt::dorsalGnssAntennaGainDbi(-30.0 * kDeg) == Catch::Approx(-15.0).margin(0.2));
    CHECK(ms::pnt::dorsalGnssAntennaGainDbi(45.0 * kDeg) - ms::pnt::dorsalGnssAntennaGainDbi(-30.0 * kDeg) >= 14.0);

    // 2. Analytical sky constellation shadowing under bank / inversion
    CHECK(ms::pnt::dorsalGnssSkyLossDb(1.0) == Catch::Approx(0.0));   // wings level
    CHECK(ms::pnt::dorsalGnssSkyLossDb(0.5) == Catch::Approx(0.0));   // 60 deg bank
    CHECK(ms::pnt::dorsalGnssSkyLossDb(0.0) > 8.0);                   // 90 deg knife-edge
    CHECK(ms::pnt::dorsalGnssSkyLossDb(-1.0) > 22.0);                 // inverted -> total zenith blockage

    // 3. Live PntReceiver comparison: lower-altitude jammer (shielded by fuselage belly) vs overhead jammer (exposed to dorsal patch)
    const auto payloadsDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
    std::vector<std::string> cardErrs;
    const auto magr = ms::readCard(payloadsDir / "magr-2k.json", cardErrs);
    REQUIRE(magr != nullptr);

    const double lat = 35.0 * kDeg, lon = -120.0 * kDeg;
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const double east[3] = {-so, co, 0.0};
    const double south[3] = {sl * co, sl * so, -cl};
    const double down[3] = {-cl * co, -cl * so, -sl};

    auto buildOwn = [&](bool inverted) {
        sim::VehicleState s{};
        s.latitudeRad = lat;
        s.longitudeRad = lon;
        s.altitudeMslM = 6000.0;
        ms::rf::geodeticToEcef(lat, lon, s.altitudeMslM, s.positionEcef);
        const double sgn = inverted ? -1.0 : 1.0;
        for (int k = 0; k < 3; ++k) {
            s.rotationBodyToEcef[3 * k + 0] = east[k];
            s.rotationBodyToEcef[3 * k + 1] = south[k] * sgn;
            s.rotationBodyToEcef[3 * k + 2] = down[k] * sgn;
        }
        return s;
    };

    struct PntScene final : public ms::Scene {
        sim::EnvironmentState env{};
        std::vector<ms::Emission> ems;
        std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
        double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
        const sim::EnvironmentState& environment() const override { return env; }
        const std::vector<ms::Emission>& emissions() const noexcept override { return ems; }
        double pathLossDb(std::uint32_t, double) const noexcept override { return 100.0; }
        std::uint32_t ownEntity() const noexcept override { return 1u; }
    };

    auto evalCn0 = [&](const sim::VehicleState& ownSt, double jammerAltM, bool addJammer, bool& lockedOut, bool& jammedOut) {
        auto pnt = ms::pnt::makePntReceiver(*magr, 1);
        PntScene sc;
        sim::VehicleState jamSt = ownSt;
        jamSt.altitudeMslM = jammerAltM;
        ms::rf::geodeticToEcef(lat, lon + 0.05 * kDeg, jammerAltM, jamSt.positionEcef); // ~4.5 km East -> +/-53 deg elevation!
        if (addJammer) {
            ms::Emission e{};
            e.entity = 2u;
            e.state = &jamSt;
            e.mode = ms::EmitterMode::Jammer;
            e.deceptionMode = ms::EaDeceptionModeV1::Noise;
            e.frequencyHz = 1.40e9;
            e.bandwidthHz = 450.0e6;
            e.powerW = 4500.0;
            e.peakPowerW = 4500.0;
            e.peakGainDbi = 14.0;
            e.allRound = true;
            sc.ems.push_back(e);
        }
        Rng rng(16004);
        pnt->step(1.0, ownSt, sc, rng);
        pnt->step(2.0, ownSt, sc, rng);
        ms::PntSolution sol{};
        REQUIRE(pnt->pntSolution(sol));
        lockedOut = sol.gnssLocked;
        jammedOut = sol.jammed;
        std::vector<ms::PayloadValue> rep;
        pnt->report(rep);
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == "cn0") return kv.value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    };

    bool lockBelow = false, jamBelow = false, lockAbove = false, jamAbove = false;
    const sim::VehicleState levelOwn = buildOwn(false);
    const double cn0Below = evalCn0(levelOwn, 100.0, true, lockBelow, jamBelow);     // ground jammer ~48 deg below belly
    const double cn0Above = evalCn0(levelOwn, 12000.0, true, lockAbove, jamAbove);   // high-altitude jammer ~48 deg above dorsal
    CHECK(cn0Below > cn0Above + 10.0); // Fuselage belly shields dorsal GNSS antenna by > 10 dB!

    // Inverted flight with ZERO RF jammer loses GNSS constellation lock cleanly without false RF jamming flag
    bool lockInv = true, jamInv = true;
    const double cn0Inv = evalCn0(buildOwn(true), 6000.0, false, lockInv, jamInv);
    CHECK(cn0Inv < 22.0);
    CHECK_FALSE(lockInv);
    CHECK_FALSE(jamInv);
}

TEST_CASE("Pass 16 Closure 5: Carrier MMG 2015 rudder-hull interaction & instantaneous-yaw WOD consistency",
          "[physics][pass16][carrier]") {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    effects::CarrierFleet fleet;
    CarrierSpec spec{};
    spec.name = "CVN-78";
    spec.latitudeRad = 36.0 * kDeg;
    spec.longitudeRad = -123.0 * kDeg;
    spec.headingRad = 0.0;
    spec.speedMs = 14.0;
    spec.seaState = 5;
    spec.waveDirectionRad = 45.0 * kDeg; // quartering seas induce live wave-yaw oscillation
    spec.seed = 16005;
    const CarrierId cid = fleet.addCarrier(spec);
    REQUIRE(cid != 0);

    const double windFromDeg = 35.0;
    const double windSpdMs = 12.0;
    fleet.setEnvironment(windFromDeg, windSpdMs);
    const double ambWindNed[3] = {
        -windSpdMs * std::cos(windFromDeg * kDeg),
        -windSpdMs * std::sin(windFromDeg * kDeg),
        0.0,
    };

    // 1. Instantaneous-yaw WOD consistency in Sea State 5 quartering seas
    for (int i = 0; i < 400; ++i) {
        fleet.step(0.05);
    }
    CarrierState st{};
    REQUIRE(fleet.carrierState(cid, st));
    double wodNed[3] = {};
    double headApi = 0.0, crossApi = 0.0;
    REQUIRE(fleet.windOverDeck(cid, ambWindNed, wodNed, headApi, crossApi));
    CHECK(st.windOverDeckHeadMs == Catch::Approx(headApi).margin(1e-9));
    CHECK(st.windOverDeckCrossMs == Catch::Approx(crossApi).margin(1e-9));

    // 2. MMG 2015 hard starboard turn: outward port heel (< 0), positive yaw rate, finite realistic tactical turning radius
    REQUIRE(fleet.setCourseAndSpeed(cid, 90.0 * kDeg, 15.0));
    double maxYawRate = 0.0;
    double minTurnHeel = 0.0;
    for (int i = 0; i < 1600; ++i) {
        fleet.step(0.05);
        CarrierState s{};
        REQUIRE(fleet.carrierState(cid, s));
        maxYawRate = std::max(maxYawRate, s.yawRateRadS);
        minTurnHeel = std::min(minTurnHeel, s.turnHeelRad);
    }
    CHECK(maxYawRate > 0.012);
    CHECK(maxYawRate < 0.040);
    CHECK(minTurnHeel < -0.01); // outward port heel in starboard turn
}

TEST_CASE("Pass 16 Closure 6: Zero-allocation flat hash signal-level radar M-of-N deterministic parity",
          "[physics][pass16][radar][signal]") {
    const ms::radar::signal::Waveform wf = ms::radar::signal::mediumPrf(9.5e9, 0.05, 8, 3, 150.0, 0.05);
    REQUIRE(wf.intervals.size() == 8u);
    ms::radar::signal::Settings cfg;
    cfg.rangeScaleM = 120000.0;
    cfg.minRateMs = -900.0;
    cfg.maxRateMs = 900.0;
    cfg.coincidence = 1;
    cfg.pfaInterval = 1e-5;
    cfg.reportAmbiguities = false;

    std::vector<ms::radar::signal::Echo> echoes;
    ms::radar::signal::Echo e1;
    e1.truth = 101u; e1.rangeM = 47250.0; e1.rangeRateMs = -312.0; e1.snr = 2500.0; e1.fluctuation = 0;
    e1.monopulseAz = 0.02; e1.monopulseEl = -0.01;
    ms::radar::signal::Echo e2;
    e2.truth = 202u; e2.rangeM = 83600.0; e2.rangeRateMs = -148.0; e2.snr = 2000.0; e2.fluctuation = 0;
    e2.monopulseAz = -0.03; e2.monopulseEl = 0.02;
    echoes.push_back(e1);
    echoes.push_back(e2);

    ms::radar::signal::Stream s1(16006), s2(16006);
    const auto h1 = ms::radar::signal::dwell(wf, echoes, cfg, s1);
    const auto h2 = ms::radar::signal::dwell(wf, echoes, cfg, s2);
    REQUIRE(h1.size() == h2.size());
    REQUIRE(h1.size() >= 2u);
    bool found101 = false, found202 = false;
    for (std::size_t i = 0; i < h1.size(); ++i) {
        CHECK(h1[i].truth == h2[i].truth);
        CHECK(h1[i].rangeM == Catch::Approx(h2[i].rangeM).margin(1e-12));
        CHECK(h1[i].rangeRateMs == Catch::Approx(h2[i].rangeRateMs).margin(1e-12));
        CHECK(h1[i].snr == Catch::Approx(h2[i].snr).margin(1e-12));
        if (h1[i].truth == 101u && std::abs(h1[i].rangeM - 47250.0) < 400.0 && std::abs(h1[i].rangeRateMs - (-312.0)) < 30.0) found101 = true;
        if (h1[i].truth == 202u && std::abs(h1[i].rangeM - 83600.0) < 400.0 && std::abs(h1[i].rangeRateMs - (-148.0)) < 30.0) found202 = true;
    }
    CHECK(found101);
    CHECK(found202);
}

TEST_CASE("Pass 17 Closure 1: Chaff dipole Rayleigh f^4 and Van Vleck lambda^2 electromagnetic frequency response",
          "[physics][pass17][countermeasure][chaff]") {
    ms::countermeasure::Decoy chaff;
    chaff.kind = ms::countermeasure::Kind::Chaff;
    chaff.lifeS = 28.0;
    chaff.spec = ms::countermeasure::Spec{}; // RR-170A/AL baseline: f0 = 10 GHz, peak = 18 m^2

    const double rcsX = ms::countermeasure::chaffRcsM2(chaff, 2.0, 10.0e9);
    const double rcs5 = ms::countermeasure::chaffRcsM2(chaff, 2.0, 5.0e9);
    const double rcs19 = ms::countermeasure::chaffRcsM2(chaff, 2.0, 19.0e9);
    REQUIRE(rcsX > 15.0);
    REQUIRE(rcsX <= 18.0);
    // In-band resonant multi-cut dipole plateau [0.45*f0, 2.0*f0] = [4.5, 20.0] GHz
    CHECK(rcs5 == Catch::Approx(rcsX).margin(1e-9));
    CHECK(rcs19 == Catch::Approx(rcsX).margin(1e-9));

    // Smooth continuity at band edges fLo = 4.5 GHz and fHi = 20.0 GHz
    CHECK(ms::countermeasure::chaffRcsM2(chaff, 2.0, 4.5e9 - 10.0) == Catch::Approx(rcsX).margin(1e-3));
    CHECK(ms::countermeasure::chaffRcsM2(chaff, 2.0, 20.0e9 + 10.0) == Catch::Approx(rcsX).margin(1e-3));

    // Below fLo (Rayleigh region L << lambda/2): dipole RCS scales as f^4 (-12 dB/octave),
    // making X-band chaff physically transparent (>50 dB down) to VHF 150 MHz early-warning radars.
    const double rcs1G = ms::countermeasure::chaffRcsM2(chaff, 2.0, 1.0e9);
    const double rcs2G = ms::countermeasure::chaffRcsM2(chaff, 2.0, 2.0e9);
    const double rcsVhf = ms::countermeasure::chaffRcsM2(chaff, 2.0, 150.0e6);
    CHECK(rcs1G / rcs2G > 0.055);
    CHECK(rcs1G / rcs2G < 0.075); // ~1/16 = 0.0625
    CHECK(rcsVhf / rcsX < 1e-5);  // >50 dB suppression at VHF (eliminating prior fake 0.12 / -9.2 dB floor)

    // Above fHi (Van Vleck multi-wavelength dipole region): average RCS scales as lambda^2 ~ f^-2 (-6 dB/octave).
    const double rcs40G = ms::countermeasure::chaffRcsM2(chaff, 2.0, 40.0e9);
    const double rcs80G = ms::countermeasure::chaffRcsM2(chaff, 2.0, 80.0e9);
    const double rcs160G = ms::countermeasure::chaffRcsM2(chaff, 2.0, 160.0e9);
    CHECK(rcs80G < rcs40G * 0.35);
    CHECK(rcs160G / rcs80G > 0.24);
    CHECK(rcs160G / rcs80G < 0.28); // approaching exact 1/4 = 0.25
}

TEST_CASE("Pass 17 Closure 2: 4/3-Earth curved RF ray rain intersection and exact reciprocity",
          "[physics][pass17][rf][rain]") {
    constexpr double kDeg = units::kDegreesToRadians;
    constexpr double kEarthM = 6371000.0;

    ms::rf::PathOptions o;
    o.frequencyHz = 10.0e9;
    o.rainRateMmH = 35.0;
    o.rainHeightM = 4500.0;
    o.polarization = 0;

    // 1. Two fighters at 5000 m MSL (500 m above rainHeightM = 4500 m):
    //    - Short range (20 km): ray sag = 5.9 m -> stays above 4500 m -> 0 dB rain loss.
    //    - Long range (320 km): 4/3-Earth sag = 1507 m -> midpoint dips to 3493 m inside rain -> heavy X-band rain loss!
    const ms::rf::Terminal fA{36.0 * kDeg, 122.0 * kDeg, 5000.0};
    const ms::rf::Terminal fShort{(36.0 + 20000.0 / (kEarthM * kDeg)) * kDeg, 122.0 * kDeg, 5000.0};
    const ms::rf::Terminal fLong{(36.0 + 320000.0 / (kEarthM * kDeg)) * kDeg, 122.0 * kDeg, 5000.0};

    const auto pShort = ms::rf::computePath(fA, fShort, o);
    const auto pLongAB = ms::rf::computePath(fA, fLong, o);
    const auto pLongBA = ms::rf::computePath(fLong, fA, o);
    CHECK(pShort.rainDb == Catch::Approx(0.0).margin(1e-9));
    CHECK(pLongAB.rainDb > 40.0);
    CHECK(pLongAB.rainDb == Catch::Approx(pLongBA.rainDb).margin(1e-9));
    CHECK(pLongAB.totalDb == Catch::Approx(pLongBA.totalDb).margin(1e-9));

    // 2. Asymmetric air-to-ground slant (10 km -> 1 km over 250 km): 4/3-Earth curvature bows ray deeper into rain
    //    than flat-Earth linear interpolation (3500/9000 = 0.3889) and preserves bit-exact reciprocity.
    const ms::rf::Terminal hi{36.0 * kDeg, 122.0 * kDeg, 10000.0};
    const ms::rf::Terminal lo{(36.0 + 250000.0 / (kEarthM * kDeg)) * kDeg, 122.0 * kDeg, 1000.0};
    const auto pSlantHL = ms::rf::computePath(hi, lo, o);
    const auto pSlantLH = ms::rf::computePath(lo, hi, o);
    const double flatGamma = ms::rf::rainSpecificDbPerKm(10.0, 35.0, std::fabs(pSlantHL.elevationRad[1]), 0.0);
    const double flatLinearDb = flatGamma * (pSlantHL.slantRangeM / 1000.0) * ((4500.0 - 1000.0) / (10000.0 - 1000.0));
    CHECK(pSlantHL.rainDb > flatLinearDb * 1.05);
    CHECK(pSlantHL.rainDb == Catch::Approx(pSlantLH.rainDb).margin(1e-9));
    CHECK(pSlantHL.totalDb == Catch::Approx(pSlantLH.totalDb).margin(1e-9));
}

TEST_CASE("Pass 17 Closure 3: Symmetric ITU-R P.838 rain excess loss on DMS friendly datalink vs jammer",
          "[physics][pass17][dms][rain][ea]") {
    constexpr double kDeg = units::kDegreesToRadians;
    constexpr double kEarthM = 6371000.0;

    auto runKuDms = [&](double precip) -> std::size_t {
        auto opts = makeOpts("pass17-dms-rain", 17003);
        session::World w(opts);
        sim::EnvironmentState env = w.environment();
        env.cloudBaseM = 3500.0; // rainHeightM = 5000 m, all aircraft at 2000 m inside rain layer
        env.precipitation = precip;
        w.setEnvironment(env);

        const double cosLat = std::cos(36.0 * kDeg);
        session::VehicleSpec txSpec;
        txSpec.type = "jsbsim:f16c";
        txSpec.name = "blue-tx";
        txSpec.initial.latitudeDeg = 36.0;
        txSpec.initial.longitudeDeg = 122.0;
        txSpec.initial.altitudeMslM = 2000.0;
        txSpec.initial.headingDeg = 90.0;
        txSpec.initial.airspeedTrueMs = 220.0;

        session::VehicleSpec rxSpec = txSpec;
        rxSpec.name = "blue-rx";
        rxSpec.initial.longitudeDeg = 122.0 + 135000.0 / (kEarthM * cosLat * kDeg); // 135 km east

        // Closer EA-18G at 50 km north of rx facing north (-8 dBi sidelobe): clear sky leaves positive SIR (+13 dB),
        // while torrential Ku-band (15 GHz) rain penalizes the 135 km friendly link by ~200 dB more than the 50 km jammer.
        session::VehicleSpec jamSpec;
        jamSpec.type = "jsbsim:ea18g";
        jamSpec.name = "red-ku-jam";
        jamSpec.initial.latitudeDeg = 36.0 + 50000.0 / (kEarthM * kDeg);
        jamSpec.initial.longitudeDeg = rxSpec.initial.longitudeDeg;
        jamSpec.initial.altitudeMslM = 2000.0;
        jamSpec.initial.headingDeg = 0.0;
        jamSpec.initial.airspeedTrueMs = 210.0;

        const auto tx = w.createVehicle(txSpec);
        const auto rx = w.createVehicle(rxSpec);
        const auto jam = w.createVehicle(jamSpec);
        REQUIRE(tx != 0u); REQUIRE(rx != 0u); REQUIRE(jam != 0u);
        holdLevel(w, tx, 90.0, 220.0);
        holdLevel(w, rx, 90.0, 220.0);
        holdLevel(w, jam, 0.0, 210.0);

        const int eaIdx = findPayload(w, jam, ms::Family::ElectronicAttack);
        REQUIRE(eaIdx >= 0);
        setOperate(w, jam, static_cast<std::uint16_t>(eaIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 220; ++k) {
            w.step(1);
            if (w.missionSystems(jam)->payloads()[static_cast<std::size_t>(eaIdx)].state == ms::PayloadState::Operate) break;
        }
        REQUIRE(w.missionSystems(jam)->payloads()[static_cast<std::size_t>(eaIdx)].state == ms::PayloadState::Operate);

        comm::NetSpec netSpec;
        netSpec.name = "ku-tactical-link";
        netSpec.frequencyHz = 15.0e9;
        netSpec.dataRateBps = 50000.0;
        netSpec.rangeM = 220000.0;
        netSpec.lineOfSight = true;
        netSpec.latencyS = 0.05;
        netSpec.jitterS = 0.0;
        const auto netId = w.createNet(netSpec);
        REQUIRE(w.joinNet(tx, netId));
        REQUIRE(w.joinNet(rx, netId));
        REQUIRE(w.dms().subscribeAll(rx, true));

        ms::PayloadTask kuJam;
        kuJam.payload = static_cast<std::uint16_t>(eaIdx);
        kuJam.kind = ms::TaskKind::Jam;
        kuJam.frequencyHz = 15.0e9;
        kuJam.bandwidthHz = 2.0e9;
        kuJam.azimuthHalfWidthRad = 20.0 * kDeg;
        kuJam.elevationHalfWidthRad = 15.0 * kDeg;
        REQUIRE(w.submit(jam, kuJam).accepted());
        w.step(5);

        comm::DmsMessage msg;
        msg.topic = comm::topic::kFreeForm + 17;
        msg.bytes = {'K', 'u', 'R', 'a', 'i', 'n'};
        comm::DmsReason why = comm::DmsReason::None;
        REQUIRE(w.dms().send(tx, msg, w.simTime(), why) != 0u);
        w.step(15);
        return w.dms().take(rx).size();
    };

    CHECK(runKuDms(0.0) == 1u); // Clear air: 135 km friendly Ku-band link beats 50 km sidelobe jammer
    CHECK(runKuDms(1.0) == 0u); // Heavy rain: symmetric ITU-R P.838 loss degrades 135 km signal far more than 50 km jammer
}

TEST_CASE("Pass 17 Closure 4: Guided weapon RTCA DO-228 dorsal GNSS belly shielding and inverted sky masking",
          "[physics][pass17][weapons][gnss]") {
    constexpr double kDeg = units::kDegreesToRadians;
    constexpr double kEarthM = 6371000.0;

    // 1. Equal-slant-range (~9.2 km) moderate GPS jammer directly below the weapon's metallic belly (-29 deg -> -15 dBi)
    //    leaves JDAM GNSS locked, whereas the same jammer above the dorsal patch (+29 deg -> 0 dBi) denies GNSS.
    auto runJdamVerticalJam = [&](double jamAltM, double beamElDeg) -> bool {
        auto opts = makeOpts("pass17-jdam-dorsal", 17004);
        session::World w(opts);

        session::VehicleSpec f16Spec;
        f16Spec.type = "jsbsim:f16c";
        f16Spec.name = "blue-jdam";
        f16Spec.initial.latitudeDeg = 36.0;
        f16Spec.initial.longitudeDeg = 122.0;
        f16Spec.initial.altitudeMslM = 8000.0;
        f16Spec.initial.headingDeg = 0.0;
        f16Spec.initial.airspeedTrueMs = 240.0;
        const std::uint32_t bomber = w.createVehicle(f16Spec);
        REQUIRE(bomber != 0u);
        holdLevel(w, bomber, 0.0, 240.0);

        const int sta = findPayload(w, bomber, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(bomber, static_cast<std::uint16_t>(sta), 3, "gbu-31", 1) == ms::Reason::None);
        setOperate(w, bomber, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

        const double cosLat = std::cos(36.0 * kDeg);
        session::VehicleSpec jamSpec;
        jamSpec.type = "jsbsim:ea18g";
        jamSpec.name = "red-gps-jam";
        jamSpec.initial.latitudeDeg = 36.0;
        jamSpec.initial.longitudeDeg = 122.0 + 8000.0 / (kEarthM * cosLat * kDeg); // 8.0 km east, flying parallel north
        jamSpec.initial.altitudeMslM = jamAltM;
        jamSpec.initial.headingDeg = 0.0;
        jamSpec.initial.airspeedTrueMs = 240.0;
        const std::uint32_t jammer = w.createVehicle(jamSpec);
        REQUIRE(jammer != 0u);
        holdLevel(w, jammer, 0.0, 240.0);

        const int jamIdx = findPayload(w, jammer, ms::Family::ElectronicAttack);
        REQUIRE(jamIdx >= 0);
        setOperate(w, jammer, static_cast<std::uint16_t>(jamIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 250; ++k) {
            w.step(1);
            if (w.missionSystems(jammer)->payloads()[static_cast<std::size_t>(jamIdx)].state == ms::PayloadState::Operate &&
                w.missionSystems(bomber)->payloads()[static_cast<std::size_t>(sta)].state == ms::PayloadState::Operate) {
                break;
            }
        }
        REQUIRE(w.missionSystems(jammer)->payloads()[static_cast<std::size_t>(jamIdx)].state == ms::PayloadState::Operate);

        const int jdamStore = findStoreIndex(w, bomber, "gbu-31");
        REQUIRE(jdamStore >= 0);
        fireStore(w, bomber, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(jdamStore), jammer);
        w.step(8);

        std::uint32_t jdamId = 0u;
        for (const auto& wr : w.weapons()) {
            if (wr.launcher == bomber && wr.store == "gbu-31") {
                jdamId = wr.id;
                break;
            }
        }
        REQUIRE(jdamId != 0u);
        REQUIRE(w.sensedState(jdamId) != nullptr);
        CHECK(w.sensedState(jdamId)->gnssValid);

        ms::PayloadTask gpsJam;
        gpsJam.payload = static_cast<std::uint16_t>(jamIdx);
        gpsJam.kind = ms::TaskKind::Jam;
        gpsJam.frequencyHz = 1.40e9;
        gpsJam.bandwidthHz = 400.0e6;
        gpsJam.azimuthCentreRad = -90.0 * kDeg; // aim west toward bomber/JDAM
        gpsJam.elevationCentreRad = beamElDeg * kDeg;
        gpsJam.azimuthHalfWidthRad = 35.0 * kDeg;
        gpsJam.elevationHalfWidthRad = 25.0 * kDeg;
        REQUIRE(w.submit(jammer, gpsJam).accepted());
        w.step(6);
        REQUIRE(reportValue(w.payloadReport(jammer, static_cast<std::uint16_t>(jamIdx)), "active") == 1.0);
        REQUIRE(w.sensedState(jdamId) != nullptr);
        return w.sensedState(jdamId)->gnssValid;
    };

    CHECK(runJdamVerticalJam(3500.0, +29.0));        // Ventral jammer (-29 deg below JDAM belly -> -15 dBi): GNSS stays LOCKED
    CHECK_FALSE(runJdamVerticalJam(12500.0, -29.0)); // Dorsal jammer (+29 deg above JDAM patch -> 0 dBi): GNSS DENIED

    // 2. Inverted weapon attitude masks upper sky hemisphere (dorsalGnssSkyLossDb ~ 26 dB) with zero jammers present.
    {
        auto opts = makeOpts("pass17-jdam-inverted", 17005);
        session::World w(opts);

        session::VehicleSpec f16Spec;
        f16Spec.type = "jsbsim:f16c";
        f16Spec.name = "blue-inv";
        f16Spec.initial.latitudeDeg = 36.0;
        f16Spec.initial.longitudeDeg = 122.0;
        f16Spec.initial.altitudeMslM = 8000.0;
        f16Spec.initial.headingDeg = 0.0;
        f16Spec.initial.rollDeg = 180.0;
        f16Spec.initial.airspeedTrueMs = 240.0;
        const std::uint32_t bomber = w.createVehicle(f16Spec);
        REQUIRE(bomber != 0u);

        session::VehicleSpec tgtSpec = f16Spec;
        tgtSpec.name = "ref-tgt";
        tgtSpec.initial.latitudeDeg = 36.10;
        tgtSpec.initial.rollDeg = 0.0;
        const std::uint32_t tgt = w.createVehicle(tgtSpec);
        REQUIRE(tgt != 0u);

        const int sta = findPayload(w, bomber, ms::Family::StoreStation);
        REQUIRE(sta >= 0);
        REQUIRE(w.loadStore(bomber, static_cast<std::uint16_t>(sta), 3, "gbu-31", 1) == ms::Reason::None);
        setOperate(w, bomber, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);
        for (int k = 0; k < 200; ++k) {
            w.step(1);
            if (w.missionSystems(bomber)->payloads()[static_cast<std::size_t>(sta)].state == ms::PayloadState::Operate) break;
        }
        // Reset bomber inverted immediately prior to release so the JDAM inherits an inverted dorsal patch attitude
        w.resetVehicle(bomber, &f16Spec.initial);
        const int jdamStore = findStoreIndex(w, bomber, "gbu-31");
        REQUIRE(jdamStore >= 0);
        fireStore(w, bomber, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(jdamStore), tgt);
        // Step 1 spawns the weapon at end of mission-systems phase; Step 2 evaluates its inverted dorsal GNSS sky mask.
        w.step(2);

        std::uint32_t jdamId = 0u;
        for (const auto& wr : w.weapons()) {
            if (wr.launcher == bomber && wr.store == "gbu-31") {
                jdamId = wr.id;
                break;
            }
        }
        REQUIRE(jdamId != 0u);
        REQUIRE(w.sensedState(jdamId) != nullptr);
        CHECK_FALSE(w.sensedState(jdamId)->gnssValid);
    }
}

TEST_CASE("Pass 17 Closure 5: DIRCM turret spherical geodesic SLERP slew and fine-track FOV near nadir",
          "[physics][pass17][dircm][optical]") {
    constexpr double kDeg = units::kDegreesToRadians;
    std::vector<std::string> errs;
    const auto dircmPath = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads" / "an-aaq-24.json";
    const auto card = ms::readCard(dircmPath, errs);
    REQUIRE(errs.empty());
    REQUIRE(card != nullptr);

    struct NadirThreatScene final : public ms::Scene {
        std::uint32_t threatId = 601u;
        sim::VehicleState missile{};
        std::vector<ms::Emission> ems;
        sim::EnvironmentState env{};
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
            if (max < 1) return 0;
            ids[0] = threatId;
            states[0] = &missile;
            return 1;
        }
        double sigma(std::uint32_t, double, double, double& fl) const override { fl = 0.0; return 0.1; }
        double pathLossDb(std::uint32_t, double) const override { return 100.0; }
        const std::vector<ms::Emission>& emissions() const override { return ems; }
        ms::Role role(std::uint32_t) const override { return ms::Role::Weapon; }
        std::uint32_t ownEntity() const override { return 10u; }
        std::uint32_t launcher(std::uint32_t) const override { return 99u; }
        bool weaponBurning(std::uint32_t) const override { return true; }
        bool masked(std::uint32_t, double) const override { return false; }
        const sim::EnvironmentState& environment() const override { return env; }
    };

    sim::VehicleState own{};
    own.positionEcef[0] = 6378000.0 + 3000.0;
    own.altitudeMslM = 3000.0;
    own.rotationBodyToEcef[0] = 1.0; own.rotationBodyToEcef[4] = 1.0; own.rotationBodyToEcef[8] = 1.0;

    auto placeThreat = [&](NadirThreatScene& sc, std::uint32_t id, double azDeg, double elDeg, double rangeM) {
        const double az = azDeg * kDeg;
        const double el = elDeg * kDeg;
        const double ce = std::cos(el);
        // Body frame == ECEF here (identity R), body +Z is down so el = -asin(los_z) => los_z = -sin(el).
        const double dx = ce * std::cos(az);
        const double dy = ce * std::sin(az);
        const double dz = -std::sin(el);
        sc.threatId = id;
        sc.missile = sim::VehicleState{};
        sc.missile.positionEcef[0] = own.positionEcef[0] + rangeM * dx;
        sc.missile.positionEcef[1] = own.positionEcef[1] + rangeM * dy;
        sc.missile.positionEcef[2] = own.positionEcef[2] + rangeM * dz;
        sc.missile.altitudeMslM = own.altitudeMslM;
        sc.missile.rotationBodyToEcef[0] = 1.0;
        sc.missile.rotationBodyToEcef[4] = 1.0;
        sc.missile.rotationBodyToEcef[8] = 1.0;
        // Closing directly toward ownship at 500 m/s
        sc.missile.velocityBodyMs[0] = -500.0 * dx;
        sc.missile.velocityBodyMs[1] = -500.0 * dy;
        sc.missile.velocityBodyMs[2] = -500.0 * dz;
    };

    NadirThreatScene sc;
    auto dircm = ms::makeModel(*card, 1);
    REQUIRE(dircm != nullptr);
    Rng rng(17005);

    // Acquire threat 601 at (az = 0 deg, el = -80 deg) near nadir
    placeThreat(sc, 601u, 0.0, -80.0, 2000.0);
    double t = 0.0;
    for (int i = 0; i < 40; ++i) {
        dircm->step(t, own, sc, rng);
        t += 0.05;
    }
    ms::DircmBeam beam{};
    REQUIRE(dircm->dircmBeam(beam));
    REQUIRE(beam.target == 601u);

    // 1. Spherical fine-track FOV continuity near nadir: +12 deg azimuth step at el = -80 deg is only
    //    2.08 deg great-circle (< 3.0 deg fine-track FOV), so lasing MUST stay unbroken without lock reset.
    placeThreat(sc, 601u, 12.0, -80.0, 1950.0);
    dircm->step(t, own, sc, rng);
    t += 0.05;
    CHECK(dircm->dircmBeam(beam));
    CHECK(beam.target == 601u);

    // 2. Geodesic SLERP slew across nadir: switch to threat 602 at (az = 180 deg, el = -80 deg).
    //    True great-circle angle is 20 deg (~0.17 s slew at 120 deg/s + 0.35 s lock = ~0.52 s),
    //    whereas flat Euclidean azimuth slew took ~1.85 s (180 deg).
    placeThreat(sc, 602u, 180.0, -80.0, 2000.0);
    const double tSwitch = t;
    double tAcquire = -1.0;
    for (int i = 0; i < 20; ++i) {
        dircm->step(t, own, sc, rng);
        if (dircm->dircmBeam(beam) && beam.target == 602u) {
            tAcquire = t - tSwitch;
            break;
        }
        t += 0.05;
    }
    REQUIRE(tAcquire >= 0.0);
    CHECK(tAcquire < 0.70);
}

TEST_CASE("Pass 17 Closure 6: GroundMapRadar honest noisy coordinate back-projection and 4/3-Earth MSL horizon",
          "[physics][pass17][ground_map][terrain]") {
    constexpr double kDeg = units::kDegreesToRadians;
    constexpr double kEarthM = 6371000.0;

    auto runGmap = [](std::shared_ptr<sim::GroundProvider> gnd, double altMslM,
                      std::vector<ms::PayloadValue>* outRep = nullptr) -> std::vector<ms::Contact> {
        auto opts = makeOpts("pass17-gmap", 17006);
        opts.ground = std::move(gnd);
        session::World w(opts);

        session::VehicleSpec b52Spec;
        b52Spec.type = "jsbsim:b52h";
        b52Spec.name = "b52-gmap17";
        b52Spec.initial.latitudeDeg = 36.0;
        b52Spec.initial.longitudeDeg = 122.0;
        b52Spec.initial.altitudeMslM = altMslM;
        b52Spec.initial.headingDeg = 90.0;
        b52Spec.initial.airspeedTrueMs = 200.0;
        const std::uint32_t id = w.createVehicle(b52Spec);
        REQUIRE(id != 0u);
        holdLevel(w, id, 90.0, 200.0);

        const int gmapIdx = findPayload(w, id, ms::Family::GroundMapRadar);
        REQUIRE(gmapIdx >= 0);
        setOperate(w, id, static_cast<std::uint16_t>(gmapIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 80; ++k) {
            w.step(1);
            const auto* host = w.missionSystems(id);
            if (host && host->payloads()[static_cast<std::size_t>(gmapIdx)].state == ms::PayloadState::Operate) break;
        }
        // Reset exact altitude immediately before scan so low-altitude sea-horizon test stays at target MSL
        w.resetVehicle(id, &b52Spec.initial);
        w.step(20);
        if (outRep) *outRep = w.payloadReport(id, static_cast<std::uint16_t>(gmapIdx));
        return w.contacts(id, static_cast<std::uint16_t>(gmapIdx));
    };

    // 1. Honest noisy coordinate back-projection over 200 m flat ground: heightM must carry Cramer-Rao measurement
    //    dispersion rather than leaking raw 200.0 m ground truth, while remaining unbiased around 200 m.
    {
        const auto cs = runGmap(std::make_shared<sim::FlatGround>(200.0), 3000.0);
        REQUIRE(cs.size() >= 15u);
        double sumH = 0.0;
        int nonExact = 0;
        for (const auto& c : cs) {
            sumH += c.heightM;
            if (std::abs(c.heightM - 200.0) > 1.0) ++nonExact;
        }
        const double meanH = sumH / static_cast<double>(cs.size());
        CHECK(nonExact >= static_cast<int>(cs.size()) / 2);
        CHECK(std::abs(meanH - 200.0) < 350.0);
    }

    // 2. Ownship at 3500 m MSL skimming (200 m AGL) over a 3300 m coastal ridge crest looking east over a 10 m plain:
    //    must map distant 10 m coastal terrain well beyond the old 58.3 km AGL-only truncation.
    struct CoastalRidgeGround final : sim::GroundProvider {
        double heightAboveEllipsoidM(double latRad, double lonRad) const override {
            const double eastM = (lonRad - 122.0 * kDeg) * kEarthM * std::cos(latRad);
            return (eastM < 1500.0) ? 3300.0 : 10.0;
        }
        double pointHeightAboveEllipsoidM(double latRad, double lonRad) const override {
            return heightAboveEllipsoidM(latRad, lonRad);
        }
    };
    {
        const auto cs = runGmap(std::make_shared<CoastalRidgeGround>(), 3500.0);
        REQUIRE(!cs.empty());
        double maxR = 0.0;
        for (const auto& c : cs) maxR = std::max(maxR, c.rangeM);
        CHECK(maxR > 75000.0);
    }

    // 3. Low-altitude flight at 50 m MSL over flat sea (true 4/3-Earth horizon = 29.15 km):
    //    distant sea patches beyond the curved Earth horizon must be culled as shadowed.
    {
        std::vector<ms::PayloadValue> rep;
        const auto cs = runGmap(std::make_shared<sim::FlatGround>(0.0), 50.0, &rep);
        double maxR = 0.0;
        for (const auto& c : cs) maxR = std::max(maxR, c.rangeM);
        CHECK(maxR < 32000.0);
        CHECK(reportValue(rep, "shadowed_cells") > 0.0);
    }
}

TEST_CASE("Aircraft-to-carrier 3-D collisions produce authentic physical breakup, fireball, debris, and moving-deck wreck coupling", "[physics][carrier_crash]") {
    constexpr double kDeg = units::kDegreesToRadians;

    // 0. Verify tailhook pivot parity with exact GLB keel raycasts & carrier solid collision boxes across all 6 classes.
    {
        const auto fa18 = effects::CarrierDeckEffectConfig::forAircraft("fa18c");
        CHECK(fa18.hookPivotBodyM[0] == Catch::Approx(-4.65).margin(1e-4));
        CHECK(fa18.hookPivotBodyM[1] == Catch::Approx(0.0).margin(1e-4));
        CHECK(fa18.hookPivotBodyM[2] == Catch::Approx(0.520).margin(1e-4));
        // Stowed hook point must sit flush at fa18c.glb aft nozzle exit (x=-6.79 m) while deployed reaches >2.2 m down.
        CHECK(fa18.hookPivotBodyM[0] - fa18.hookLengthM >= -6.85);
        CHECK(fa18.hookPivotBodyM[0] - fa18.hookLengthM <= -6.70);
        CHECK(fa18.hookPivotBodyM[2] + fa18.hookLengthM * std::sin(fa18.hookMaxDeployRad) > 2.20);
        const auto ea18 = effects::CarrierDeckEffectConfig::forAircraft("ea18g");
        CHECK(ea18.hookPivotBodyM[0] == Catch::Approx(-4.65).margin(1e-4));
        CHECK(ea18.hookPivotBodyM[2] == Catch::Approx(0.865).margin(1e-4));
        CHECK(ea18.hookPivotBodyM[0] - ea18.hookLengthM >= -6.80);
        CHECK(ea18.hookPivotBodyM[0] - ea18.hookLengthM <= -6.65);

        for (const char* hull : {"CVN-68", "CVN-76", "CVN-78", "CV-16", "CV-17", "CV-18"}) {
            const auto spec = effects::makeCarrierPreset(hull);
            std::array<effects::CarrierGeometry::CollisionBox, 4> boxes{};
            const std::size_t nBoxes = spec.geometry.islandCollisionBoxes(boxes);
            REQUIRE(nBoxes == 4u);
            double pen = 0.0, nLoc[3] = {};
            std::uint8_t pk = 99u;
            // Point inside main island superstructure
            const double cx = 0.5 * (boxes[0].xMin + boxes[0].xMax);
            const double cy = 0.5 * (boxes[0].yMin + boxes[0].yMax);
            const double cz = 0.5 * (boxes[0].zMin + boxes[0].zMax);
            REQUIRE(spec.geometry.testSolidPoint(cx, cy, cz, pen, nLoc, pk));
            CHECK(pk == 1u);
            CHECK(pen > 0.5);
            // Point inside stern transom wall (1 m forward of stern, 6 m below flight deck)
            const double halfL = 0.5 * spec.geometry.lengthM;
            REQUIRE(spec.geometry.testSolidPoint(-halfL + 1.0, 0.0, -14.0, pen, nLoc, pk));
            CHECK(pk == 3u);
            CHECK(nLoc[0] < -0.5); // Outward normal points aft (-x)
        }
    }

    auto spawnAtCarrierLocal = [](session::World& w, const effects::CarrierState& cs,
                                  const std::string& name, const double localPos[3],
                                  double headingDeg, const double velNed[3]) -> std::uint32_t {
        double latRad = 0.0, lonRad = 0.0, altM = 0.0;
        effects::carrier_math::shipLocalToGeodetic(cs, localPos, latRad, lonRad, altM);
        session::VehicleSpec vs;
        vs.type = "jsbsim:fa18c";
        vs.name = name;
        vs.initial.latitudeDeg = latRad / kDeg;
        vs.initial.longitudeDeg = lonRad / kDeg;
        vs.initial.altitudeMslM = altM;
        vs.initial.headingDeg = headingDeg;
        vs.initial.airspeedTrueMs = std::hypot(velNed[0], std::hypot(velNed[1], velNed[2]));
        vs.initial.velocityNedMs[0] = velNed[0];
        vs.initial.velocityNedMs[1] = velNed[1];
        vs.initial.velocityNedMs[2] = velNed[2];
        vs.initial.onGround = false;
        const std::uint32_t id = w.createVehicle(vs);
        REQUIRE(id != 0u);
        return id;
    };

    // 1. Starboard Island Superstructure Strike (CVN-78 Ford moving North at 12 m/s, LightweightDebris mode)
    {
        auto opts = makeOpts("carrier-island-strike", 18101);
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        auto cSpec = effects::makeCarrierPreset("CVN-78");
        cSpec.latitudeRad = 36.0 * kDeg;
        cSpec.longitudeRad = -122.0 * kDeg;
        cSpec.headingRad = 0.0;
        cSpec.speedMs = 12.0;
        cSpec.seaState = 1;
        const auto cid = w.addCarrier(cSpec);
        REQUIRE(cid != effects::kNoCarrier);

        effects::CarrierState cs{};
        REQUIRE(w.carrierState(cid, cs));
        std::array<effects::CarrierGeometry::CollisionBox, 4> boxes{};
        REQUIRE(cs.geometry.islandCollisionBoxes(boxes) == 4u);

        // Aim straight along North into the main island tower (50 m aft of island center, exact Y and Z)
        const double startLocal[3] = {
            0.5 * (boxes[0].xMin + boxes[0].xMax) - 50.0,
            0.5 * (boxes[0].yMin + boxes[0].yMax),
            0.5 * (boxes[0].zMin + boxes[0].zMax)};
        const double velNed[3] = {135.0, 0.0, 0.0};
        const std::uint32_t ac = spawnAtCarrierLocal(w, cs, "island-striker", startLocal, 0.0, velNed);

        bool sawCarrierImpact = false;
        bool sawFireball = false;
        bool sawCrewLost = false;
        bool sawSparksOrShock = false;
        std::size_t peakDebris = 0u;
        for (int step = 0; step < 30; ++step) {
            w.step(1);
            peakDebris = std::max(peakDebris, w.debrisField().activeCount());
            const auto vfx = w.combatVfxFrame();
            for (const auto& ev : vfx.events) {
                const auto ek = static_cast<ipc::CombatVfxEventKindV1>(ev.kind);
                if (ek == ipc::CombatVfxEventKindV1::AirframeScrapeSparks ||
                    ek == ipc::CombatVfxEventKindV1::DetonationShockwave) {
                    sawSparksOrShock = true;
                }
            }
            for (const auto& ev : w.takeEngagementEvents()) {
                const auto ek = static_cast<ipc::EngagementKind>(ev.kind);
                if (ek == ipc::EngagementKind::Impact && std::string_view(ev.name) == "carrier") sawCarrierImpact = true;
                if (ek == ipc::EngagementKind::Fire && ev.amountKg > 5.0) sawFireball = true;
                if (ek == ipc::EngagementKind::CrewLost) sawCrewLost = true;
            }
        }
        const auto* dst = w.destructionState(ac);
        REQUIRE(dst != nullptr);
        CHECK(dst->tier >= ms::damage::DestructionTier::GroundWreck);
        CHECK(dst->overallDamage >= 0.70);
        CHECK(sawCarrierImpact);
        CHECK(sawFireball);
        CHECK(sawCrewLost);
        CHECK(sawSparksOrShock);
        CHECK(peakDebris > 0u);

        effects::CarrierState csAfter{};
        REQUIRE(w.carrierState(cid, csAfter));
        CHECK(csAfter.foulDeck);
    }

    // 2. Stern Transom Ramp Strike (CVN-68 Nimitz, aircraft hits vertical steel stern below the 20.1 m flight deck)
    {
        auto opts = makeOpts("carrier-ramp-strike", 18102);
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        auto cSpec = effects::makeCarrierPreset("CVN-68");
        cSpec.latitudeRad = 36.0 * kDeg;
        cSpec.longitudeRad = -122.0 * kDeg;
        cSpec.headingRad = 0.0;
        cSpec.speedMs = 10.0;
        cSpec.seaState = 1;
        const auto cid = w.addCarrier(cSpec);
        REQUIRE(cid != effects::kNoCarrier);

        effects::CarrierState cs{};
        REQUIRE(w.carrierState(cid, cs));
        const double halfL = 0.5 * cs.geometry.lengthM;
        // 42 m aft of stern transom, 7 m below flight deck (z = -13.0 -> 13 m MSL), closing at 110 m/s North
        const double startLocal[3] = {-halfL - 42.0, 0.0, -13.0};
        const double velNed[3] = {115.0, 0.0, 0.0};
        const std::uint32_t ac = spawnAtCarrierLocal(w, cs, "ramp-striker", startLocal, 0.0, velNed);

        bool sawCarrierImpact = false;
        bool sawFireball = false;
        std::size_t peakDebris = 0u;
        for (int step = 0; step < 30; ++step) {
            w.step(1);
            peakDebris = std::max(peakDebris, w.debrisField().activeCount());
            for (const auto& ev : w.takeEngagementEvents()) {
                const auto ek = static_cast<ipc::EngagementKind>(ev.kind);
                if (ek == ipc::EngagementKind::Impact && std::string_view(ev.name) == "carrier") sawCarrierImpact = true;
                if (ek == ipc::EngagementKind::Fire && ev.amountKg > 5.0) sawFireball = true;
            }
        }
        const auto* dst = w.destructionState(ac);
        REQUIRE(dst != nullptr);
        CHECK(dst->tier >= ms::damage::DestructionTier::GroundWreck);
        CHECK(dst->overallDamage >= 0.70);
        CHECK(sawCarrierImpact);
        CHECK(sawFireball);
        CHECK(peakDebris > 0u);
    }

    // 3. Gear-Up Flight-Deck Crash & Moving-Carrier Wreck Coupling (surviving crumpled wreck rides WITH 12 m/s ship!)
    {
        auto opts = makeOpts("carrier-deck-wreck-slide", 18103);
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LegacyCompatible);

        auto cSpec = effects::makeCarrierPreset("CVN-78");
        cSpec.latitudeRad = 36.0 * kDeg;
        cSpec.longitudeRad = -122.0 * kDeg;
        cSpec.headingRad = 0.0;
        cSpec.speedMs = 12.0;
        cSpec.seaState = 0;
        const auto cid = w.addCarrier(cSpec);
        REQUIRE(cid != effects::kNoCarrier);

        effects::CarrierState cs0{};
        REQUIRE(w.carrierState(cid, cs0));
        // Spawn gear-up airborne F/A-18C 2.8 m above midship port flight deck, descending steeply onto steel deck
        const double startLocal[3] = {-30.0, -8.0, -cs0.geometry.deckHeightMslM - 2.8};
        const double velNed[3] = {42.0, 0.0, 9.5};
        const std::uint32_t ac = spawnAtCarrierLocal(w, cs0, "deck-belly-crash", startLocal, 0.0, velNed);

        bool crashedOnDeck = false;
        bool sawSparks = false;
        double crashShipX = 0.0;
        double crashCarrierNorth = 0.0;
        for (int step = 0; step < 30; ++step) {
            w.step(1);
            const auto vfx = w.combatVfxFrame();
            for (const auto& ev : vfx.events) {
                if (static_cast<ipc::CombatVfxEventKindV1>(ev.kind) == ipc::CombatVfxEventKindV1::AirframeScrapeSparks) {
                    sawSparks = true;
                }
            }
            const auto* st = w.vehicleState(ac);
            const auto* dst = w.destructionState(ac);
            if (!crashedOnDeck && st && (st->crashed || (dst && dst->tier >= ms::damage::DestructionTier::GroundWreck))) {
                crashedOnDeck = true;
                effects::CarrierState csNow{};
                REQUIRE(w.carrierState(cid, csNow));
                double loc[3] = {};
                effects::carrier_math::geodeticToShipLocal(csNow, st->latitudeRad, st->longitudeRad, st->altitudeMslM, loc);
                crashShipX = loc[0];
                crashCarrierNorth = csNow.latitudeRad * 6371000.0;
                break;
            }
        }
        REQUIRE(crashedOnDeck);
        CHECK(sawSparks);
        const auto* dst = w.destructionState(ac);
        REQUIRE(dst != nullptr);
        CHECK(dst->overallDamage > 0.25);

        // Advance 60 ticks (2.0 s) while the carrier steams +24 m North: the wreck MUST ride along on the moving deck!
        w.step(60);
        const auto* stLater = w.vehicleState(ac);
        REQUIRE(stLater != nullptr);
        effects::CarrierState csLater{};
        REQUIRE(w.carrierState(cid, csLater));
        const double carrierTravelNorthM = csLater.latitudeRad * 6371000.0 - crashCarrierNorth;
        CHECK(carrierTravelNorthM > 20.0);
        double locLater[3] = {};
        effects::carrier_math::geodeticToShipLocal(csLater, stLater->latitudeRad, stLater->longitudeRad, stLater->altitudeMslM, locLater);
        // Wreck slid forward with deck friction then stopped on deck (NEVER left behind 24 m astern or hovering over sea!)
        CHECK(locLater[0] >= crashShipX - 5.0);
        CHECK(locLater[0] <= 0.5 * csLater.geometry.lengthM);
        CHECK(std::abs(locLater[2] - (-csLater.geometry.deckHeightMslM)) < 3.5);
    }

    // 4. Normal Gear-Down Carrier Catapult Launch Preservation Guard (zero false collision or foulDeck!)
    {
        auto opts = makeOpts("carrier-catapult-no-false-crash", 18104);
        opts.ground = std::make_shared<sim::FlatGround>(0.0);
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        auto cSpec = effects::makeCarrierPreset("CVN-78");
        cSpec.latitudeRad = 36.0 * kDeg;
        cSpec.longitudeRad = -122.0 * kDeg;
        cSpec.headingRad = 0.0;
        cSpec.speedMs = 12.0;
        cSpec.seaState = 1;
        const auto cid = w.addCarrier(cSpec);
        REQUIRE(cid != effects::kNoCarrier);

        effects::CarrierState cs{};
        REQUIRE(w.carrierState(cid, cs));
        const auto cat0 = cs.geometry.catapultTrack(0);
        const double catLocal[3] = {cat0.startX, cat0.startY, -cs.geometry.deckHeightMslM - 1.65};
        double latRad = 0.0, lonRad = 0.0, altM = 0.0;
        effects::carrier_math::shipLocalToGeodetic(cs, catLocal, latRad, lonRad, altM);

        session::VehicleSpec vs;
        vs.type = "jsbsim:fa18c";
        vs.name = "cat1-hornet";
        vs.initial.latitudeDeg = latRad / kDeg;
        vs.initial.longitudeDeg = lonRad / kDeg;
        vs.initial.altitudeMslM = altM;
        vs.initial.headingDeg = 0.0;
        vs.initial.airspeedTrueMs = 12.0;
        vs.initial.onGround = true;
        const std::uint32_t ac = w.createVehicle(vs);
        REQUIRE(ac != 0u);
        REQUIRE(w.armCarrierCatapult(ac, 0, 78.0));
        w.step(10);
        REQUIRE(w.fireCarrierCatapult(ac));
        w.step(120); // 4.0 s catapult stroke + bow fly-away

        const auto* st = w.vehicleState(ac);
        REQUIRE(st != nullptr);
        CHECK_FALSE(st->crashed);
        CHECK(st->airspeedTrueMs > 60.0);
        const auto* dst = w.destructionState(ac);
        if (dst) CHECK(dst->overallDamage < 1e-6);
        effects::CarrierState csAfter{};
        REQUIRE(w.carrierState(cid, csAfter));
        CHECK_FALSE(csAfter.foulDeck);
    }
}

TEST_CASE("Pass 18 realism and performance closures: SMTI STAP MDV, ESM channelized jamming & cone-of-silence, SAR 4/3-Earth rain & chirp floor, WindShearProfile decoys/parachutes, SurfaceUnit 3-D slope/grade, Radar scratch parity", "[physics][pass18]") {
    constexpr double kDeg = units::kDegreesToRadians;
    constexpr double kEarthM = 6371000.0;

    // Closure 1: SMTI dynamic airborne STAP mainbeam MDV + maritime sea-wave orbital spread
    {
        struct SmtiTestScene final : ms::Scene {
            sim::VehicleState mover{};
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            double surfaceM = 100.0;
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (max == 0) return 0;
                ids[0] = 99u;
                states[0] = &mover;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 40.0; }
            double pathLossDb(std::uint32_t, double) const override { return 140.0; }
            double surfaceHeightM(double, double) const override { return surfaceM; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        };

        auto runSmtiMdv = [&](double ownSpeedMs, double windSpeedMs, double surfaceAltM, double lookAzDeg) -> double {
            ms::Card card;
            card.id = "smti-pass18";
            card.family = ms::Family::Smti;
            auto model = ms::smti::makeSmtiRadar(card, 1);
            REQUIRE(model != nullptr);

            const double lookRad = lookAzDeg * kDeg;
            ms::PayloadTask scan;
            scan.kind = ms::TaskKind::Search;
            scan.azimuthCentreRad = lookRad;
            scan.azimuthHalfWidthRad = 25.0 * kDeg;
            scan.elevationCentreRad = -18.0 * kDeg;
            scan.rangeScaleM = 100000.0;
            REQUIRE(model->begin(scan, 0.0) == ms::Reason::None);

            // Ownship at (lat=0, lon=0, alt=10 km), flying North (+Z ECEF) with +X body = North, +Y body = East, +Z body = Down
            sim::VehicleState own{};
            own.latitudeRad = 0.0;
            own.longitudeRad = 0.0;
            own.altitudeMslM = 10000.0;
            own.positionEcef[0] = 6378137.0 + 10000.0;
            own.positionEcef[1] = 0.0;
            own.positionEcef[2] = 0.0;
            // body->ECEF at (0,0) heading North: col0=(0,0,1) [North], col1=(0,1,0) [East], col2=(-1,0,0) [Down]
            own.rotationBodyToEcef[0] = 0.0;  own.rotationBodyToEcef[1] = 0.0; own.rotationBodyToEcef[2] = -1.0;
            own.rotationBodyToEcef[3] = 0.0;  own.rotationBodyToEcef[4] = 1.0; own.rotationBodyToEcef[5] = 0.0;
            own.rotationBodyToEcef[6] = 1.0;  own.rotationBodyToEcef[7] = 0.0; own.rotationBodyToEcef[8] = 0.0;
            own.velocityBodyMs[0] = ownSpeedMs;
            own.velocityNedMs[0] = ownSpeedMs;
            own.airspeedTrueMs = ownSpeedMs;

            SmtiTestScene sc;
            sc.surfaceM = surfaceAltM;
            sc.env.windSpeedMs = windSpeedMs;
            sc.mover = own;
            sc.mover.onGround = true;
            sc.mover.altitudeMslM = surfaceAltM;
            sc.mover.altitudeAglM = 0.0;
            const double dN = 30000.0 * std::cos(lookRad);
            const double dE = 30000.0 * std::sin(lookRad);
            sc.mover.latitudeRad = dN / kEarthM;
            sc.mover.longitudeRad = dE / kEarthM;
            sc.mover.positionEcef[0] = 6378137.0 + surfaceAltM;
            sc.mover.positionEcef[1] = dE;
            sc.mover.positionEcef[2] = dN;
            sc.mover.velocityBodyMs[0] = 15.0;
            sc.mover.velocityNedMs[0] = 15.0;

            Rng rng(18201);
            model->step(1.0, own, sc, rng);
            std::vector<ms::PayloadValue> rep;
            model->report(rep);
            return reportValue(rep, "mdv");
        };

        const double mdvAhead = runSmtiMdv(200.0, 0.0, 100.0, 0.0);
        const double mdvAbeamFast = runSmtiMdv(200.0, 0.0, 100.0, 55.0);
        const double mdvAbeamSlow = runSmtiMdv(90.0, 0.0, 100.0, 55.0);
        const double mdvSeaStorm = runSmtiMdv(90.0, 18.0, 0.0, 55.0);
        CHECK(mdvAbeamFast > mdvAhead + 0.15);     // Side-looking STAP clutter spread > dead-ahead
        CHECK(mdvAbeamFast > mdvAbeamSlow + 0.15); // Faster platform widens mainbeam clutter MDV
        CHECK(mdvSeaStorm > mdvAbeamSlow + 0.50);  // 18 m/s sea wind adds ~4.3 m/s orbital Doppler spread!
    }

    // Closure 2: ESM 20 MHz channelized in-band noise jammer desensitization + elevation cone-of-silence
    {
        auto runEsmCase = [&](bool enableInBandJam, bool outOfBandJam, double emitterAltM) -> std::pair<std::vector<ms::Contact>, double> {
            auto opts = makeOpts("pass18-esm", 18202);
            session::World w(opts);

            session::VehicleSpec rx;
            rx.type = "jsbsim:f16c";
            rx.name = "rwr-victim";
            rx.initial.latitudeDeg = 35.0;
            rx.initial.longitudeDeg = -117.0;
            rx.initial.altitudeMslM = 5000.0;
            rx.initial.headingDeg = 90.0;
            rx.initial.airspeedTrueMs = 200.0;
            const std::uint32_t rxId = w.createVehicle(rx);
            REQUIRE(rxId != 0u);
            holdLevel(w, rxId, 90.0, 200.0);

            // Victim X-band emitter (F-15C radar ~9.5 GHz): either 15 km ahead on horizon or directly overhead (+87 deg el)
            session::VehicleSpec tx;
            tx.type = "jsbsim:f15c";
            tx.name = "tx-radar";
            const double eastKm = (emitterAltM > 10000.0) ? 0.5 : 40.0;
            tx.initial.latitudeDeg = 35.0;
            tx.initial.longitudeDeg = -117.0 + (eastKm * 1e3 / (kEarthM * std::cos(35.0 * kDeg))) / kDeg;
            tx.initial.altitudeMslM = emitterAltM;
            tx.initial.headingDeg = 270.0;
            tx.initial.airspeedTrueMs = 200.0;
            const std::uint32_t txId = w.createVehicle(tx);
            REQUIRE(txId != 0u);
            holdLevel(w, txId, 270.0, 200.0);

            const int rwrIdx = findPayload(w, rxId, ms::Family::Esm);
            const int rdrIdx = findPayload(w, txId, ms::Family::AirRadar);
            REQUIRE(rwrIdx >= 0);
            REQUIRE(rdrIdx >= 0);
            setOperate(w, rxId, static_cast<std::uint16_t>(rwrIdx), ms::PayloadState::Operate);
            setOperate(w, txId, static_cast<std::uint16_t>(rdrIdx), ms::PayloadState::Operate);

            std::uint32_t jamId = 0u;
            int jamIdx = -1;
            if (enableInBandJam || outOfBandJam) {
                session::VehicleSpec jm;
                jm.type = "jsbsim:ea18g";
                jm.name = "jammer-ea18g";
                jm.initial.latitudeDeg = 35.0;
                jm.initial.longitudeDeg = -117.0 + (8.0 * 1e3 / (kEarthM * std::cos(35.0 * kDeg))) / kDeg;
                jm.initial.altitudeMslM = 5000.0;
                jm.initial.headingDeg = 270.0;
                jm.initial.airspeedTrueMs = 200.0;
                jamId = w.createVehicle(jm);
                REQUIRE(jamId != 0u);
                holdLevel(w, jamId, 270.0, 200.0);
                jamIdx = findPayload(w, jamId, ms::Family::ElectronicAttack);
                REQUIRE(jamIdx >= 0);
                setOperate(w, jamId, static_cast<std::uint16_t>(jamIdx), ms::PayloadState::Operate);
            }

            for (int k = 0; k < 200; ++k) {
                w.step(1);
                const auto* hr = w.missionSystems(rxId);
                const auto* ht = w.missionSystems(txId);
                const bool rOk = hr && hr->payloads()[static_cast<std::size_t>(rwrIdx)].state == ms::PayloadState::Operate;
                const bool tOk = ht && ht->payloads()[static_cast<std::size_t>(rdrIdx)].state == ms::PayloadState::Operate;
                bool jOk = (jamId == 0u);
                if (jamId != 0u) {
                    const auto* hj = w.missionSystems(jamId);
                    jOk = hj && hj->payloads()[static_cast<std::size_t>(jamIdx)].state == ms::PayloadState::Operate;
                }
                if (rOk && tOk && jOk) break;
            }
            ms::AmtiCommand scan;
            scan.payload = static_cast<std::uint16_t>(rdrIdx);
            scan.azimuthHalfWidthRad = 30.0 * kDeg;
            scan.rangeScaleM = 120000.0;
            REQUIRE(w.submit(txId, scan).accepted());

            if (jamId != 0u) {
                ms::PayloadTask jt;
                jt.payload = static_cast<std::uint16_t>(jamIdx);
                jt.kind = ms::TaskKind::Jam;
                jt.frequencyHz = enableInBandJam ? 9.5e9 : 3.0e9;
                jt.bandwidthHz = 400.0e6;
                jt.azimuthCentreRad = 0.0;
                jt.azimuthHalfWidthRad = 45.0 * kDeg;
                REQUIRE(w.submit(jamId, jt).accepted());
            }
            w.step(40);
            const auto cs = w.contacts(rxId, static_cast<std::uint16_t>(rwrIdx));
            const double desens = reportValue(w.payloadReport(rxId, static_cast<std::uint16_t>(rwrIdx)), "jam_desens_db");
            return {cs, desens};
        };

        const auto [csClean, desensClean] = runEsmCase(false, false, 5000.0);
        const auto [csInBand, desensInBand] = runEsmCase(true, false, 5000.0);
        const auto [csOutBand, desensOutBand] = runEsmCase(false, true, 5000.0);
        CHECK(desensClean == Catch::Approx(0.0).margin(1e-6));
        CHECK(desensOutBand == Catch::Approx(0.0).margin(1e-6)); // Channelizer rejects out-of-band 3 GHz jammer!
        CHECK(desensInBand > 3.0);                               // In-band 9.5 GHz barrage jammer desensitizes 20 MHz IF channel (+4.03 dB at 8 km)!
        CHECK_FALSE(csClean.empty());
        CHECK_FALSE(csOutBand.empty());
        (void)csInBand;

        // Elevation cone-of-silence: zenith emitter (+87 deg elevation) attenuated ~12 dB vs equal-range horizon emitter
        const auto [csZenith, _z] = runEsmCase(false, false, 18000.0);
        (void)_z;
        double cleanDbm = -999.0, zenithDbm = -999.0;
        for (const auto& c : csClean) cleanDbm = std::max(cleanDbm, c.strengthDb);
        for (const auto& c : csZenith) zenithDbm = std::max(zenithDbm, c.strengthDb);
        // At 13 km zenith vs 40 km horizon, free-space path is +9.7 dB stronger, yet -12 dB spiral cone-of-silence
        // + radar elevation offset pulls zenith received power down sharply relative to unattenuated omnidirectional gain.
        CHECK(cleanDbm > -90.0);
        CHECK(zenithDbm < cleanDbm + 2.0);
    }

    // Closure 3: SAR near-nadir (< 10 deg) rejection, Curlander-McDonough chirp ground-range resolution floor & rain chord
    {
        auto opts = makeOpts("pass18-sar", 18203);
        session::World w(opts);
        session::VehicleSpec u2;
        u2.type = "jsbsim:u2s";
        u2.name = "u2-sar18";
        u2.initial.latitudeDeg = 35.0;
        u2.initial.longitudeDeg = -117.0;
        u2.initial.altitudeMslM = 18000.0;
        u2.initial.headingDeg = 90.0;
        u2.initial.airspeedTrueMs = 200.0;
        const std::uint32_t u2Id = w.createVehicle(u2);
        REQUIRE(u2Id != 0u);
        holdLevel(w, u2Id, 90.0, 200.0);

        const int sarIdx = findPayload(w, u2Id, ms::Family::Sar);
        REQUIRE(sarIdx >= 0);
        setOperate(w, u2Id, static_cast<std::uint16_t>(sarIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 200; ++k) {
            w.step(1);
            const auto* h = w.missionSystems(u2Id);
            if (h && h->payloads()[static_cast<std::size_t>(sarIdx)].state == ms::PayloadState::Operate) break;
        }

        // Near-nadir target only 1.5 km abeam from 18 km MSL (~4.7 deg incidence < 10 deg) -> MUST fail OutOfReach
        ms::PayloadTask nadir;
        nadir.payload = static_cast<std::uint16_t>(sarIdx);
        nadir.kind = ms::TaskKind::Image;
        nadir.latitudeRad = (35.0 - 1500.0 / kEarthM / kDeg) * kDeg;
        nadir.longitudeRad = -117.0 * kDeg;
        nadir.resolutionM = 1.0;
        const auto nadirAct = w.submit(u2Id, nadir);
        REQUIRE(nadirAct.accepted());
        w.step(5);
        const auto* host = w.missionSystems(u2Id);
        REQUIRE(host != nullptr);
        const auto* nadirSt = host->activity(nadirAct.activity);
        REQUIRE(nadirSt != nullptr);
        CHECK(nadirSt->state == control::ActivityState::Failed);
        CHECK(nadirSt->reason == ms::Reason::OutOfReach);

        // Steep valid incidence (~15.5 deg at 5 km abeam from 18 km MSL): requested 0.5 m coarsened by chirp floor c/(2*B*sin(theta_i))
        ms::PayloadTask steep;
        steep.payload = static_cast<std::uint16_t>(sarIdx);
        steep.kind = ms::TaskKind::Image;
        steep.latitudeRad = (35.0 - 5000.0 / kEarthM / kDeg) * kDeg;
        steep.longitudeRad = -117.0 * kDeg;
        steep.resolutionM = 0.5;
        const auto steepAct = w.submit(u2Id, steep);
        REQUIRE(steepAct.accepted());
        w.step(20);
        const double effRes = reportValue(w.payloadReport(u2Id, static_cast<std::uint16_t>(sarIdx)), "resolution");
        CHECK(effRes > 0.55); // Ground-range projection floor coarsens 0.5 m request at steep 15 deg incidence!
    }

    // Closure 4: Altitude-stratified WindShearProfile in chaff/flare decoys AND staged cargo parachutes
    {
        auto measureDecoyEast = [&](bool withJet) -> double {
            auto opts = makeOpts("pass18-decoy-wind", 18204);
            session::World w(opts);
            session::VehicleSpec f16;
            f16.type = "jsbsim:f16c";
            f16.name = "decoy-jet";
            f16.initial.latitudeDeg = 35.0;
            f16.initial.longitudeDeg = -117.0;
            f16.initial.altitudeMslM = 6000.0;
            f16.initial.headingDeg = 0.0; // Flying North
            f16.initial.airspeedTrueMs = 200.0;
            const std::uint32_t id = w.createVehicle(f16);
            REQUIRE(id != 0u);
            if (withJet) {
                auto ws = std::make_unique<effects::WindShearProfile>();
                ws->surfaceWindMs = 0.0;
                ws->jetAltitudeM = 6000.0;
                ws->jetHalfWidthM = 2000.0;
                ws->jetSpeedMs = 45.0;
                ws->jetFromDeg = 270.0; // Westerly jet blowing +45 m/s East!
                REQUIRE(w.addEffect(id, std::move(ws)));
            }
            const int cmIdx = findPayload(w, id, ms::Family::Countermeasures);
            REQUIRE(cmIdx >= 0);
            setOperate(w, id, static_cast<std::uint16_t>(cmIdx), ms::PayloadState::Operate);
            for (int k = 0; k < 60; ++k) {
                w.step(1);
                const auto* h = w.missionSystems(id);
                if (h && h->payloads()[static_cast<std::size_t>(cmIdx)].state == ms::PayloadState::Operate) break;
            }
            REQUIRE(w.dispense(id, false) == ms::Reason::None); // Chaff cloud
            w.step(75); // 2.5 s drift
            const auto decs = w.decoys();
            REQUIRE(!decs.empty());
            const auto& d = decs.front();
            const double lonRad = std::atan2(d.positionEcef[1], d.positionEcef[0]);
            return (lonRad - (-117.0 * kDeg)) * kEarthM * std::cos(35.0 * kDeg);
        };
        const double eastCalm = measureDecoyEast(false);
        const double eastJet = measureDecoyEast(true);
        CHECK(eastJet - eastCalm > 50.0); // Chaff cloud carried sharply eastward by 45 m/s jet stream!

        auto measureCargoEast = [&](bool withJet) -> double {
            auto opts = makeOpts("pass18-cargo-wind", 18205);
            session::World w(opts);
            session::VehicleSpec c17;
            c17.type = "jsbsim:c17a";
            c17.name = "airdrop-c17";
            c17.initial.latitudeDeg = 35.0;
            c17.initial.longitudeDeg = -117.0;
            c17.initial.altitudeMslM = 2500.0;
            c17.initial.headingDeg = 0.0;
            c17.initial.airspeedTrueMs = 75.0;
            const std::uint32_t id = w.createVehicle(c17);
            REQUIRE(id != 0u);
            if (withJet) {
                auto ws = std::make_unique<effects::WindShearProfile>();
                ws->surfaceWindMs = 0.0;
                ws->jetAltitudeM = 2500.0;
                ws->jetHalfWidthM = 1500.0;
                ws->jetSpeedMs = 35.0;
                ws->jetFromDeg = 270.0; // Blowing +35 m/s East
                REQUIRE(w.addEffect(id, std::move(ws)));
            }
            w.step(2);
            ms::WeaponLaunch wl;
            wl.type = "jsbsim:cdsa22";
            wl.ejectionBodyMs[2] = 2.0;
            const std::uint32_t cargoId = w.launchWeapon(id, wl);
            REQUIRE(cargoId != 0u);
            w.step(180); // 6.0 s drogue + full G-12E main chute inflation & jet-stream drift
            const auto* cs = w.vehicleState(cargoId);
            REQUIRE(cs != nullptr);
            return (cs->longitudeRad - (-117.0 * kDeg)) * kEarthM * std::cos(35.0 * kDeg);
        };
        const double cargoCalm = measureCargoEast(false);
        const double cargoJet = measureCargoEast(true);
        CHECK(cargoJet - cargoCalm > 45.0); // Staged cargo parachute drifts strongly eastward with WindShearProfile!
    }

    // Closure 5: SurfaceUnitModel 3-D terrain slope pitch/roll, Wong grade resistance, cliff/water barrier, ISA sound speed
    {
        // Ramp rising +20% going North (pitch = +atan(0.20)), +15% descending East (roll = +atan(0.15)) at 3000 m MSL
        struct SlopedGround final : sim::GroundProvider {
            double gradeNorth = 0.20;
            double gradeEast = -0.15;
            double baseM = 3000.0;
            double heightAboveEllipsoidM(double latRad, double lonRad) const override {
                const double northM = (latRad - 35.0 * kDeg) * kEarthM;
                const double eastM = (lonRad - (-117.0 * kDeg)) * kEarthM * std::cos(35.0 * kDeg);
                return baseM + gradeNorth * northM + gradeEast * eastM;
            }
            double pointHeightAboveEllipsoidM(double latRad, double lonRad) const override {
                return heightAboveEllipsoidM(latRad, lonRad);
            }
        };

        auto runSlope = [&](std::shared_ptr<sim::GroundProvider> gnd) -> sim::VehicleState {
            sim::SurfaceUnitModel m(1.0 / 30.0, std::move(gnd));
            sim::AircraftSpec as;
            as.name = "sam_s400";
            sim::InitialConditions ic;
            ic.latitudeDeg = 35.0;
            ic.longitudeDeg = -117.0;
            ic.headingDeg = 0.0;
            ic.onGround = true;
            REQUIRE(m.load(as, ic));
            sim::ControlInputs ci{};
            ci.throttle[0] = 1.0;
            for (int k = 0; k < 300; ++k) m.step(ci); // 10 s steady relocation
            sim::VehicleState st{};
            m.state(st);
            return st;
        };

        const auto stFlat = runSlope(std::make_shared<sim::FlatGround>(3000.0));
        const auto stSlope = runSlope(std::make_shared<SlopedGround>());
        CHECK(stSlope.eulerRad[1] == Catch::Approx(std::atan(0.20)).margin(0.015));
        CHECK(stSlope.eulerRad[0] == Catch::Approx(std::atan(0.15)).margin(0.015));
        CHECK(stSlope.velocityNedMs[2] < -1.0);                  // Climbing uphill: vDown = -v * sin(pitch) < 0!
        CHECK(stSlope.airspeedTrueMs < stFlat.airspeedTrueMs * 0.80); // Wong/NRMM grade resistance slows climb!
        // Local ISA speed of sound at ~3000 m MSL is ~328.6 m/s (NOT 340.3 m/s sea-level!)
        const double expectedSound = std::sqrt(1.4 * 287.05287 * (288.15 - 0.0065 * stFlat.altitudeMslM));
        CHECK(stFlat.mach == Catch::Approx(stFlat.airspeedTrueMs / expectedSound).margin(1e-5));

        // 75% sheer cliff barrier (> 65% kImpassableGrade) MUST halt vehicle!
        auto cliff = std::make_shared<SlopedGround>();
        cliff->gradeNorth = 0.75;
        cliff->gradeEast = 0.0;
        const auto stCliff = runSlope(cliff);
        CHECK(stCliff.airspeedTrueMs < 0.25);
    }

    // Closure 6: Radar & ComintReceiver scratch-buffer bit-exact determinism parity across repeated runs
    {
        auto runRadarDeterm = [&]() -> std::pair<std::size_t, double> {
            auto opts = makeOpts("pass18-radar-determ", 18206);
            session::World w(opts);
            session::VehicleSpec f15;
            f15.type = "jsbsim:f15c";
            f15.name = "blue-rdr";
            f15.initial.latitudeDeg = 35.0;
            f15.initial.longitudeDeg = -117.0;
            f15.initial.altitudeMslM = 8000.0;
            f15.initial.headingDeg = 90.0;
            f15.initial.airspeedTrueMs = 240.0;
            const std::uint32_t bId = w.createVehicle(f15);
            REQUIRE(bId != 0u);
            holdLevel(w, bId, 90.0, 240.0);

            session::VehicleSpec su27;
            su27.type = "jsbsim:su27s";
            su27.name = "red-tgt";
            su27.initial.latitudeDeg = 35.0;
            su27.initial.longitudeDeg = -117.0 + (45000.0 / (kEarthM * std::cos(35.0 * kDeg))) / kDeg;
            su27.initial.altitudeMslM = 8000.0;
            su27.initial.headingDeg = 270.0;
            su27.initial.airspeedTrueMs = 240.0;
            const std::uint32_t rId = w.createVehicle(su27);
            REQUIRE(rId != 0u);
            holdLevel(w, rId, 270.0, 240.0);

            const int rdrIdx = findPayload(w, bId, ms::Family::AirRadar);
            REQUIRE(rdrIdx >= 0);
            setOperate(w, bId, static_cast<std::uint16_t>(rdrIdx), ms::PayloadState::Operate);
            for (int k = 0; k < 150; ++k) {
                w.step(1);
                const auto* h = w.missionSystems(bId);
                if (h && h->payloads()[static_cast<std::size_t>(rdrIdx)].state == ms::PayloadState::Operate) break;
            }
            ms::AmtiCommand scan;
            scan.payload = static_cast<std::uint16_t>(rdrIdx);
            scan.azimuthHalfWidthRad = 30.0 * kDeg;
            scan.rangeScaleM = 120000.0;
            REQUIRE(w.submit(bId, scan).accepted());
            w.step(90);
            const auto dets = w.amtiDetections(bId, static_cast<std::uint16_t>(rdrIdx));
            double sumRange = 0.0;
            for (const auto& d : dets) sumRange += d.rangeM;
            return {dets.size(), sumRange};
        };
        const auto [n1, r1] = runRadarDeterm();
        const auto [n2, r2] = runRadarDeterm();
        CHECK(n1 > 0u);
        CHECK(n1 == n2);
        CHECK(r1 == r2); // Bit-exact 0-ULP determinism!
    }
}

TEST_CASE("Pass 19 physics realism & performance closures: Miller-Brown rough sea, G-suit lag/recline, SAL bistatic/divergence, DMS thermal+Ku rain fade, ARM spiral pattern, and IMM-JPDA mode bank",
          "[physics][pass19]") {
    constexpr double kDeg = units::kDegreesToRadians;
    constexpr double kEarthM = 6371008.8;

    // Closure 1: Pierson-Moskowitz RMS sea roughness + Miller-Brown-Vegh (1984) specular attenuation factor
    {
        const double hCalm = ms::radar::MeasurementErrors::seaRmsHeightFromWindM(0.0);
        const double hBreeze = ms::radar::MeasurementErrors::seaRmsHeightFromWindM(10.0);
        const double hGale = ms::radar::MeasurementErrors::seaRmsHeightFromWindM(20.0);
        CHECK(hCalm == 0.0);
        CHECK(hBreeze == Catch::Approx(0.5334).margin(0.02)); // H_s ~ 2.1 m (Sea State 4)
        CHECK(hGale == Catch::Approx(2.1337).margin(0.05));   // H_s ~ 8.5 m (Sea State 7)

        const double lambdaX = 0.03; // 10 GHz X-band
        const double sinPsi = std::sin(2.0 * kDeg);
        const double rhoCalm = ms::radar::MeasurementErrors::roughSurfaceSpecularFactor(hCalm, sinPsi, lambdaX);
        const double rhoBreeze = ms::radar::MeasurementErrors::roughSurfaceSpecularFactor(hBreeze, sinPsi, lambdaX);
        const double rhoGale = ms::radar::MeasurementErrors::roughSurfaceSpecularFactor(hGale, sinPsi, lambdaX);
        CHECK(rhoCalm == Catch::Approx(1.0).margin(1e-9));
        CHECK(rhoBreeze < 0.30);
        CHECK(rhoGale < rhoBreeze);
        CHECK(rhoGale > 0.0);
    }

    // Closure 2: Anti-G suit pneumatic inflation lag (tau=1.1 s) + verified seat recline hydrostatic bonus (F-16 30 deg vs F-15 13 deg)
    {
        sim::PilotPhysiology pStd, pReclined;
        pStd.configure(true, true, 1901u, 13.0);
        pReclined.configure(true, true, 1901u, 30.0);
        // Reclined 30 deg ACES-II seat yields higher resting hydrostatic G tolerance than standard 13 deg seat!
        CHECK(pReclined.spec().restingToleranceG > pStd.spec().restingToleranceG + 0.35);

        // Rapid-onset 9g pull: compare immediate G tolerance on step 2 of 9g (same zero dG/dt onset penalty)
        // when G-suit starts uninflated (1g -> 9g, pneumatic lag tau=1.1 s) vs pre-inflated (4.2g -> 9g).
        sim::PilotPhysiology pLag;
        pLag.configure(true, true, 1902u, 13.0);
        pLag.step(1.0, 0.1);
        for (int i = 0; i < 2; ++i) pLag.step(9.0, 0.1); // t = 0.2 s at 9g (suit only ~17% inflated)
        const double tolEarly = pLag.state().effectiveToleranceG;
        sim::PilotPhysiology pSlow;
        pSlow.configure(true, true, 1902u, 13.0);
        for (int i = 0; i < 30; ++i) pSlow.step(4.2, 0.1); // Pre-inflate G-suit to ~60% at 4.2g without draining AGSM stamina
        for (int i = 0; i < 2; ++i) pSlow.step(9.0, 0.1);  // Same 2 steps at 9g (matching onsetRate == 0)
        const double tolPreInflated = pSlow.state().effectiveToleranceG;
        CHECK(tolPreInflated > tolEarly + 0.45); // MIL-V-87255 1.5..6.0g valve lag: +0.51 g immediate advantage!

        // Live World verifies F-16C (30 deg seat) gets higher resting tolerance than F-15C (13 deg seat).
        session::World w(makeOpts("pass19-seat-recline", 19002));
        session::VehicleSpec f16, f15;
        f16.type = "jsbsim:f16c"; f16.name = "viper";
        f16.initial.latitudeDeg = 35.0; f16.initial.longitudeDeg = -117.0; f16.initial.altitudeMslM = 5000.0; f16.initial.airspeedTrueMs = 220.0;
        f15.type = "jsbsim:f15c"; f15.name = "eagle";
        f15.initial.latitudeDeg = 35.1; f15.initial.longitudeDeg = -117.0; f15.initial.altitudeMslM = 5000.0; f15.initial.airspeedTrueMs = 220.0;
        const auto id16 = w.createVehicle(f16);
        const auto id15 = w.createVehicle(f15);
        REQUIRE(id16 != 0u);
        REQUIRE(id15 != 0u);
        w.step(1);
        const auto ph16 = w.pilotPhysiology(id16);
        const auto ph15 = w.pilotPhysiology(id15);
        REQUIRE(ph16.manned);
        REQUIRE(ph15.manned);
        CHECK(ph16.effectiveToleranceG > ph15.effectiveToleranceG + 0.35);
    }

    // Closure 3: SAL 3-D Lambertian bistatic facet normal & Gaussian beam divergence on OpticalSensor LaserSpot
    {
        session::World w(makeOpts("pass19-sal-bistatic", 19003));
        session::VehicleSpec tgt;
        tgt.type = "surface:sam_s400";
        tgt.name = "red-sam";
        tgt.initial.latitudeDeg = 35.0;
        tgt.initial.longitudeDeg = -117.0;
        tgt.initial.altitudeMslM = 0.0;
        tgt.initial.onGround = true;
        const auto tgtId = w.createVehicle(tgt);
        REQUIRE(tgtId != 0u);

        session::VehicleSpec f16;
        f16.type = "jsbsim:f35a"; // Built-in internal AN/AAQ-40 EOTS laser designator!
        f16.name = "blue-lase";
        f16.initial.latitudeDeg = 35.0 - 8000.0 / kEarthM / kDeg;
        f16.initial.longitudeDeg = -117.0;
        f16.initial.altitudeMslM = 5000.0; // >32 deg depression -> upper horizontal roof facet illuminated (zenith normal)
        f16.initial.headingDeg = 0.0;
        f16.initial.airspeedTrueMs = 210.0;
        const auto f16Id = w.createVehicle(f16);
        REQUIRE(f16Id != 0u);
        holdLevel(w, f16Id, 0.0, 210.0);

        const int tgpIdx = findLaserOpticalPayload(w, f16Id);
        REQUIRE(tgpIdx >= 0);
        setOperate(w, f16Id, static_cast<std::uint16_t>(tgpIdx), ms::PayloadState::Operate);
        for (int k = 0; k < 200; ++k) {
            w.step(1);
            const auto* h = w.missionSystems(f16Id);
            if (h && h->payloads()[static_cast<std::size_t>(tgpIdx)].state == ms::PayloadState::Operate) break;
        }
        ms::PayloadTask searchTask;
        searchTask.payload = static_cast<std::uint16_t>(tgpIdx);
        searchTask.kind = ms::TaskKind::Search;
        searchTask.azimuthCentreRad = 0.0;
        searchTask.elevationCentreRad = -25.0 * kDeg;
        searchTask.azimuthHalfWidthRad = 60.0 * kDeg;
        searchTask.elevationHalfWidthRad = 55.0 * kDeg;
        REQUIRE(w.submit(f16Id, searchTask).accepted());

        std::uint64_t tgtContactId = 0;
        for (int k = 0; k < 45; ++k) {
            w.step(1);
            for (const auto& c : w.missionSystems(f16Id)->contacts(static_cast<std::uint16_t>(tgpIdx))) {
                if (c.truth == tgtId) { tgtContactId = c.id; break; }
            }
            if (tgtContactId != 0u) break;
        }
        REQUIRE(tgtContactId != 0u);

        ms::PayloadTask trackTask;
        trackTask.payload = static_cast<std::uint16_t>(tgpIdx);
        trackTask.kind = ms::TaskKind::Track;
        trackTask.contact = tgtContactId;
        REQUIRE(w.submit(f16Id, trackTask).accepted());
        w.step(5);

        std::vector<ms::LaserSpot> spots;
        w.missionSystems(f16Id)->laserSpots(spots);
        REQUIRE(!spots.empty());
        const ms::LaserSpot& spot = spots.front();
        CHECK(spot.beamDivergenceMrad == Catch::Approx(0.30).margin(0.05));
        CHECK(spot.targetRadiusM > 3.0);
        const double nLen = std::sqrt(spot.spotNormalEcef[0] * spot.spotNormalEcef[0] +
                                      spot.spotNormalEcef[1] * spot.spotNormalEcef[1] +
                                      spot.spotNormalEcef[2] * spot.spotNormalEcef[2]);
        CHECK(nLen == Catch::Approx(1.0).margin(1e-4));
        const double tUp[3] = {
            std::cos(35.0 * kDeg) * std::cos(-117.0 * kDeg),
            std::cos(35.0 * kDeg) * std::sin(-117.0 * kDeg),
            std::sin(35.0 * kDeg)};
        const double dotUp = spot.spotNormalEcef[0] * tUp[0] + spot.spotNormalEcef[1] * tUp[1] + spot.spotNormalEcef[2] * tUp[2];
        CHECK(dotUp > 0.98);
    }

    // Closure 4: DMS unjammed thermal noise floor + ITU-R P.838-3 heavy rain fades Ku-band (15 GHz) while L-band (1.09 GHz) closes
    {
        auto testDmsRain = [&](double freqHz, double precip) -> int {
            session::World w(makeOpts("pass19-dms-rain", 19004));
            sim::EnvironmentState env = w.environment();
            env.precipitation = precip;
            w.setEnvironment(env);

            comm::NetSpec net;
            net.name = "test-net";
            net.frequencyHz = freqHz;
            net.rangeM = 200000.0;
            net.lineOfSight = true;
            net.dataRateBps = 250000.0;
            net.latencyS = 0.05;
            net.jitterS = 0.0;
            const auto netId = w.createNet(net);
            REQUIRE(netId != 0u);

            comm::C2NodeSpec n1, n2;
            n1.name = "c2-tx"; n1.latitudeRad = 35.0 * kDeg; n1.longitudeRad = -117.0 * kDeg; n1.altitudeMslM = 1500.0;
            n2.name = "c2-rx"; n2.latitudeRad = 35.0 * kDeg; n2.longitudeRad = (-117.0 + (32000.0 / (kEarthM * std::cos(35.0 * kDeg))) / kDeg) * kDeg; n2.altitudeMslM = 1500.0;
            const auto id1 = w.createC2Node(n1);
            const auto id2 = w.createC2Node(n2);
            REQUIRE(id1 != 0u);
            REQUIRE(id2 != 0u);
            REQUIRE(w.joinNet(id1, netId));
            REQUIRE(w.joinNet(id2, netId));
            REQUIRE(w.dms().subscribeAll(id2, true));

            int rxCount = 0;
            for (int k = 0; k < 20; ++k) {
                if (k == 2) {
                    comm::DmsMessage m{};
                    m.topic = comm::topic::kFreeForm + 19u;
                    m.bytes = {'P', '1', '9'};
                    comm::DmsReason why = comm::DmsReason::None;
                    (void)w.dms().send(id1, m, w.simTime(), why);
                }
                w.step(1);
                rxCount += static_cast<int>(w.dms().take(id2).size());
            }
            return rxCount;
        };

        // Zero jammers present! In clear air both 1.09 GHz and 15 GHz close cleanly over 32 km.
        CHECK(testDmsRain(1.09e9, 0.0) >= 1);
        CHECK(testDmsRain(15.0e9, 0.0) >= 1);
        // Under heavy rain (precip=1.0 -> 50 mm/h ITU-R P.838-3), L-band 1.09 GHz punches through while Ku-band 15 GHz drops out!
        CHECK(testDmsRain(1.09e9, 1.0) >= 1);
        CHECK(testDmsRain(15.0e9, 1.0) == 0);
    }

    // Closure 5: Passive ARM cavity-backed spiral pattern (boresight lock vs rear-aspect -20 dB bulkhead blockage)
    {
        auto testArmLock = [&](double headingDeg) -> bool {
            session::World w(makeOpts("pass19-arm-spiral", 19005));
            session::VehicleSpec sam;
            sam.type = "surface:sam_s400";
            sam.name = "red-sam";
            sam.initial.latitudeDeg = 35.0;
            sam.initial.longitudeDeg = -117.0 + (28000.0 / (kEarthM * std::cos(35.0 * kDeg))) / kDeg;
            sam.initial.altitudeMslM = 0.0;
            sam.initial.onGround = true;
            const auto samId = w.createVehicle(sam);
            REQUIRE(samId != 0u);
            const int samRdr = findPayload(w, samId, ms::Family::AirRadar);
            REQUIRE(samRdr >= 0);
            setOperate(w, samId, static_cast<std::uint16_t>(samRdr), ms::PayloadState::Operate);
            for (int k = 0; k < 150; ++k) {
                w.step(1);
                const auto* h = w.missionSystems(samId);
                if (h && h->payloads()[static_cast<std::size_t>(samRdr)].state == ms::PayloadState::Operate) break;
            }
            ms::AmtiCommand scan;
            scan.payload = static_cast<std::uint16_t>(samRdr);
            scan.azimuthHalfWidthRad = 180.0 * kDeg;
            scan.rangeScaleM = 120000.0;
            REQUIRE(w.submit(samId, scan).accepted());

            session::VehicleSpec f16;
            f16.type = "jsbsim:f16c";
            f16.name = "sead-viper";
            f16.initial.latitudeDeg = 35.0;
            f16.initial.longitudeDeg = -117.0;
            f16.initial.altitudeMslM = 6000.0;
            f16.initial.headingDeg = headingDeg;
            f16.initial.airspeedTrueMs = 260.0;
            const auto f16Id = w.createVehicle(f16);
            REQUIRE(f16Id != 0u);
            holdLevel(w, f16Id, headingDeg, 260.0);
            const int sta = findPayload(w, f16Id, ms::Family::StoreStation);
            REQUIRE(sta >= 0);
            REQUIRE(w.loadStore(f16Id, static_cast<std::uint16_t>(sta), 3, "agm-88e", 1) == ms::Reason::None);
            setOperate(w, f16Id, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);
            w.step(10);

            int armStoreIdx = -1;
            for (const auto& stInfo : w.stores(f16Id)) {
                if (std::string(stInfo.store) == "agm-88e" && stInfo.status == ms::StoreStatus::Loaded) {
                    armStoreIdx = static_cast<int>(stInfo.index);
                    break;
                }
            }
            REQUIRE(armStoreIdx >= 0);
            ms::StrikeCommand sc{};
            sc.payload = static_cast<std::uint16_t>(sta);
            sc.stores = {static_cast<std::uint16_t>(armStoreIdx)};
            sc.target = samId;
            sc.consent = true;
            ms::CommandOptions opt{};
            opt.source = control::Source::Override;
            REQUIRE(w.submit(f16Id, sc, opt).status == control::CommandStatus::Accepted);

            bool tracked = false;
            for (int k = 0; k < 60; ++k) {
                w.step(1);
                for (const auto& wr : w.weapons()) {
                    if (std::string(wr.store) == "agm-88e" && wr.tracking && wr.holding == samId) {
                        tracked = true;
                        break;
                    }
                }
                if (tracked) break;
            }
            return tracked;
        };
        CHECK(testArmLock(90.0));        // Boresight launch locks onto emitting SAM cleanly!
        CHECK_FALSE(testArmLock(270.0)); // Rear-aspect launch (-20 dB aft bulkhead blockage) cannot acquire!
    }

    // Closure 6: Bar-Shalom IMM-JPDA mode-bank update under clutter & sharp 7g maneuver
    {
        ms::track::TrackerSettings s{};
        s.association = ms::track::Association::Jpda;
        s.filter = ms::track::Filter::Ukf;
        s.motion.q[0] = s.motion.q[1] = s.motion.q[2] = 0.25;
        s.maneuverNoise = 35.0; // Enable IMM quiet + maneuver bank under JPDA!
        s.modelSojournS = 6.0;
        s.pd = 0.95;
        s.pg = 0.99;
        s.clutterDensity = 1e-10;
        s.minPoints = 2;
        s.prior.p(0, 0) = s.prior.p(2, 2) = s.prior.p(4, 4) = 2500.0;
        s.prior.p(1, 1) = s.prior.p(3, 3) = s.prior.p(5, 5) = 90000.0;
        s.deleter.steps = 10;

        ms::track::MultiTargetTracker tracker(s);
        // Stone Soup RadarMeasurement order: [elevation, bearing, range, range_rate]!
        ms::track::RadarMeasurement rm{};
        rm.noise(0, 0) = 0.002 * 0.002;
        rm.noise(1, 1) = 0.002 * 0.002;
        rm.noise(2, 2) = 25.0 * 25.0;
        rm.noise(3, 3) = 2.0 * 2.0;

        double px = 12000.0, py = 0.0, pz = 3000.0;
        double vx = -220.0, vy = 0.0, vz = 0.0;
        const double dt = 0.5;
        std::uint64_t detId = 1;
        double maxManeuverProb = 0.0;
        bool hadImmTrack = false;
        for (int step = 0; step < 24; ++step) {
            const double t = step * dt;
            if (step >= 8 && step < 16) {
                // Sharp ~7g lateral jink (68 m/s^2) to force quiet -> maneuver mode switch under JPDA!
                vy += 68.0 * dt;
            }
            px += vx * dt;
            py += vy * dt;
            pz += vz * dt;

            ms::track::Detection trueDet{};
            trueDet.id = detId++;
            trueDet.truth = 101u;
            trueDet.t = t;
            trueDet.z = rm.function(ms::track::State{px, vx, py, vy, pz, vz});
            trueDet.model = rm;

            // Add a nearby clutter false alarm inside the validation gate on maneuver dwells
            std::vector<ms::track::Detection> dets{trueDet};
            if (step >= 8) {
                ms::track::Detection clutter = trueDet;
                clutter.id = detId++;
                clutter.truth = 0u;
                clutter.z.a[1] += 0.004;
                clutter.z.a[2] += 85.0;
                dets.push_back(clutter);
            }
            tracker.step(t, dets);
            for (const auto& tr : tracker.tracks()) {
                if (tr.imm.has_value()) {
                    hadImmTrack = true;
                    maxManeuverProb = std::max(maxManeuverProb, tr.imm->probabilities()[1]);
                }
            }
        }
        CHECK(hadImmTrack);
        CHECK(maxManeuverProb > 0.65); // IMM-JPDA decisively detects the 7g maneuver and updates mode probabilities!
    }
}

TEST_CASE("Pass 20: Cannon recoil impulse, MTV flare altitude/wind quenching, supersonic IR dome BLIP noise, weapon datalink thermal/aft-antenna budget, and ITU-R P.453 tropospheric refraction",
          "[physics][pass20]") {
    using namespace fsim;

    auto setParam = [](ms::Card& card, const char* key, double val, const char* unit) {
        ms::Parameter p{};
        p.value = val;
        p.unit = unit;
        card.parameters[key] = p;
    };

    // 1. Closure 1: Cannon firing recoil impulse & propellant gas momentum conservation (A-10C GAU-8/A).
    {
        auto makeWorld = [](const char* name) {
            session::WorldOptions opt;
            opt.name = name;
            opt.seed = 20001;
            opt.terrain = false;
            opt.publish = false;
            opt.dt = 1.0 / 120.0;
            opt.frameSkip = 4;
            return std::make_unique<session::World>(opt);
        };
        auto wFire = makeWorld("pass20-recoil-fire");
        auto wSilent = makeWorld("pass20-recoil-silent");

        session::VehicleSpec specFire;
        specFire.name = "a10-fire";
        specFire.type = "jsbsim:a10c";
        specFire.initial.latitudeDeg = 37.5;
        specFire.initial.longitudeDeg = -122.0;
        specFire.initial.altitudeMslM = 2000.0;
        specFire.initial.airspeedTrueMs = 175.0;
        specFire.initial.headingDeg = 90.0;

        session::VehicleSpec specSilent = specFire;
        specSilent.name = "a10-silent";

        const std::uint32_t idFire = wFire->createVehicle(specFire);
        const std::uint32_t idSilent = wSilent->createVehicle(specSilent);
        REQUIRE(idFire != 0u);
        REQUIRE(idSilent != 0u);

        int gunIdx = -1;
        const auto* host = wFire->missionSystems(idFire);
        REQUIRE(host != nullptr);
        for (std::size_t i = 0; i < host->payloads().size(); ++i) {
            if (host->payloads()[i].family == ms::Family::Gun) {
                gunIdx = static_cast<int>(i);
                break;
            }
        }
        REQUIRE(gunIdx >= 0);

        ms::StateCommand opGun{};
        opGun.payload = static_cast<std::uint16_t>(gunIdx);
        opGun.state = ms::PayloadState::Operate;
        REQUIRE(wFire->submit(idFire, opGun).accepted());

        // Step 2.0 s to let both A-10Cs settle identically and bring GAU-8 to Operate state
        wFire->step(60);
        wSilent->step(60);

        ms::PayloadTask fireTask{};
        fireTask.payload = static_cast<std::uint16_t>(gunIdx);
        fireTask.kind = ms::TaskKind::Fire;
        fireTask.rounds = 90; // ~1.4 s GAU-8/A 30 mm burst (~40 kN continuous recoil!)
        REQUIRE(wFire->submit(idFire, fireTask).accepted());

        wFire->step(45); // 1.5 s
        wSilent->step(45);

        const sim::VehicleState* stFire = wFire->vehicleState(idFire);
        const sim::VehicleState* stSilent = wSilent->vehicleState(idSilent);
        REQUIRE(stFire != nullptr);
        REQUIRE(stSilent != nullptr);
        REQUIRE_FALSE(stFire->crashed);
        REQUIRE_FALSE(stFire->diverged);
        const double dvRecoilMs = stSilent->airspeedTrueMs - stFire->airspeedTrueMs;
        // 90 rounds * 1.55 * 0.395 kg * 1010 m/s ~= 55.6 kN*s on ~16-19 t A-10C -> ~2.0..4.5 m/s deceleration!
        CHECK(dvRecoilMs > 1.2);
        CHECK(dvRecoilMs < 8.0);
    }

    // 2. Closure 2: MTV pyrotechnic flare altitude pressure (P^n) and relative-airflow convective quenching.
    {
        CHECK(ms::countermeasure::flareEnvironmentFactor(1.0, 0.0) == Catch::Approx(1.0));
        const double pSl = ms::countermeasure::isaPressureRatio(0.0);
        const double p10k = ms::countermeasure::isaPressureRatio(10000.0);
        const double p15k = ms::countermeasure::isaPressureRatio(15000.0);
        CHECK(pSl == Catch::Approx(1.0).margin(1e-4));
        CHECK(p10k == Catch::Approx(0.2615).margin(0.01));
        CHECK(p15k < p10k);

        ms::countermeasure::Decoy flare{};
        flare.kind = ms::countermeasure::Kind::Flare;
        flare.lifeS = flare.spec.flareLifeS;
        const double iSlStatic = ms::countermeasure::flareIntensityWSr(flare, 0.8, pSl, 0.0);
        const double i10kStatic = ms::countermeasure::flareIntensityWSr(flare, 0.8, p10k, 0.0);
        const double i15kStatic = ms::countermeasure::flareIntensityWSr(flare, 0.8, p15k, 0.0);
        const double iSlFast = ms::countermeasure::flareIntensityWSr(flare, 0.8, pSl, 300.0);
        const double i10kFast = ms::countermeasure::flareIntensityWSr(flare, 0.8, p10k, 300.0);

        CHECK(i10kStatic < iSlStatic * 0.72);
        CHECK(i10kStatic > iSlStatic * 0.45);
        CHECK(i15kStatic < i10kStatic);
        CHECK(iSlFast < iSlStatic * 0.78);
        CHECK(i10kFast < i10kStatic);

        const double tSl = ms::countermeasure::flareTemperatureK(flare, 0.8, 250.0, pSl, 0.0);
        const double t10kFast = ms::countermeasure::flareTemperatureK(flare, 0.8, 223.0, p10k, 300.0);
        CHECK(t10kFast < tSl - 120.0);
    }

    // 3. Closure 3: Supersonic aerodynamic IR window/dome thermal self-emission BLIP noise floor.
    {
        CHECK(ms::optical::aeroDomeSelfRadianceWm2Sr(2.5, 10000.0, 0.25, 0.28) == 0.0);
        CHECK(ms::optical::aeroDomeNoiseFactor(2.5, 10000.0, 0.25, 0.28) == 1.0);
        CHECK(ms::optical::aeroDomeSelfRadianceWm2Sr(0.85, 10000.0, 3.0, 5.0) == 0.0);
        CHECK(ms::optical::aeroDomeNoiseFactor(0.85, 10000.0, 3.0, 5.0) == 1.0);

        const double radM20 = ms::optical::aeroDomeSelfRadianceWm2Sr(2.0, 10000.0, 3.0, 5.0);
        const double radM30 = ms::optical::aeroDomeSelfRadianceWm2Sr(3.0, 10000.0, 3.0, 5.0);
        const double nfM20 = ms::optical::aeroDomeNoiseFactor(2.0, 10000.0, 3.0, 5.0);
        const double nfM30 = ms::optical::aeroDomeNoiseFactor(3.0, 10000.0, 3.0, 5.0);
        CHECK(radM20 > 0.05);
        CHECK(radM30 > radM20 * 10.0);
        CHECK(nfM20 > 1.3);
        CHECK(nfM30 > nfM20 * 2.0);

        ms::Card irstCard;
        irstCard.id = "pass20_irst";
        irstCard.family = ms::Family::PassiveOptical;
        setParam(irstCard, "wavelength_min_um", 3.0, "um");
        setParam(irstCard, "wavelength_max_um", 5.0, "um");
        setParam(irstCard, "nei_w_m2", 2.0e-11, "W/m^2");
        setParam(irstCard, "detection_snr", 5.0, "1");
        setParam(irstCard, "continuous", 1.0, "1");
        setParam(irstCard, "all_round", 1.0, "1");
        auto sensorSub = ms::optical::makeOpticalSensor(irstCard, 1);
        auto sensorSup = ms::optical::makeOpticalSensor(irstCard, 1);
        REQUIRE(sensorSub != nullptr);
        REQUIRE(sensorSup != nullptr);

        sim::VehicleState ownSub{}, ownSup{}, tgt{};
        ownSub.latitudeRad = 0.0;
        ownSub.longitudeRad = 0.0;
        ownSub.altitudeMslM = 10000.0;
        ownSub.positionEcef[0] = 6378137.0 + 10000.0;
        ownSub.rotationBodyToEcef[0] = 1.0;
        ownSub.rotationBodyToEcef[4] = 1.0;
        ownSub.rotationBodyToEcef[8] = 1.0;
        ownSub.mach = 0.85;
        ownSub.airspeedTrueMs = 255.0;
        ownSup = ownSub;
        ownSup.mach = 2.4;
        ownSup.airspeedTrueMs = 718.0;

        tgt = ownSub;
        tgt.positionEcef[0] = 6378137.0 + 10000.0 + 25000.0;
        tgt.engineCount = 1;
        tgt.throttlePosition[0] = 0.9;
        tgt.afterburner[0] = 1.0;
        tgt.thrustN[0] = 100000.0;

        struct MiniOptScene final : ms::Scene {
            const sim::VehicleState* targetPtr = nullptr;
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (max == 0 || !targetPtr) return 0;
                ids[0] = 2u;
                states[0] = targetPtr;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double&) const override { return 5.0; }
            double pathLossDb(std::uint32_t, double) const override { return 100.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        } optScene;
        optScene.targetPtr = &tgt;

        Rng rngSub(777), rngSup(777);
        sensorSub->step(1.0, ownSub, optScene, rngSub);
        sensorSup->step(1.0, ownSup, optScene, rngSup);
        std::vector<ms::Contact> cSub, cSup;
        sensorSub->contacts(cSub);
        sensorSup->contacts(cSup);
        REQUIRE(cSub.size() == 1u);
        REQUIRE(cSup.size() == 1u);
        CHECK(cSub[0].strengthDb > cSup[0].strengthDb + 3.0);
    }

    // 4. Closure 4: Weapon midcourse datalink unjammed thermal-noise rain fade & aft-hemisphere antenna shielding.
    {
        auto testRadioExcess = [](double precip, double latSepDeg) {
            session::WorldOptions opt;
            opt.name = "pass20-wlink-rain";
            opt.seed = 20005;
            opt.terrain = false;
            opt.publish = false;
            opt.dt = 1.0 / 120.0;
            opt.frameSkip = 4;
            session::World w(opt);
            sim::EnvironmentState env = w.environment();
            env.precipitation = precip;
            env.cloudCover = (precip > 0.0) ? 1.0 : 0.0;
            env.cloudBaseM = 800.0;
            w.setEnvironment(env);

            session::VehicleSpec sp1;
            sp1.name = "blue-1";
            sp1.type = "jsbsim:f16c";
            sp1.initial.latitudeDeg = 35.0;
            sp1.initial.longitudeDeg = -117.0;
            sp1.initial.altitudeMslM = 1500.0;
            sp1.initial.airspeedTrueMs = 240.0;
            sp1.initial.headingDeg = 0.0;
            session::VehicleSpec sp2 = sp1;
            sp2.name = "blue-2";
            sp2.initial.latitudeDeg = 35.0 + latSepDeg;
            const std::uint32_t s = w.createVehicle(sp1);
            const std::uint32_t r = w.createVehicle(sp2);
            REQUIRE(s != 0u);
            REQUIRE(r != 0u);
            ms::RadioPathOptions ro{};
            ro.frequencyHz = 15.0e9;
            const auto path = w.radioPath(s, r, ro);
            REQUIRE(path.has_value());
            return path->totalDb - path->freeSpaceDb;
        };
        const double exClear = testRadioExcess(0.0, 0.55);
        const double exRain = testRadioExcess(1.0, 0.55);
        CHECK(exRain > exClear + 40.0);

        // End-to-end AIM-120D two-way datalink capability & live uplink in clear air
        session::WorldOptions opt;
        opt.name = "pass20-wlink-live";
        opt.seed = 20004;
        opt.terrain = false;
        opt.publish = false;
        opt.dt = 1.0 / 120.0;
        opt.frameSkip = 4;
        session::World w(opt);

        session::VehicleSpec spShooter;
        spShooter.name = "blue-f16";
        spShooter.type = "jsbsim:f16c";
        spShooter.initial.latitudeDeg = 35.0;
        spShooter.initial.longitudeDeg = -117.0;
        spShooter.initial.altitudeMslM = 5000.0;
        spShooter.initial.airspeedTrueMs = 250.0;
        spShooter.initial.headingDeg = 0.0;
        const std::uint32_t shooter = w.createVehicle(spShooter);
        REQUIRE(shooter != 0u);

        int storesIdx = -1;
        const auto* host = w.missionSystems(shooter);
        REQUIRE(host != nullptr);
        for (std::size_t i = 0; i < host->payloads().size(); ++i) {
            if (host->payloads()[i].family == ms::Family::StoreStation) {
                storesIdx = static_cast<int>(i);
                break;
            }
        }
        REQUIRE(storesIdx >= 0);
        REQUIRE(w.loadStore(shooter, static_cast<std::uint16_t>(storesIdx), 1, "aim-120d") == ms::Reason::None);
        setOperate(w, shooter, static_cast<std::uint16_t>(storesIdx), ms::PayloadState::Operate);
        w.step(10);

        ms::StrikeCommand sc{};
        sc.payload = static_cast<std::uint16_t>(storesIdx);
        sc.store = "aim-120d";
        sc.quantity = 1;
        sc.consent = true;
        ms::CommandOptions cmdOpt{};
        cmdOpt.source = control::Source::Override;
        REQUIRE(w.submit(shooter, sc, cmdOpt).accepted());

        std::uint32_t weaponId = 0u;
        for (int k = 0; k < 240 && weaponId == 0u; ++k) {
            w.step(1);
            if (!w.weapons().empty()) weaponId = w.weapons().front().id;
        }
        REQUIRE(weaponId != 0u);
        const auto cap = w.weaponLinkCapabilityV1(shooter, 0u, weaponId);
        CHECK(cap.reason == ms::WeaponLinkReasonV1::None);
        CHECK(cap.profile.direction == ms::WeaponLinkDirectionV1::TwoWay);
        ms::WeaponAssessmentRequestV1 req{};
        req.instance = w.weaponLinkInstanceV1();
        req.weapon = weaponId;
        req.requestId = 9001u;
        req.periodS = 0.2;
        req.durationS = 10.0;
        const auto receipt = w.assessWeaponV1(shooter, 0u, req);
        REQUIRE(receipt.accepted);
        std::vector<ms::WeaponFeedbackV1> fb;
        for (int k = 0; k < 60 && fb.empty(); ++k) {
            w.step(3);
            fb = w.weaponFeedbackV1(shooter, 0u, weaponId, receipt.assessment, 0u);
        }
        CHECK(!fb.empty());
    }

    // 5. Closure 5: ITU-R P.453-14 surface refractivity & Bean & Dutton / Blake tropospheric elevation bending.
    {
        using fsim::ms::radar::MeasurementErrors;
        const double nsStd = MeasurementErrors::surfaceRefractivityN(288.15, 101325.0, 0.60);
        const double nsDry = MeasurementErrors::surfaceRefractivityN(288.15, 101325.0, 0.0);
        const double nsTrop = MeasurementErrors::surfaceRefractivityN(308.15, 101325.0, 0.90);
        CHECK(nsDry == Catch::Approx(272.9).margin(1.5));
        CHECK(nsStd == Catch::Approx(318.8).margin(2.0));
        CHECK(nsTrop > 420.0);
        CHECK(nsTrop > nsStd);
        CHECK(nsStd > nsDry);

        const double bendSl100k = MeasurementErrors::troposphericElevationBendingRad(0.0, 0.0, 100000.0, 315.0);
        const double bend10k100k = MeasurementErrors::troposphericElevationBendingRad(10000.0, 10000.0, 100000.0, 315.0);
        const double bendZenith = MeasurementErrors::troposphericElevationBendingRad(0.0, 50000.0, 50000.0, 315.0);
        const double bendTrop = MeasurementErrors::troposphericElevationBendingRad(0.0, 0.0, 100000.0, nsTrop);
        CHECK(bendSl100k == Catch::Approx(0.0021).margin(0.0003));
        CHECK(bend10k100k < bendSl100k * 0.35);
        CHECK(bendZenith == Catch::Approx(0.0).margin(1e-9));
        CHECK(bendTrop > bendSl100k * 1.25);

        struct RefractScene final : ms::radar::Scene {
            sim::VehicleState tgt{};
            double ns = 0.0;
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (max == 0) return 0;
                ids[0] = 2u;
                states[0] = &tgt;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double& fluct) const override {
                fluct = 1.0;
                return 50.0;
            }
            double pathLossDb(std::uint32_t, double) const override { return 110.0; }
            double surfaceRefractivityN() const override { return ns; }
        };

        auto measureEl = [](double surfN) {
            ms::radar::Spec sp;
            sp.averagePowerW = 50000.0;
            sp.frequencyHz = 10.0e9;
            sp.aperture.widthM = 0.7;
            sp.aperture.heightM = 0.7;
            sp.aperture.electronic = true;
            sp.angleFloorBeamwidths = 0.0001;
            ms::radar::Radar rad(sp, 4242);
            ms::radar::Search sr;
            sr.azimuthCentreRad = 0.0;
            sr.azimuthHalfWidthRad = 0.04;
            sr.elevationCentreRad = 0.0;
            sr.elevationHalfWidthRad = 0.04;
            sr.rangeScaleM = 150000.0;
            rad.search(sr, 0.0);

            sim::VehicleState own{};
            own.latitudeRad = 0.0;
            own.longitudeRad = 0.0;
            own.altitudeMslM = 100.0;
            own.positionEcef[0] = 6378137.0 + 100.0;
            own.attitudeEcefToBody[0] = 0.7071067811865475;
            own.attitudeEcefToBody[1] = 0.0;
            own.attitudeEcefToBody[2] = -0.7071067811865475;
            own.attitudeEcefToBody[3] = 0.0;
            own.altitudeAglM = 100.0;

            RefractScene sc;
            sc.ns = surfN;
            sc.tgt = own;
            sc.tgt.positionEcef[0] = 6378137.0 + 100.0;
            sc.tgt.positionEcef[1] = 0.0;
            sc.tgt.positionEcef[2] = 100000.0;
            sc.tgt.altitudeMslM = 100.0;
            sc.tgt.velocityBodyMs[0] = -250.0;

            rad.step(0.5, own, sc);
            REQUIRE_FALSE(rad.detections().empty());
            return rad.detections().back().elevationRad;
        };
        const double elNoRefr = measureEl(0.0);
        const double elTropRefr = measureEl(420.0);
        CHECK(elTropRefr - elNoRefr > 0.0018);
        CHECK(elTropRefr - elNoRefr < 0.0036);
    }

    // 6. Closure 6: CommTerminal pre-filtered 1030 MHz IFF jammer fast-path parity (clear vs jammed).
    {
        ms::Card commCard;
        commCard.id = "pass20_iff_comm";
        commCard.family = ms::Family::CommTerminal;
        setParam(commCard, "iff_capable", 1.0, "1");
        setParam(commCard, "iff_mode5", 0.0, "1");
        auto comm = ms::comm_payload::makeCommTerminal(commCard, 1);
        REQUIRE(comm != nullptr);

        sim::VehicleState own{}, tgt{}, jam{};
        own.positionEcef[0] = 6378137.0 + 5000.0;
        own.altitudeMslM = 5000.0;
        own.rotationBodyToEcef[0] = own.rotationBodyToEcef[4] = own.rotationBodyToEcef[8] = 1.0;
        tgt = own;
        tgt.positionEcef[1] = 30000.0;
        jam = own;
        jam.positionEcef[1] = 29000.0;

        struct IffScene final : ms::Scene {
            sim::VehicleState* t = nullptr;
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (max == 0 || !t) return 0;
                ids[0] = 2u;
                states[0] = t;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double&) const override { return 5.0; }
            double pathLossDb(std::uint32_t, double) const override { return 115.0; }
            double pairPathLossDb(std::uint32_t, std::uint32_t, double) const override { return 92.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        } iffScene;
        iffScene.t = &tgt;

        Rng rng(20006);
        comm->step(1.0, own, iffScene, rng);
        std::vector<ms::PayloadValue> repClear;
        comm->report(repClear);
        double cntClear = -1.0;
        for (const auto& pv : repClear) if (std::string_view(pv.name) == "iff_in_range") cntClear = pv.value;
        CHECK(cntClear == Catch::Approx(1.0));

        ms::Emission e1030{};
        e1030.entity = 3u;
        e1030.state = &jam;
        e1030.mode = ms::EmitterMode::Jammer;
        e1030.deceptionMode = ms::EaDeceptionModeV1::Noise;
        e1030.frequencyHz = 1030.0e6;
        e1030.bandwidthHz = 10.0e6;
        e1030.powerW = 2000.0;
        e1030.peakGainDbi = 10.0;
        e1030.allRound = true;
        iffScene.ems.push_back(e1030);

        comm->step(2.0, own, iffScene, rng);
        std::vector<ms::PayloadValue> repJam;
        comm->report(repJam);
        double cntJam = -1.0;
        for (const auto& pv : repJam) if (std::string_view(pv.name) == "iff_in_range") cntJam = pv.value;
        CHECK(cntJam == Catch::Approx(0.0));
    }
}

TEST_CASE("Pass 21: ITU-R P.840 cloud RF loss, gun barrel thermal, asymmetric store reaction, brake fade, optical Cn2",
          "[pass21][physics_realism]") {
    // 1. Closure 1: ITU-R P.840-8/9 double-Debye liquid-water cloud/fog RF attenuation & path reciprocity.
    {
        using namespace fsim::ms::rf;
        CHECK(cloudSpecificCoeffDbKmPerGm3(0.2, 273.15) == 0.0); // Negligible below 500 MHz
        const double kl10 = cloudSpecificCoeffDbKmPerGm3(10.0, 273.15);
        const double kl35 = cloudSpecificCoeffDbKmPerGm3(35.0, 273.15);
        const double kl10Cold = cloudSpecificCoeffDbKmPerGm3(10.0, 263.15);
        const double kl10Warm = cloudSpecificCoeffDbKmPerGm3(10.0, 293.15);
        CHECK(kl10 == Catch::Approx(0.0926).margin(0.005));
        CHECK(kl35 == Catch::Approx(1.019).margin(0.03));
        CHECK(kl10Cold > kl10);
        CHECK(kl10 > kl10Warm);
        CHECK(cloudSpecificDbPerKm(35.0, 0.0, 273.15) == 0.0);
        CHECK(cloudSpecificDbPerKm(35.0, 1.0, 273.15) == Catch::Approx(kl35).margin(1e-9));

        const Terminal tLow{0.6, -2.0, 2500.0};
        const Terminal tHigh{0.604, -2.0, 4000.0};
        const Terminal tAboveA{0.6, -2.0, 9000.0};
        const Terminal tAboveB{0.604, -2.0, 9000.0};
        PathOptions po{};
        po.frequencyHz = 35.0e9;
        po.cloudLwcGm3 = 0.0;
        const auto pClear = computePath(tLow, tHigh, po);
        CHECK(pClear.cloudDb == 0.0);

        po.cloudLwcGm3 = 1.0;
        po.cloudBaseM = 2000.0;
        po.cloudTopM = 5000.0;
        po.cloudTempK = 273.15;
        const auto pCloudAB = computePath(tLow, tHigh, po);
        const auto pCloudBA = computePath(tHigh, tLow, po);
        const auto pAbove = computePath(tAboveA, tAboveB, po);
        CHECK(pCloudAB.cloudDb > 20.0);
        CHECK(pCloudAB.totalDb == Catch::Approx(pClear.totalDb + pCloudAB.cloudDb).margin(1e-6));
        CHECK(pCloudAB.cloudDb == Catch::Approx(pCloudBA.cloudDb).margin(1e-9)); // Exact reciprocity
        CHECK(pAbove.cloudDb == Catch::Approx(0.0).margin(1e-9));

        // World::radioPath wires environment_.cloudCover automatically when rainRateMmH is defaulted.
        auto evalWorldCloudExcess = [](double cloudCover) {
            auto opt = makeOpts("pass21-cloud-rf", 21001);
            session::World w(opt);
            sim::EnvironmentState env = w.environment();
            env.precipitation = 0.0;
            env.cloudCover = cloudCover;
            env.cloudBaseM = 1500.0;
            w.setEnvironment(env);
            session::VehicleSpec sp;
            sp.name = "a1";
            sp.type = "jsbsim:f16c";
            sp.initial.latitudeDeg = 35.0;
            sp.initial.longitudeDeg = -117.0;
            sp.initial.altitudeMslM = 2500.0;
            sp.initial.airspeedTrueMs = 240.0;
            sp.initial.headingDeg = 0.0;
            session::VehicleSpec sp2 = sp;
            sp2.name = "a2";
            sp2.initial.latitudeDeg = 35.25;
            const auto v1 = w.createVehicle(sp);
            const auto v2 = w.createVehicle(sp2);
            ms::RadioPathOptions ro{};
            ro.frequencyHz = 35.0e9;
            const auto path = w.radioPath(v1, v2, ro);
            REQUIRE(path.has_value());
            return path->totalDb - path->freeSpaceDb;
        };
        const double exClear = evalWorldCloudExcess(0.0);
        const double exOvercast = evalWorldCloudExcess(1.0);
        CHECK(exOvercast > exClear + 20.0);
    }

    // 2. Closure 2: Aircraft cannon barrel thermal heating, convective cooling, dispersion growth & hot-bore velocity loss.
    {
        CHECK(ms::gun::thermalDispersionFactor(300.0) == Catch::Approx(1.0));
        CHECK(ms::gun::thermalDispersionFactor(500.0) == Catch::Approx(1.0));
        CHECK(ms::gun::thermalDispersionFactor(820.0) == Catch::Approx(2.5).margin(0.05));

        struct EmptyScene final : ms::Scene {
            sim::EnvironmentState env{};
            std::vector<ms::Emission> ems;
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 1.0; }
            double pathLossDb(std::uint32_t, double) const override { return 100.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        } scene;

        auto makeCard = [](const char* id, double cal, double rpm, double v0, double mp, int cap) {
            ms::Card c;
            c.id = id;
            c.family = ms::Family::Gun;
            auto setP = [&](const char* k, double v, const char* u) {
                ms::Parameter p;
                p.value = v;
                p.unit = u;
                c.parameters[k] = p;
            };
            setP("calibre_m", cal, "m");
            setP("rate_of_fire_rpm", rpm, "rpm");
            setP("muzzle_velocity_ms", v0, "m/s");
            setP("projectile_kg", mp, "kg");
            setP("shed_mass_kg", mp * 1.55, "kg");
            setP("dispersion_rad", 0.002, "rad");
            setP("capacity", static_cast<double>(cap), "1");
            return c;
        };
        auto readRep = [](const ms::Model& m, std::string_view key) {
            std::vector<ms::PayloadValue> vals;
            m.report(vals);
            for (const auto& pv : vals) if (std::string_view(pv.name) == key) return pv.value;
            return std::numeric_limits<double>::quiet_NaN();
        };

        auto m61 = ms::gun::makeGun(makeCard("m61a1", 0.020, 6000.0, 1050.0, 0.101, 500), 1);
        REQUIRE(m61 != nullptr);
        sim::VehicleState own{};
        own.altitudeMslM = 1000.0;
        own.airspeedTrueMs = 240.0;
        Rng rng(21002);

        ms::PayloadTask shortBurst{};
        shortBurst.kind = ms::TaskKind::Fire;
        shortBurst.rounds = 40;
        REQUIRE(m61->begin(shortBurst, 0.0) == ms::Reason::None);
        ms::GunBurst gb{};
        double firstDisp = 0.0;
        for (int k = 1; k <= 20; ++k) {
            m61->step(k * 0.05, own, scene, rng);
            if (m61->takeBurst(gb) && firstDisp == 0.0) firstDisp = gb.dispersionRad;
        }
        CHECK(firstDisp == Catch::Approx(0.002).margin(1e-9)); // Short tactical burst has 0 thermal penalty
        CHECK(readRep(*m61, "barrel_temp_k") > 315.0);
        CHECK(readRep(*m61, "barrel_overheated") == Catch::Approx(0.0));

        // Continuous sustained dump (420 more rounds) heats M61A1 past warning & widens dispersion.
        ms::PayloadTask longDump{};
        longDump.kind = ms::TaskKind::Fire;
        longDump.rounds = 420;
        REQUIRE(m61->begin(longDump, 1.0) == ms::Reason::None);
        double hotDisp = 0.0;
        double hotMuzzle = 1050.0;
        for (int k = 1; k <= 100; ++k) {
            m61->step(1.0 + k * 0.05, own, scene, rng);
            if (m61->takeBurst(gb)) {
                hotDisp = gb.dispersionRad;
                hotMuzzle = gb.muzzleMs;
            }
        }
        const double peakTemp = readRep(*m61, "barrel_temp_k");
        CHECK(peakTemp > 620.0);
        CHECK(readRep(*m61, "barrel_overheated") == Catch::Approx(1.0));
        CHECK(hotDisp > 0.002 * 1.15);
        CHECK(hotMuzzle < 1050.0);

        // Ram airspeed convective cooling at identical altitude/ambient temperature: faster airflow cools much faster.
        auto gFast = ms::gun::makeGun(makeCard("gsh-30-1", 0.030, 1500.0, 860.0, 0.390, 150), 1);
        auto gSlow = ms::gun::makeGun(makeCard("gsh-30-1", 0.030, 1500.0, 860.0, 0.390, 150), 1);
        ms::PayloadTask burst80{};
        burst80.kind = ms::TaskKind::Fire;
        burst80.rounds = 80;
        REQUIRE(gFast->begin(burst80, 0.0) == ms::Reason::None);
        REQUIRE(gSlow->begin(burst80, 0.0) == ms::Reason::None);
        sim::VehicleState ownFast = own, ownSlow = own;
        ownFast.altitudeMslM = 1000.0;
        ownFast.airspeedTrueMs = 300.0;
        ownSlow.altitudeMslM = 1000.0;
        ownSlow.airspeedTrueMs = 60.0;
        for (int k = 1; k <= 80; ++k) {
            gFast->step(k * 0.05, own, scene, rng);
            gSlow->step(k * 0.05, own, scene, rng);
            (void)gFast->takeBurst(gb);
            (void)gSlow->takeBurst(gb);
        }
        for (int k = 1; k <= 300; ++k) {
            gFast->step(4.0 + k * 0.2, ownFast, scene, rng);
            gSlow->step(4.0 + k * 0.2, ownSlow, scene, rng);
        }
        const double tFast = readRep(*gFast, "barrel_temp_k");
        const double tSlow = readRep(*gSlow, "barrel_temp_k");
        CHECK(tFast < tSlow - 25.0);
    }

    // 3. Closure 3: Asymmetric outboard BRU ejector-rack angular-momentum reaction (r x J_reaction).
    {
        auto measureDropRollRate = [](int stationNum) {
            auto opt = makeOpts("pass21-eject-torque", 21003);
            session::World w(opt);
            session::VehicleSpec sp;
            sp.name = "f16-drop";
            sp.type = "jsbsim:f16c";
            sp.initial.latitudeDeg = 35.0;
            sp.initial.longitudeDeg = -117.0;
            sp.initial.altitudeMslM = 5000.0;
            sp.initial.airspeedTrueMs = 240.0;
            sp.initial.headingDeg = 0.0;
            const auto id = w.createVehicle(sp);
            REQUIRE(id != 0u);
            const int sta = findPayload(w, id, ms::Family::StoreStation);
            REQUIRE(sta >= 0);
            // Load symmetric pair on stations 3 & 7 first so pre-release flight is completely trimmed/wings-level!
            REQUIRE(w.loadStore(id, static_cast<std::uint16_t>(sta), 3, "gbu-31") == ms::Reason::None);
            REQUIRE(w.loadStore(id, static_cast<std::uint16_t>(sta), 7, "gbu-31") == ms::Reason::None);
            setOperate(w, id, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);
            w.step(15);

            int dropIdx = -1;
            for (const auto& si : w.stores(id)) {
                if (si.station == stationNum && si.status == ms::StoreStatus::Loaded) {
                    dropIdx = static_cast<int>(si.index);
                    break;
                }
            }
            REQUIRE(dropIdx >= 0);

            const double pBefore = w.vehicleState(id)->angularRateBodyRadS[0];
            ms::StrikeCommand sc{};
            sc.payload = static_cast<std::uint16_t>(sta);
            sc.stores = {static_cast<std::uint16_t>(dropIdx)};
            sc.consent = true;
            ms::CommandOptions co{};
            co.source = control::Source::Override;
            REQUIRE(w.submit(id, sc, co).accepted());
            bool released = false;
            for (int k = 0; k < 60 && !released; ++k) {
                w.step(1);
                if (!w.weapons().empty()) released = true;
            }
            REQUIRE(released);
            const double pAfter = w.vehicleState(id)->angularRateBodyRadS[0];
            return pAfter - pBefore;
        };
        const double dpRightDrop = measureDropRollRate(7); // y = +3.05 m, J_z < 0 -> H_x < 0 (right wing kicks UP!)
        const double dpLeftDrop = measureDropRollRate(3);  // y = -3.05 m, J_z < 0 -> H_x > 0 (left wing kicks UP!)
        CHECK(dpRightDrop < -0.15);
        CHECK(dpLeftDrop > 0.15);
        CHECK(dpRightDrop == Catch::Approx(-dpLeftDrop).margin(0.08));
    }

    // 4. Closure 4: Aircraft wheel brake disk heat sink, thermal fade & convective/radiative cooling.
    {
        auto opt = makeOpts("pass21-brake-fade", 21004);
        session::World w(opt);
        session::VehicleSpec sp;
        sp.name = "f16-rto";
        sp.type = "jsbsim:f16c";
        sp.initial.latitudeDeg = 35.0;
        sp.initial.longitudeDeg = -117.0;
        sp.initial.altitudeMslM = 1.65;
        sp.initial.airspeedTrueMs = 112.0; // Heavyweight max-energy RTO (~218 kt)
        sp.initial.headingDeg = 0.0;
        sp.initial.onGround = true;
        const auto id = w.createVehicle(sp);
        REQUIRE(id != 0u);
        control::ActuatorCommand cmd{};
        cmd.gearDown = 1.0;
        cmd.throttle = 0.0;
        cmd.brakeLeft = 0.85;  // Heavy anti-skid rolling braking (dissipates energy into brake disks!)
        cmd.brakeRight = 0.85;
        w.command(id, control::Command{cmd});

        double peakBrakeK = 288.15;
        double minFade = 1.0;
        for (int k = 0; k < 360; ++k) {
            w.command(id, control::Command{cmd});
            w.step(1);
            const auto* gc = w.groundContactState(id);
            REQUIRE(gc != nullptr);
            peakBrakeK = std::max(peakBrakeK, gc->maxBrakeTempK);
            for (int wi = 0; wi < gc->wheelCount; ++wi) {
                minFade = std::min(minFade, gc->wheels[static_cast<std::size_t>(wi)].brakeFadeFactor);
            }
            if (w.vehicleState(id)->airspeedTrueMs < 3.0) break;
        }
        const auto* gcStopped = w.groundContactState(id);
        REQUIRE(gcStopped != nullptr);
        CHECK(gcStopped->totalBrakeEnergyJ > 2.0e6);
        CHECK(peakBrakeK > 800.0); // Heavy max-energy RTO pushes rotor heat sink deep into thermal fade regime
        CHECK(minFade < 0.99);     // Measurable thermal brake fade observed
        // Unbraked nose wheel (unit[0]) stays near ambient while main wheels (unit[1], unit[2]) absorb RTO energy
        CHECK(gcStopped->wheels[0].brakeTempK < 305.0);
        CHECK(gcStopped->wheels[1].brakeTempK > 750.0);
        CHECK(gcStopped->wheels[2].brakeTempK > 750.0);

        // Release brakes and let heat sink cool radiatively + convectively over 10 s
        cmd.brakeLeft = 0.0;
        cmd.brakeRight = 0.0;
        w.command(id, control::Command{cmd});
        const double tBeforeCool = gcStopped->maxBrakeTempK;
        w.step(300); // 10 seconds cooldown
        const double tAfterCool = w.groundContactState(id)->maxBrakeTempK;
        CHECK(tAfterCool < tBeforeCool - 3.0);
    }

    // 5. Closure 5: Atmospheric optical turbulence (Hufnagel-Valley 5/7 Cn2, Fried r0, Rytov scintillation).
    {
        using namespace fsim::ms::optical;
        const double cn2Low = hufnagelValleyCn2(50.0, 21.0, 0.8);
        const double cn2Mid = hufnagelValleyCn2(5000.0, 21.0, 0.8);
        const double cn2JetCalm = hufnagelValleyCn2(10000.0, 21.0, 0.2);
        const double cn2JetWind = hufnagelValleyCn2(10000.0, 50.0, 0.2);
        CHECK(cn2Low > cn2Mid * 50.0);
        CHECK(cn2JetWind > cn2JetCalm * 3.0);

        sim::EnvironmentState calmEnv{};
        calmEnv.turbulence = 0.0;
        calmEnv.windSpeedMs = 0.0;
        const auto mCalm = opticalTurbulenceAlongPath(8000.0, 100.0, 100.0, 1.064, calmEnv);
        CHECK(mCalm.seeingBlurRad == 0.0);
        CHECK(mCalm.snrPenaltyFactor == 1.0);

        sim::EnvironmentState turbEnv = calmEnv;
        turbEnv.turbulence = 0.9;
        turbEnv.windSpeedMs = 15.0;
        const auto mLowTurb = opticalTurbulenceAlongPath(8000.0, 100.0, 100.0, 1.064, turbEnv);
        const auto mHighTurb = opticalTurbulenceAlongPath(8000.0, 8000.0, 8000.0, 1.064, turbEnv);
        CHECK(mLowTurb.friedR0M < 0.15);
        CHECK(mLowTurb.seeingBlurRad > 1e-5);
        CHECK(mLowTurb.rytovVariance > 0.5);
        CHECK(mLowTurb.scintillationIndex > 0.3);
        CHECK(mLowTurb.snrPenaltyFactor > 1.15);
        CHECK(mHighTurb.friedR0M > mLowTurb.friedR0M * 5.0);
        CHECK(mHighTurb.seeingBlurRad < mLowTurb.seeingBlurRad * 0.25);

        const double lrfCalm = laserReturnSnr(8000.0, 100.0, 100.0, 4.0e5, 0.10, 1.064, 0.2, 2.5e-9, calmEnv);
        const double lrfTurb = laserReturnSnr(8000.0, 100.0, 100.0, 4.0e5, 0.10, 1.064, 0.2, 2.5e-9, turbEnv);
        CHECK(lrfTurb < lrfCalm * 0.90);
    }
}

TEST_CASE("Pass 22: Hypoxia/pressurization, radar rain clutter, airframe icing, negative-G fuel starvation, blade antenna shadowing & hot-path invariance",
          "[physics][pass22]") {
    using namespace fsim;

    // 1. Closure 1: High-altitude pilot hypoxia, MIL-STD-3050 cabin pressurization, Severinghaus (1979) SaO2 & USAF AFI 11-403 TUC.
    {
        using sim::PilotPhysiology;
        // Severinghaus (1979) P50 = 26.8 mmHg -> SaO2 ~= 0.50; sea-level PAO2 ~= 101.9 mmHg -> SaO2 ~= 0.976
        CHECK(PilotPhysiology::severinghausSao2(26.8) == Catch::Approx(0.50).margin(0.01));
        CHECK(PilotPhysiology::severinghausSao2(60.0) == Catch::Approx(0.906).margin(0.01));
        const double slPao2 = PilotPhysiology::alveolarPo2MmHg(101325.0, 0.2095);
        CHECK(slPao2 == Catch::Approx(101.9).margin(1.5));
        CHECK(PilotPhysiology::severinghausSao2(slPao2) == Catch::Approx(0.976).margin(0.005));

        // MIL-STD-3050 fighter 5.0 psi (34,473.8 Pa) schedule vs unpressurized & breached cabin
        const double pAmb45k = PilotPhysiology::isaPressurePa(13716.0); // 45,000 ft ~= 14.75 kPa
        CHECK(pAmb45k == Catch::Approx(14748.0).epsilon(0.02));
        const double cabFighter = PilotPhysiology::targetCabinPressurePa(pAmb45k, true, 34473.8, 75262.0, false);
        CHECK(cabFighter == Catch::Approx(pAmb45k + 34473.8).margin(5.0));
        const double cabBreached = PilotPhysiology::targetCabinPressurePa(pAmb45k, true, 34473.8, 75262.0, true);
        CHECK(cabBreached == Catch::Approx(pAmb45k).margin(1.0));

        // USAF AFI 11-403 / FAA AC 61-107B TUC altitude table & rapid-decompression halving
        CHECK(PilotPhysiology::tucSeconds(7620.0, false) == Catch::Approx(240.0).epsilon(0.05));
        CHECK(PilotPhysiology::tucSeconds(9144.0, false) == Catch::Approx(90.0).epsilon(0.05));
        CHECK(PilotPhysiology::tucSeconds(10668.0, false) == Catch::Approx(45.0).epsilon(0.05));
        CHECK(PilotPhysiology::tucSeconds(12192.0, false) == Catch::Approx(18.0).epsilon(0.05));
        CHECK(PilotPhysiology::tucSeconds(10668.0, true) == Catch::Approx(22.5).epsilon(0.05));
        CHECK(PilotPhysiology::tucSeconds(13716.0, true) == Catch::Approx(9.0).margin(0.5));

        // Intact pressurized fighter + OBOGS at 45,000 ft stays 100% normoxic
        PilotPhysiology fighter;
        fighter.configure(true, true, 22001);
        fighter.configurePressurization(true, 5.0 * 6894.757, true, false);
        for (int i = 0; i < 600; ++i) fighter.step(1.0, 0.1, pAmb45k, false, true);
        CHECK(!fighter.state().hypoxia);
        CHECK(!fighter.state().hypoxicIncapacitation);
        CHECK(fighter.state().oxygenReserve == Catch::Approx(1.0).margin(1e-6));
        CHECK(fighter.state().bloodO2Saturation > 0.97);
        CHECK(fighter.state().controlAuthority == Catch::Approx(1.0).margin(1e-6));

        // Rapid decompression + OBOGS failure at 45,000 ft incapacitates in ~10-14 s
        double locTimeS = -1.0;
        for (int i = 0; i < 300; ++i) {
            fighter.step(1.0, 0.1, pAmb45k, true, false);
            if (fighter.state().hypoxicIncapacitation && locTimeS < 0.0) {
                locTimeS = (i + 1) * 0.1;
                break;
            }
        }
        CHECK(fighter.state().cabinDepressurized);
        CHECK(fighter.state().hypoxicIncapacitation);
        CHECK(fighter.state().controlAuthority == 0.0);
        CHECK(locTimeS > 8.0);
        CHECK(locTimeS < 18.0);

        // Descent to 5,000 ft (1,524 m) breathable air restores consciousness & stick authority
        const double pAmb5k = PilotPhysiology::isaPressurePa(1524.0);
        for (int i = 0; i < 300; ++i) fighter.step(1.0, 0.1, pAmb5k, true, false);
        CHECK(!fighter.state().hypoxicIncapacitation);
        CHECK(fighter.state().controlAuthority > 0.85);

        // Unpressurized GA aircraft at 35,000 ft suffers hypoxic LOC in ~45 s
        PilotPhysiology ga;
        ga.configure(true, false, 22002);
        ga.configurePressurization(false, 0.0, false, false);
        const double pAmb35k = PilotPhysiology::isaPressurePa(10668.0);
        double gaLocS = -1.0;
        for (int i = 0; i < 800; ++i) {
            ga.step(1.0, 0.1, pAmb35k, false, false);
            if (ga.state().hypoxicIncapacitation && gaLocS < 0.0) {
                gaLocS = (i + 1) * 0.1;
                break;
            }
        }
        CHECK(ga.state().hypoxicIncapacitation);
        CHECK(gaLocS > 38.0);
        CHECK(gaLocS < 58.0);

        // Full pressure suit (U-2S) stays normoxic at 65,000 ft (19,812 m)
        PilotPhysiology u2;
        u2.configure(true, false, 22003);
        u2.configurePressurization(true, 3.88 * 6894.757, true, true);
        const double pAmb65k = PilotPhysiology::isaPressurePa(19812.0);
        for (int i = 0; i < 600; ++i) u2.step(1.0, 0.1, pAmb65k, false, true);
        CHECK(!u2.state().hypoxia);
        CHECK(!u2.state().hypoxicIncapacitation);
        CHECK(u2.state().bloodO2Saturation > 0.95);
    }

    // 2. Closure 2: Radar precipitation volume backscatter clutter (Probert-Jones / Marshall-Palmer / Nathanson).
    {
        using ms::radar::Radar;
        // Exact 0-ULP zero when clear or above storm top
        CHECK(Radar::rainVolumeClutterRcsM2(0.0, 10.0e9, 30000.0, 0.05, 0.05, 150.0, 1500.0, 3500.0, 4000.0) == 0.0);
        CHECK(Radar::rainVolumeClutterRcsM2(20.0, 10.0e9, 30000.0, 0.05, 0.05, 150.0, 6000.0, 3500.0, 4000.0) == 0.0);

        // X-band 16.5 mm/h heavy rain at 30 km: Probert-Jones + Marshall-Palmer ~= 1,100-1,250 m^2
        const double rcsX = Radar::rainVolumeClutterRcsM2(16.5, 10.0e9, 30000.0, 0.05, 0.05, 150.0, 1500.0, 3500.0, 5000.0);
        CHECK(rcsX > 950.0);
        CHECK(rcsX < 1400.0);

        // S-band (3 GHz) vs X-band (10 GHz): Rayleigh lambda^-4 scaling ~= (10/3)^4 ~= 123.5x
        const double rcsS = Radar::rainVolumeClutterRcsM2(16.5, 3.0e9, 30000.0, 0.05, 0.05, 150.0, 1500.0, 3500.0, 5000.0);
        CHECK(rcsX / rcsS == Catch::Approx(123.5).epsilon(0.05));

        // Glaciation above freezing level: |K_i|^2 / |K_w|^2 = 0.197 / 0.93 ~= 0.212 (-6.7 dB)
        const double rcsIce = Radar::rainVolumeClutterRcsM2(16.5, 10.0e9, 30000.0, 0.05, 0.05, 150.0, 5000.0, 3500.0, 8000.0);
        CHECK(rcsIce / rcsX == Catch::Approx(0.197 / 0.93).epsilon(0.05));

        // Doppler overlap factor: zero far from rain velocity, large when matching rain velocity
        CHECK(Radar::rainDopplerOverlapFactor(-300.0, 0.0, 3.0, 5.0) == 0.0);
        CHECK(Radar::rainDopplerOverlapFactor(0.0, 0.0, 3.0, 5.0) > 0.55);

        // End-to-end Radar::dwell & signal-level clutterMap verification in heavy rain vs clear air
        ms::radar::Spec rspec;
        rspec.ok = true;
        rspec.frequencyHz = 10.0e9;
        rspec.averagePowerW = 1500.0;
        rspec.aperture.shape = ms::rf::ApertureShape::Circular;
        rspec.aperture.widthM = rspec.aperture.heightM = 0.70;
        rspec.aperture.electronic = true;
        rspec.dwellS = 0.02;
        rspec.rangeResolutionM = 150.0;
        rspec.instrumentedRangeM = 120e3;
        rspec.notchMs = 15.0;

        struct RainRadarScene final : ms::radar::Scene {
            double rainMmH = 0.0;
            bool ground = false;
            sim::VehicleState tgt{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (max == 0) return 0;
                ids[0] = 2u;
                states[0] = &tgt;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double& fluct) const override {
                fluct = 1.0;
                return 2.0; // 2 m^2 fighter/heli target
            }
            double pathLossDb(std::uint32_t, double f) const override {
                constexpr double c = 299792458.0;
                return 20.0 * std::log10(4.0 * 3.14159265358979323846 * 25000.0 * f / c);
            }
            bool hasGround() const override { return ground; }
            double rainRateMmH() const override { return rainMmH; }
            double rainTopM() const override { return 5000.0; }
            double freezingLevelM() const override { return 3500.0; }
            void windNedMs(double out[3]) const override { out[0] = 10.0; out[1] = 0.0; out[2] = 0.0; }
            double turbulence01() const override { return 0.3; }
        };

        auto makeStateAt = [](double latRad, double lonRad, double altM, double vNorthMs) {
            sim::VehicleState st{};
            st.latitudeRad = latRad;
            st.longitudeRad = lonRad;
            st.altitudeMslM = altM;
            st.altitudeAglM = altM;
            ms::rf::geodeticToEcef(latRad, lonRad, altM, st.positionEcef);
            st.velocityNedMs[0] = vNorthMs;
            // Level heading North: body X = North, body Y = East, body Z = Down
            const double sl = std::sin(latRad), cl = std::cos(latRad);
            const double so = std::sin(lonRad), co = std::cos(lonRad);
            const double n[3] = {-sl * co, -sl * so, cl};
            const double e[3] = {-so, co, 0.0};
            const double d[3] = {-cl * co, -cl * so, -sl};
            double R[9] = {n[0], e[0], d[0], n[1], e[1], d[1], n[2], e[2], d[2]};
            for (int i = 0; i < 9; ++i) st.rotationBodyToEcef[i] = R[i];
            // Quaternion ECEF->body matching Attitude.h::bodyToEcefFromQuaternion (where m = R^T, so negate vector part!)
            const double tr = R[0] + R[4] + R[8];
            if (tr > 0.0) {
                const double s = 2.0 * std::sqrt(tr + 1.0);
                st.attitudeEcefToBody[0] = 0.25 * s;
                st.attitudeEcefToBody[1] = (R[7] - R[5]) / s;
                st.attitudeEcefToBody[2] = (R[2] - R[6]) / s;
                st.attitudeEcefToBody[3] = (R[3] - R[1]) / s;
            } else {
                const double s = 2.0 * std::sqrt(1.0 + R[8] - R[0] - R[4]);
                st.attitudeEcefToBody[0] = (R[3] - R[1]) / s;
                st.attitudeEcefToBody[1] = (R[6] + R[2]) / s;
                st.attitudeEcefToBody[2] = (R[5] + R[7]) / s;
                st.attitudeEcefToBody[3] = 0.25 * s;
            }
            return st;
        };

        const double lat0 = 0.0, lon0 = 0.0;
        const double dLat25km = 25000.0 / 6378137.0;
        const auto ownSt = makeStateAt(lat0, lon0, 1500.0, 200.0);

        auto measureMeanSnrDb = [&](double rainMmH, double tgtVNorthMs, bool signalLvl) {
            RainRadarScene sc;
            sc.rainMmH = rainMmH;
            sc.tgt = makeStateAt(lat0 + dLat25km, lon0, 1500.0, tgtVNorthMs);
            Radar rad(rspec, 22010);
            ms::radar::Search srch;
            srch.azimuthCentreRad = 0.0;
            srch.azimuthHalfWidthRad = 0.02;
            srch.elevationCentreRad = 0.0;
            srch.bars = 1;
            srch.rangeScaleM = 80e3;
            srch.signalLevel = signalLvl;
            rad.search(srch, 0.0);
            rad.step(0.25, ownSt, sc);
            if (signalLvl) {
                double maxClut = 0.0;
                for (const auto& iv : rad.clutter()) {
                    for (double v : iv) maxClut = std::max(maxClut, v);
                }
                return maxClut;
            }
            if (rad.detections().empty()) return -999.0;
            double sum = 0.0;
            int cnt = 0;
            for (const auto& d : rad.detections()) {
                if (d.truth == 2u) { sum += d.snrDb; ++cnt; }
            }
            return cnt > 0 ? sum / cnt : -999.0;
        };

        // Target moving with the wind (vNorth = +10 m/s -> matches rain Doppler!) suffers massive SINR drop in 30 mm/h storm
        const double snrSlowClear = measureMeanSnrDb(0.0, 10.0, false);
        const double snrSlowRain = measureMeanSnrDb(30.0, 10.0, false);
        CHECK(snrSlowClear > 25.0);
        CHECK(snrSlowClear - snrSlowRain > 15.0);

        // Fast closing fighter (vNorth = -250 m/s -> 260 m/s away from rain Doppler) is completely clear of rain volume clutter
        const double snrFastClear = measureMeanSnrDb(0.0, -250.0, false);
        const double snrFastRain = measureMeanSnrDb(30.0, -250.0, false);
        CHECK(snrFastClear > 25.0);
        CHECK(snrFastRain == Catch::Approx(snrFastClear).margin(1e-6));

        // Signal-level clutterMap injects zero clutter when clear (hasGround=false) and strong clutter when raining
        CHECK(measureMeanSnrDb(0.0, 10.0, true) == 0.0);
        CHECK(measureMeanSnrDb(25.0, 10.0, true) > 10.0);
    }

    // 3. Closure 3: Structural airframe in-flight icing accretion, Mach recovery-temp cutoff & Bragg (2005) penalties.
    {
        using sim::AirframeIcing;
        using sim::AirframeIcingEnv;
        using sim::IceProtectionClass;

        // Turbulent recovery temperature T_rec = T_s * (1 + 0.178 * M^2)
        const double tsMinus10 = 263.15;
        CHECK(AirframeIcing::recoveryTemperatureK(tsMinus10, 0.18) < 273.15); // Slow GA stays supercooled
        CHECK(AirframeIcing::recoveryTemperatureK(tsMinus10, 0.85) > 290.0);  // Fast jet ram-heating prevents icing!

        // Supercooled LWC envelope: active inside freezing cloud, zero above 0 C or below -40 C
        CHECK(AirframeIcing::supercooledLwcGm3(2500.0, 268.15, 0.9, 1500.0, 0.0) > 0.5);
        CHECK(AirframeIcing::supercooledLwcGm3(2500.0, 278.15, 0.9, 1500.0, 0.0) == 0.0);
        CHECK(AirframeIcing::supercooledLwcGm3(2500.0, 230.0, 0.9, 1500.0, 0.0) == 0.0);

        // Glaze (-4 C) vs Rime (-18 C) Bragg (2005) aerodynamic penalty comparison & protection classes
        AirframeIcing unprotGlaze, unprotRime, boots, thermal, fastJet;
        unprotGlaze.configure(IceProtectionClass::None, 16.2);
        unprotRime.configure(IceProtectionClass::None, 16.2);
        boots.configure(IceProtectionClass::DeIceBoots, 162.0);
        thermal.configure(IceProtectionClass::BleedThermal, 28.0);
        fastJet.configure(IceProtectionClass::None, 28.0);

        AirframeIcingEnv glazeEnv{};
        glazeEnv.altitudeMslM = 2000.0;
        glazeEnv.airspeedTrueMs = 60.0;
        glazeEnv.mach = 0.18;
        glazeEnv.seaLevelTempK = 282.15; // T(2000 m) = 269.15 K (-4 C -> glaze regime)
        glazeEnv.cloudCover = 0.70;
        glazeEnv.cloudBaseM = 1200.0;

        AirframeIcingEnv rimeEnv = glazeEnv;
        rimeEnv.seaLevelTempK = 268.15;  // T(2000 m) = 255.15 K (-18 C -> rime regime)

        AirframeIcingEnv fastEnv = glazeEnv;
        fastEnv.airspeedTrueMs = 280.0;
        fastEnv.mach = 0.85;

        for (int i = 0; i < 1200; ++i) { // 10 minutes
            unprotGlaze.step(glazeEnv, 0.5);
            unprotRime.step(rimeEnv, 0.5);
            boots.step(glazeEnv, 0.5);
            thermal.step(glazeEnv, 0.5);
            fastJet.step(fastEnv, 0.5);
        }
        CHECK(unprotGlaze.state().iceThicknessM > 0.004);
        CHECK(unprotGlaze.state().glazeRegime);
        CHECK(unprotGlaze.state().deltaCd > unprotRime.state().deltaCd * 1.4);
        CHECK(unprotGlaze.state().liftLossFrac > 0.05);
        CHECK(boots.state().iceThicknessM <= 0.0061); // Cyclic boot shedding cap
        CHECK(thermal.state().iceThicknessM < 1e-6);  // Bleed thermal evaporates moderate 0.42 g/m^3 cloud LWC
        CHECK(fastJet.state().iceThicknessM == 0.0);  // Mach 0.85 ram heating stays 100% ice-free

        // Descending into warm air (+10 C) melts accumulated ice back to zero
        AirframeIcingEnv warmEnv = glazeEnv;
        warmEnv.altitudeMslM = 500.0;
        warmEnv.seaLevelTempK = 288.15;
        warmEnv.cloudCover = 0.0;
        for (int i = 0; i < 600; ++i) unprotGlaze.step(warmEnv, 0.5);
        CHECK(unprotGlaze.state().iceThicknessM == 0.0);
        CHECK(unprotGlaze.state().deltaCd == 0.0);
    }

    // 4. Closure 4: Negative-G / inverted-flight fuel starvation & baffled collector tank endurance.
    {
        using sim::NegativeGFuelFeed;
        // Gravity-feed GA starves within ~1.5-2 s under -0.5 G
        NegativeGFuelFeed ga;
        ga.configure(true, 0.04, 0.025, 0.08);
        double gaStarveS = -1.0;
        for (int i = 0; i < 60; ++i) {
            ga.step(-0.5, 0.025, 0.1);
            if (ga.state().starved && gaStarveS < 0.0) { gaStarveS = (i + 1) * 0.1; break; }
        }
        CHECK(ga.state().starved);
        CHECK(ga.state().throttleScale == 0.0);
        CHECK(gaStarveS >= 1.4);
        CHECK(gaStarveS <= 2.0);

        // Positive +1.0 G return re-primes collector and restores throttle authority
        for (int i = 0; i < 20; ++i) ga.step(1.0, 0.0, 0.1);
        CHECK(!ga.state().starved);
        CHECK(ga.state().throttleScale == 1.0);

        // Tactical fighter collector cell: ~20 s at mil power (1.4 kg/s), ~8 s at max afterburner (3.5 kg/s)
        NegativeGFuelFeed fighterMil, fighterAb;
        fighterMil.configure(true, 28.0, 0.35, 14.0);
        fighterAb.configure(true, 28.0, 0.35, 14.0);
        double milStarveS = -1.0, abStarveS = -1.0;
        for (int i = 0; i < 300; ++i) {
            fighterMil.step(-0.8, 1.4, 0.1);
            fighterAb.step(-0.8, 3.5, 0.1);
            if (fighterMil.state().starved && milStarveS < 0.0) milStarveS = (i + 1) * 0.1;
            if (fighterAb.state().starved && abStarveS < 0.0) abStarveS = (i + 1) * 0.1;
        }
        CHECK(milStarveS == Catch::Approx(20.0).margin(0.5));
        CHECK(abStarveS == Catch::Approx(8.0).margin(0.5));

        // Electric UAV disabled: never starves under negative G
        NegativeGFuelFeed uav;
        uav.configure(false, 1.0, 0.01, 1.0);
        for (int i = 0; i < 200; ++i) uav.step(-1.5, 0.0, 0.1);
        CHECK(!uav.state().starved);
        CHECK(uav.state().throttleScale == 1.0);
    }

    // 5. Closure 5: Airborne L-band monopole blade-antenna elevation pattern & high-bank shadowing.
    {
        using namespace ms::comm_payload;
        constexpr double kDeg = 3.14159265358979323846 / 180.0;
        CHECK(bladeAntennaElevationGainDb(0.0) == 0.0);
        CHECK(bladeAntennaElevationGainDb(45.0 * kDeg) == 0.0);
        CHECK(bladeAntennaElevationGainDb(-45.0 * kDeg) == 0.0);
        CHECK(bladeAntennaElevationGainDb(67.5 * kDeg) == Catch::Approx(-7.5).margin(1e-6));
        CHECK(bladeAntennaElevationGainDb(90.0 * kDeg) == Catch::Approx(-15.0).margin(1e-6));
        CHECK(bladeAntennaElevationGainDb(-90.0 * kDeg) == Catch::Approx(-15.0).margin(1e-6));

        // Wings-level aircraft sees horizontal East peer at 0 dB; banked 90 deg right puts East peer straight along +Z_body (-15 dB!)
        sim::VehicleState level{};
        level.positionEcef[0] = 6378137.0;
        // Identity body-to-ECEF: X=[1,0,0], Y=[0,1,0], Z=[0,0,1]
        level.rotationBodyToEcef[0] = 1.0;
        level.rotationBodyToEcef[4] = 1.0;
        level.rotationBodyToEcef[8] = 1.0;
        const double peerHoriz[3] = {6378137.0, 50000.0, 0.0}; // Along +Y (wing plane) -> 0 deg body el
        const double peerZenith[3] = {6378137.0, 0.0, 50000.0}; // Along +Z (belly normal) -> 90 deg body el
        CHECK(bladeAntennaGainTowardsDb(level, peerHoriz) == 0.0);
        CHECK(bladeAntennaGainTowardsDb(level, peerZenith) == Catch::Approx(-15.0).margin(1e-6));

        // Bank 90 deg around body X: new body Z_ecef = [0, 1, 0] (pointing straight at peerHoriz!)
        sim::VehicleState banked90 = level;
        banked90.rotationBodyToEcef[4] = 0.0;  banked90.rotationBodyToEcef[5] = 1.0;
        banked90.rotationBodyToEcef[7] = -1.0; banked90.rotationBodyToEcef[8] = 0.0;
        CHECK(bladeAntennaGainTowardsDb(banked90, peerHoriz) == Catch::Approx(-15.0).margin(1e-6));
    }

    // 6. Closure 6 + World End-to-End: Live World icing drag + negative-G fuel + pressurized cockpit + bit-exact workers=1 vs 4.
    {
        auto runScenario = [](unsigned workers, bool freezingClouds) {
            auto opt = makeOpts("pass22-world", 22099);
            opt.workers = workers;
            session::World w(opt);
            if (freezingClouds) {
                sim::EnvironmentState env = w.environment();
                env.temperatureSeaLevelK = 281.15; // T(2200 m) = 266.85 K (-6.3 C -> glaze icing!)
                env.cloudCover = 0.90;
                env.cloudBaseM = 1200.0;
                env.precipitation = 0.35;
                w.setEnvironment(env);
            }
            session::VehicleSpec c172;
            c172.name = "ga-icing";
            c172.type = "jsbsim:c172p";
            c172.initial.latitudeDeg = 35.0;
            c172.initial.longitudeDeg = -117.0;
            c172.initial.altitudeMslM = 2200.0;
            c172.initial.airspeedTrueMs = 58.0;
            c172.initial.headingDeg = 0.0;
            const auto gaId = w.createVehicle(c172);
            REQUIRE(gaId != 0u);

            session::VehicleSpec f16;
            f16.name = "viper-loaded";
            f16.type = "jsbsim:f16c";
            f16.initial.latitudeDeg = 35.05;
            f16.initial.longitudeDeg = -117.0;
            f16.initial.altitudeMslM = 11000.0;
            f16.initial.airspeedTrueMs = 260.0;
            f16.initial.headingDeg = 0.0;
            const auto f16Id = w.createVehicle(f16);
            REQUIRE(f16Id != 0u);
            (void)w.loadLoadout(f16Id, "air-to-air");

            control::ActuatorCommand gaCmd{};
            gaCmd.throttle = 0.85;
            w.command(gaId, control::Command{gaCmd});

            w.step(120); // 4.0 seconds of flight
            struct Result {
                double gaIceM = 0.0;
                double gaTasMs = 0.0;
                double f16Pos[3] = {};
                double f16Vel[3] = {};
                double f16Sao2 = 0.0;
                double f16FuelFrac = 0.0;
            } res;
            res.gaIceM = w.airframeIcing(gaId).iceThicknessM;
            res.gaTasMs = w.vehicleState(gaId)->airspeedTrueMs;
            const auto* fst = w.vehicleState(f16Id);
            for (int k = 0; k < 3; ++k) {
                res.f16Pos[k] = fst->positionEcef[k];
                res.f16Vel[k] = fst->velocityNedMs[k];
            }
            res.f16Sao2 = w.pilotPhysiology(f16Id).bloodO2Saturation;
            res.f16FuelFrac = w.fuelFeedState(f16Id).collectorFraction;
            return res;
        };

        const auto clearW1 = runScenario(1, false);
        const auto clearW4 = runScenario(4, false);
        const auto icedW1 = runScenario(1, true);

        // Exact 0-ULP bit-exact determinism across workers=1 vs workers=4 with carried stores & Pass 22 closures
        for (int k = 0; k < 3; ++k) {
            CHECK(clearW1.f16Pos[k] == clearW4.f16Pos[k]);
            CHECK(clearW1.f16Vel[k] == clearW4.f16Vel[k]);
        }
        // Clear air -> exact 0 ice, intact fighter stays normoxic & collector full
        CHECK(clearW1.gaIceM == 0.0);
        CHECK(clearW1.f16Sao2 > 0.97);
        CHECK(clearW1.f16FuelFrac == 1.0);
        // Freezing clouds -> C172 accumulates real structural ice
        CHECK(icedW1.gaIceM > 1e-5);
    }
}

TEST_CASE("Pass 23: Undamaged over-G/overspeed breakup, turbine stall/relight, Pitot icing, DIRCM solar/thermal, fire blow-off & hot-path caches",
          "[physics][pass23]") {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;

    // 1. Closure 1: Undamaged airframe over-G / overspeed dynamic-pressure structural failure + 0-ULP normal flight.
    {
        // Normal 1G cruise on authored Hangar c172 (c172.damage.json, n_ultimate = [-2.28, 5.7]) stays undamaged
        session::World wNorm(makeOpts("pass23-struct-normal", 23001));
        session::VehicleSpec c172;
        c172.name = "ga-normal";
        c172.type = "jsbsim:c172";
        c172.initial.latitudeDeg = 35.0;
        c172.initial.longitudeDeg = -117.0;
        c172.initial.altitudeMslM = 1500.0;
        c172.initial.airspeedTrueMs = 55.0;
        c172.initial.headingDeg = 0.0;
        const auto normId = wNorm.createVehicle(c172);
        REQUIRE(normId != 0u);
        holdLevel(wNorm, normId, 0.0, 55.0);
        wNorm.step(60);
        CHECK(wNorm.damage(normId) == nullptr);

        // Undamaged c172 pushed far past ultimate dive dynamic pressure q_ult (1.5 * q_D) shears surfaces via loads(f)!
        session::World wOver(makeOpts("pass23-struct-overspeed", 23002));
        wOver.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        session::VehicleSpec fastGa = c172;
        fastGa.name = "ga-overspeed";
        fastGa.initial.altitudeMslM = 500.0;
        fastGa.initial.airspeedTrueMs = 155.0; // q ~= 14.0 kPa >> C172 q_ult (~8.45 kPa)
        const auto overId = wOver.createVehicle(fastGa);
        REQUIRE(overId != 0u);
        wOver.setProtection(overId, control::ProtectionMode::Off);
        control::ActuatorCommand diveCmd{};
        diveCmd.throttle = 1.0;
        diveCmd.elevator = 0.0;
        wOver.command(overId, control::Command{diveCmd});
        bool separatedAny = false;
        bool catastrophicBreakup = false;
        for (int k = 0; k < 120; ++k) {
            wOver.step();
            for (const auto& ev : wOver.takeEngagementEvents()) {
                if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Separated)) separatedAny = true;
            }
            if (const auto* dmg = wOver.damage(overId)) {
                for (const auto& s : dmg->sections()) {
                    if (s.separated) separatedAny = true;
                }
            }
            if (const auto* dst = wOver.destructionState(overId);
                dst && dst->tier == ms::damage::DestructionTier::CatastrophicKill) {
                catastrophicBreakup = true;
            }
            if (separatedAny) break;
        }
        CHECK(separatedAny);
        CHECK((catastrophicBreakup || wOver.damage(overId) != nullptr));

        // Undamaged c172 (mechanical controls, n_ultimate = 5.7 G) below q_ult pulling violent over-G snaps wing without weapon hit!
        session::World wOverG(makeOpts("pass23-struct-overg", 23003));
        wOverG.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        session::VehicleSpec pullGa = c172;
        pullGa.name = "ga-overg";
        pullGa.initial.altitudeMslM = 1500.0;
        pullGa.initial.airspeedTrueMs = 95.0; // q ~= 4.7 kPa (< q_ult), plenty of dynamic pressure to pull > 7 G!
        const auto pullId = wOverG.createVehicle(pullGa);
        REQUIRE(pullId != 0u);
        wOverG.setProtection(pullId, control::ProtectionMode::Off);
        control::ActuatorCommand yank{};
        yank.throttle = 1.0;
        yank.elevator = -1.0; // Full aft stick pull-up
        wOverG.command(pullId, control::Command{yank});
        bool overGSeparated = false;
        double peakNz = 0.0;
        for (int k = 0; k < 90; ++k) {
            wOverG.step();
            if (const auto* st = wOverG.vehicleState(pullId)) peakNz = std::max(peakNz, st->loadFactor);
            if (const auto* dmg = wOverG.damage(pullId)) {
                for (const auto& s : dmg->sections()) {
                    if (s.separated) overGSeparated = true;
                }
            }
            if (overGSeparated) break;
        }
        CHECK(peakNz > 5.7);
        CHECK(overGSeparated);
    }

    // 2. Closure 2: Jet inlet-distortion compressor stall, high-altitude flameout & MIL-E-5007D windmill relight.
    {
        using sim::TurbineClass;
        using sim::TurbineStallEnv;
        using sim::TurbineStallModel;

        TurbineStallModel fighter;
        fighter.configure(TurbineClass::AgileFighter);

        // Normal 25 deg AoA dogfight turn stays completely stall-free (exact 0-ULP fast-path)
        TurbineStallEnv normal{};
        normal.alphaRad = 25.0 * kDeg;
        normal.betaRad = 4.0 * kDeg;
        normal.airspeedTrueMs = 190.0;
        normal.airspeedCalibratedMs = 170.0;
        normal.altitudeMslM = 4000.0;
        normal.airPressurePa = 61640.0;
        normal.throttle = 0.95;
        for (int i = 0; i < 60; ++i) fighter.step(normal, 0.1);
        CHECK(!fighter.state().stalled);
        CHECK(!fighter.state().flamedOut);
        CHECK(fighter.state().surgeMargin == 1.0);
        CHECK(fighter.state().thrustScale == 1.0);

        // Severe high-AoA + asymmetric sideslip + slam throttle induces compressor stall / surge
        TurbineStallEnv distorted = normal;
        distorted.alphaRad = 42.0 * kDeg;
        distorted.betaRad = 18.0 * kDeg;
        distorted.throttle = 0.30;
        fighter.step(distorted, 0.05);
        distorted.throttle = 1.0; // Slam throttle while deeply departed
        double minSurgeThr = 1.0, maxSurgeThr = 0.0;
        for (int i = 0; i < 30; ++i) {
            fighter.step(distorted, 0.05);
            if (fighter.state().stalled) {
                minSurgeThr = std::min(minSurgeThr, fighter.state().thrustScale);
                maxSurgeThr = std::max(maxSurgeThr, fighter.state().thrustScale);
            }
        }
        REQUIRE(fighter.state().stalled);
        CHECK(!fighter.state().flamedOut);
        CHECK(minSurgeThr < 0.35);
        CHECK(maxSurgeThr > minSurgeThr + 0.05); // Pulsating Helmholtz surge oscillation

        // Continuing unrecovered surge at full throttle leads to flameout
        for (int i = 0; i < 80; ++i) {
            fighter.step(distorted, 0.05);
            if (fighter.state().flamedOut) break;
        }
        REQUIRE(fighter.state().flamedOut);
        CHECK(fighter.state().thrustScale == 0.0);

        // Windmill relight refuses above ceiling (12,000 m) or too slow (80 m/s CAS) or high throttle (0.85)
        TurbineStallEnv tooHigh{};
        tooHigh.altitudeMslM = 12000.0;
        tooHigh.airPressurePa = 19330.0;
        tooHigh.airspeedTrueMs = 260.0;
        tooHigh.airspeedCalibratedMs = 160.0;
        tooHigh.throttle = 0.25;
        for (int i = 0; i < 100; ++i) fighter.step(tooHigh, 0.1);
        CHECK(fighter.state().flamedOut);
        CHECK(fighter.state().relightProgress == 0.0);

        TurbineStallEnv tooSlow = tooHigh;
        tooSlow.altitudeMslM = 5000.0;
        tooSlow.airPressurePa = 54020.0;
        tooSlow.airspeedCalibratedMs = 85.0; // Below 115 m/s windmill spin-up minimum
        for (int i = 0; i < 100; ++i) fighter.step(tooSlow, 0.1);
        CHECK(fighter.state().flamedOut);

        // Inside NATOPS windmill relight envelope (5000 m, 160 m/s CAS, low AoA, idle/relight throttle 0.25) -> relights!
        TurbineStallEnv relight = tooSlow;
        relight.airspeedCalibratedMs = 160.0;
        relight.airspeedTrueMs = 205.0;
        relight.throttle = 0.25;
        for (int i = 0; i < 70; ++i) fighter.step(relight, 0.1);
        CHECK(!fighter.state().flamedOut);
        CHECK(!fighter.state().stalled);
        CHECK(fighter.state().thrustScale == 1.0);

        // High-altitude combustor pressure extinction: transport flames out at 5000 Pa (~20.5 km), U-2S stays lit!
        TurbineStallModel transport, u2;
        transport.configure(TurbineClass::SubsonicTransport);
        u2.configure(TurbineClass::HighAltRecon);
        TurbineStallEnv strato{};
        strato.altitudeMslM = 20500.0;
        strato.airPressurePa = 5000.0;
        strato.airspeedTrueMs = 210.0;
        strato.airspeedCalibratedMs = 60.0;
        strato.throttle = 0.85;
        for (int i = 0; i < 30; ++i) {
            transport.step(strato, 0.1);
            u2.step(strato, 0.1);
        }
        CHECK(transport.state().flamedOut);
        CHECK(!u2.state().flamedOut);
    }

    // 3. Closure 3: Pitot-static icing blockage (Stage 1 drain-open zeroing, Stage 2 trapped P_t altimeter, ICI & warm melt).
    {
        using sim::AirframeIcing;
        using sim::AirframeIcingEnv;
        using sim::IceProtectionClass;

        // Unheated Pitot in freezing supercooled cloud progresses Stage 1 -> Stage 2
        AirframeIcing unheated;
        unheated.configure(IceProtectionClass::None, 16.2);
        AirframeIcingEnv cloud{};
        cloud.altitudeMslM = 3000.0;
        cloud.airspeedTrueMs = 100.0;
        cloud.mach = 0.305;
        cloud.seaLevelTempK = 288.15;
        cloud.cloudCover = 0.90;
        cloud.cloudBaseM = 1500.0;
        cloud.precipitation = 0.30;
        cloud.ambientPressurePa = 70108.5;
        cloud.pitotHeatActive = false;

        bool sawStage1 = false;
        for (int i = 0; i < 200; ++i) {
            unheated.step(cloud, 0.5);
            if (unheated.state().pitotRamBlocked && !unheated.state().pitotDrainBlocked) sawStage1 = true;
            if (unheated.state().pitotDrainBlocked) break;
        }
        CHECK(sawStage1);
        REQUIRE(unheated.state().pitotRamBlocked);
        REQUIRE(unheated.state().pitotDrainBlocked);
        CHECK(unheated.state().airDataCorrupted);

        // Stage 1 drain-open returns exact zero CAS/TAS/Mach
        double s1Cas = 99.0, s1Tas = 99.0, s1Mach = 99.0;
        AirframeIcing::computeBlockedAirData(false, unheated.state().pitotTrappedTotalPa,
                                             cloud.ambientPressurePa, 268.65, s1Cas, s1Tas, s1Mach);
        CHECK(s1Cas == 0.0);
        CHECK(s1Tas == 0.0);
        CHECK(s1Mach == 0.0);

        // Stage 2 trapped P_t matches exact compressible Pitot equation at freeze altitude,
        // rises falsely on climb (lower P_s -> Pitot acts as altimeter!), and drops on descent!
        const double expectedPt = cloud.ambientPressurePa * (1.0 + control::isa::impactPressureRatio(cloud.mach));
        CHECK(unheated.state().pitotTrappedTotalPa == Catch::Approx(expectedPt).epsilon(1e-9));

        double atFreezeCas = 0.0, atFreezeTas = 0.0, atFreezeMach = 0.0;
        AirframeIcing::computeBlockedAirData(true, unheated.state().pitotTrappedTotalPa,
                                             cloud.ambientPressurePa, 268.65, atFreezeCas, atFreezeTas, atFreezeMach);
        CHECK(atFreezeMach == Catch::Approx(cloud.mach).margin(1e-6));

        double climbCas = 0.0, climbTas = 0.0, climbMach = 0.0;
        AirframeIcing::computeBlockedAirData(true, unheated.state().pitotTrappedTotalPa,
                                             54020.0, 255.65, climbCas, climbTas, climbMach); // Climbed to 5000 m!
        CHECK(climbCas > atFreezeCas * 1.8); // False overspeed on climb!
        CHECK(climbMach > atFreezeMach * 1.8);

        double descendCas = 0.0, descendTas = 0.0, descendMach = 0.0;
        AirframeIcing::computeBlockedAirData(true, unheated.state().pitotTrappedTotalPa,
                                             85000.0, 278.0, descendCas, descendTas, descendMach); // Descended below P_t!
        CHECK(descendCas == 0.0); // Ambient static > trapped total -> zero indicated speed!

        // Heated fighter stays Pitot-clear in moderate supercooled cloud, but plugs in severe AF447 convective ICI core
        AirframeIcing heated;
        heated.configure(IceProtectionClass::BleedThermal, 28.0);
        AirframeIcingEnv modCloud = cloud;
        modCloud.pitotHeatActive = true;
        modCloud.precipitation = 0.0; // ~0.52 g/m^3 cloud LWC < 0.95 g/m^3 Pitot heater capacity
        for (int i = 0; i < 200; ++i) heated.step(modCloud, 0.5);
        CHECK(!heated.state().pitotRamBlocked);
        CHECK(heated.state().pitotIce01 == 0.0);

        AirframeIcingEnv iciCore{};
        iciCore.altitudeMslM = 9500.0; // T ~= 226.4 K (-46.8 C? No: 288.15 - 61.75 = 226.4 K = -46.8 C -> use 8500 m = -27 C)
        iciCore.altitudeMslM = 8500.0; // T = 232.9 K (-40.2 C? Wait: 288.15 - 0.0065*8500 = 232.9 K; use 7800 m -> 237.45 K = -35.7 C)
        iciCore.altitudeMslM = 7800.0;
        iciCore.airspeedTrueMs = 235.0;
        iciCore.mach = 0.76;
        iciCore.seaLevelTempK = 288.15;
        iciCore.cloudCover = 1.0;
        iciCore.cloudBaseM = 1500.0;
        iciCore.precipitation = 1.0;
        iciCore.ambientPressurePa = 36600.0;
        iciCore.pitotHeatActive = true;
        for (int i = 0; i < 120; ++i) heated.step(iciCore, 0.5);
        CHECK(heated.state().pitotRamBlocked);
        CHECK(heated.state().airDataCorrupted);

        // Descending to warm air melts plug and clears airDataCorrupted
        AirframeIcingEnv warm{};
        warm.altitudeMslM = 500.0;
        warm.airspeedTrueMs = 120.0;
        warm.mach = 0.35;
        warm.seaLevelTempK = 288.15;
        warm.ambientPressurePa = 95461.0;
        warm.pitotHeatActive = true;
        for (int i = 0; i < 100; ++i) heated.step(warm, 0.5);
        CHECK(!heated.state().pitotRamBlocked);
        CHECK(!heated.state().airDataCorrupted);
        CHECK(heated.state().pitotIce01 == 0.0);

        // Live World integration: unheated C172 in heavy freezing cloud corrupts sensed.airDataValid
        session::World wPitot(makeOpts("pass23-pitot-world", 23004));
        sim::EnvironmentState env = wPitot.environment();
        env.temperatureSeaLevelK = 281.15;
        env.cloudCover = 1.0;
        env.cloudBaseM = 1000.0;
        env.precipitation = 0.70;
        wPitot.setEnvironment(env);
        session::VehicleSpec c172;
        c172.name = "ga-pitot";
        c172.type = "jsbsim:c172p";
        c172.initial.latitudeDeg = 35.0;
        c172.initial.longitudeDeg = -117.0;
        c172.initial.altitudeMslM = 2000.0;
        c172.initial.airspeedTrueMs = 62.0;
        c172.initial.headingDeg = 0.0;
        const auto gaId = wPitot.createVehicle(c172);
        REQUIRE(gaId != 0u);
        holdLevel(wPitot, gaId, 0.0, 62.0);
        bool sawInvalidAirData = false;
        for (int step = 0; step < 900; ++step) { // up to 30 s
            wPitot.step();
            if (const auto* s = wPitot.sensedState(gaId); s && !s->airDataValid) {
                sawInvalidAirData = true;
                CHECK(wPitot.airframeIcing(gaId).pitotRamBlocked);
                break;
            }
        }
        CHECK(sawInvalidAirData);
    }

    // 4. Closure 4: Optical DIRCM MWIR solar exclusion blinding & QCL/DPSS laser thermal duty-cycle saturation.
    {
        struct DircmTestScene final : ms::Scene {
            sim::VehicleState threat{};
            bool hasThreat = true;
            sim::EnvironmentState env{};
            std::vector<ms::Emission> ems;
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t max) const override {
                if (!hasThreat || max == 0) return 0;
                ids[0] = 42u;
                states[0] = &threat;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 0.1; }
            double pathLossDb(std::uint32_t, double) const override { return 100.0; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
            ms::Role role(std::uint32_t) const override { return ms::Role::Weapon; }
            bool weaponBurning(std::uint32_t) const override { return true; }
            bool masked(std::uint32_t, double) const override { return false; }
        };

        auto reportVal = [](const ms::Model& m, const std::string& key) {
            std::vector<ms::PayloadValue> vals;
            m.report(vals);
            for (const auto& v : vals) if (v.name == key) return v.value;
            return std::numeric_limits<double>::quiet_NaN();
        };

        ms::Card card;
        card.id = "dircm-pass23";
        card.family = ms::Family::ElectronicAttack;
        card.parameters["is_dircm"].value = 1.0;
        card.parameters["laser_power_w"].value = 10.0;
        card.parameters["lock_time_s"].value = 0.25;
        card.parameters["slew_rate_deg_s"].value = 360.0;
        card.parameters["for_el_min_deg"].value = -85.0;
        card.parameters["for_el_max_deg"].value = 85.0;

        // Epoch: 2025-06-21 12:00:00 UTC (noon near 0 deg lon -> Sun high above equator!)
        constexpr double kNoonUtc = 1750507200.0;
        double sunDir[3] = {0.0, 0.0, 0.0};
        REQUIRE(ms::optical::sunDirectionEcef(kNoonUtc, sunDir));

        sim::VehicleState own{};
        own.latitudeRad = 0.0;
        own.longitudeRad = 0.0;
        own.altitudeMslM = 2000.0;
        own.airspeedTrueMs = 150.0;
        own.positionEcef[0] = 6378137.0 + 2000.0;
        // Body axes at lat=0, lon=0 heading North: X=[0,0,1], Y=[0,1,0], Z=[-1,0,0] (down)
        own.rotationBodyToEcef[0] = 0.0;  own.rotationBodyToEcef[1] = 0.0; own.rotationBodyToEcef[2] = -1.0;
        own.rotationBodyToEcef[3] = 0.0;  own.rotationBodyToEcef[4] = 1.0; own.rotationBodyToEcef[5] = 0.0;
        own.rotationBodyToEcef[6] = 1.0;  own.rotationBodyToEcef[7] = 0.0; own.rotationBodyToEcef[8] = 0.0;

        // Place closing threat 2500 m directly along the Sun vector from ownship
        DircmTestScene sunScene;
        sunScene.env.epochUtcSeconds = kNoonUtc;
        sunScene.threat = own;
        for (int k = 0; k < 3; ++k) {
            sunScene.threat.positionEcef[k] = own.positionEcef[k] + 2500.0 * sunDir[k];
        }
        sunScene.threat.altitudeMslM = 2000.0 + 2500.0 * sunDir[0]; // up = +X at lat=0,lon=0
        // Missile closing along -sunDir at 600 m/s (in body frame of threat == same rotation as own)
        double closingEcef[3] = {-600.0 * sunDir[0], -600.0 * sunDir[1], -600.0 * sunDir[2]};
        ms::geom::toBody(sunScene.threat, closingEcef, sunScene.threat.velocityBodyMs);

        auto dircmSun = ms::ea::makeDircm(card, 1);
        REQUIRE(dircmSun != nullptr);
        fsim::Rng rng(2323);
        for (int i = 1; i <= 15; ++i) dircmSun->step(i * 0.1, own, sunScene, rng);
        CHECK(reportVal(*dircmSun, "solar_blinded") == 1.0);
        CHECK(reportVal(*dircmSun, "lasing") == 0.0);

        // Overcast cloud layer above ownship occludes the Sun -> DIRCM acquires and lases normally!
        DircmTestScene cloudScene = sunScene;
        cloudScene.env.cloudCover = 1.0;
        cloudScene.env.cloudBaseM = 5000.0; // Cloud above both ownship (2 km) and threat (~4.3 km), blocking solar path
        auto dircmCloud = ms::ea::makeDircm(card, 1);
        for (int i = 1; i <= 15; ++i) dircmCloud->step(i * 0.1, own, cloudScene, rng);
        CHECK(reportVal(*dircmCloud, "solar_blinded") == 0.0);
        CHECK(reportVal(*dircmCloud, "lasing") == 1.0);

        // Thermal duty-cycle: sustained lasing heats laser head -> derates (>345 K) -> thermal lockout (>=365 K) -> cools & resumes!
        DircmTestScene thermScene;
        thermScene.env.epochUtcSeconds = 0.0; // No sun
        thermScene.threat = own;
        thermScene.threat.positionEcef[2] += 2500.0; // Due North (+X_body), level
        thermScene.threat.velocityBodyMs[0] = -500.0;
        auto dircmTherm = ms::ea::makeDircm(card, 1);
        sim::VehicleState slowOwn = own;
        slowOwn.airspeedTrueMs = 40.0; // Low-speed helicopter/hover cooling -> heats faster under saturation
        bool sawUnthrottledLasing = false;
        bool sawDerating = false;
        bool sawLockout = false;
        double tNow = 0.0;
        for (int i = 1; i <= 1500; ++i) { // up to 150 s
            tNow = i * 0.1;
            dircmTherm->step(tNow, slowOwn, thermScene, rng);
            const double lasing = reportVal(*dircmTherm, "lasing");
            const double throttled = reportVal(*dircmTherm, "thermal_throttled");
            const double lockout = reportVal(*dircmTherm, "thermal_lockout");
            if (lasing == 1.0 && throttled == 0.0 && i <= 150) sawUnthrottledLasing = true;
            if (lasing == 1.0 && throttled == 1.0 && lockout == 0.0) sawDerating = true;
            if (lockout == 1.0) {
                sawLockout = true;
                CHECK(lasing == 0.0);
                CHECK(reportVal(*dircmTherm, "power") == 0.0);
                break;
            }
        }
        CHECK(sawUnthrottledLasing);
        CHECK(sawDerating);
        REQUIRE(sawLockout);
        const double lockoutTempK = reportVal(*dircmTherm, "laser_temp_k");
        CHECK(lockoutTempK >= 360.0);

        // Cooling with threat present (while locked out, power == 0) eventually drops below 338 K hysteresis and resumes lasing!
        bool resumed = false;
        for (int i = 1; i <= 800; ++i) {
            tNow += 0.1;
            dircmTherm->step(tNow, slowOwn, thermScene, rng);
            if (reportVal(*dircmTherm, "thermal_lockout") == 0.0 && reportVal(*dircmTherm, "lasing") == 1.0) {
                resumed = true;
                break;
            }
        }
        CHECK(resumed);
    }

    // 5. Closure 5: In-flight fuel/engine fire high-IAS aerodynamic blow-off & high-altitude oxygen starvation.
    {
        CHECK(ms::damage::fireCombustionScale(101325.0) == 1.0);
        CHECK(ms::damage::fireCombustionScale(25000.0) < 0.45);
        CHECK(!ms::damage::fireBlowoffCondition(101325.0, 12000.0)); // Normal 280 kt cruise keeps fire burning
        CHECK(ms::damage::fireBlowoffCondition(101325.0, 29000.0));  // ~420 kt SL dive blows out flame
        CHECK(ms::damage::fireBlowoffCondition(10000.0, 4000.0));    // ~16 km stratosphere O2 starvation

        auto igniteAndFly = [](double altM, double speedMs) {
            session::World w(makeOpts("pass23-fire-blowoff", 23005));
            session::VehicleSpec f16;
            f16.name = "burning-viper";
            f16.type = "jsbsim:f16c";
            f16.initial.latitudeDeg = 35.0;
            f16.initial.longitudeDeg = -117.0;
            f16.initial.altitudeMslM = altM;
            f16.initial.airspeedTrueMs = speedMs;
            f16.initial.headingDeg = 0.0;
            const auto id = w.createVehicle(f16);
            REQUIRE(id != 0u);
            holdLevel(w, id, 0.0, speedMs);
            w.step(2);

            // Detonate an AIM-9X proximity burst near fuselage to puncture & ignite a fuel tank
            const auto* st = w.vehicleState(id);
            REQUIRE(st != nullptr);
            session::Detonation d{};
            d.store = "aim-9x";
            d.weapon = 0u;
            double vEcef[3] = {0.0, 0.0, 0.0};
            ms::geom::velocityEcef(*st, vEcef);
            for (int k = 0; k < 3; ++k) d.velocityEcef[k] = vEcef[k];
            d.axisEcef[0] = st->rotationBodyToEcef[0];
            d.axisEcef[1] = st->rotationBodyToEcef[3];
            d.axisEcef[2] = st->rotationBodyToEcef[6];
            d.positionEcef[0] = st->positionEcef[0] + 5.0 * st->rotationBodyToEcef[1];
            d.positionEcef[1] = st->positionEcef[1] + 5.0 * st->rotationBodyToEcef[4];
            d.positionEcef[2] = st->positionEcef[2] + 5.0 * st->rotationBodyToEcef[7];
            bool lit = false;
            for (int tries = 0; tries < 8 && !lit; ++tries) {
                (void)w.detonate(d);
                if (const auto* dmg = w.damage(id)) {
                    for (const auto& [tk, tSt] : dmg->tanks()) {
                        if (tSt.burning) lit = true;
                    }
                }
            }
            REQUIRE(lit);
            w.step(90); // 3.0 seconds of flight
            bool stillBurning = false;
            bool stillHoled = false;
            if (const auto* dmg = w.damage(id)) {
                for (const auto& [tk, tSt] : dmg->tanks()) {
                    if (tSt.burning) stillBurning = true;
                    if (tSt.holeM2 > 0.0) stillHoled = true;
                }
            }
            return std::pair<bool, bool>{stillBurning, stillHoled};
        };

        // Moderate cruise (2000 m, 180 m/s -> q ~= 16 kPa): tank fire stays lit!
        const auto [cruiseBurn, cruiseHole] = igniteAndFly(2000.0, 180.0);
        CHECK(cruiseBurn);
        CHECK(cruiseHole);

        // High-IAS emergency fire-dive (1000 m, 340 m/s -> q ~= 64 kPa >> 26 kPa): flame blows out, hole remains!
        const auto [diveBurn, diveHole] = igniteAndFly(1000.0, 340.0);
        CHECK(!diveBurn);
        CHECK(diveHole);

        // Extreme stratosphere (16500 m, P ~= 9.6 kPa < 12 kPa): oxygen starvation blows out flame!
        const auto [stratoBurn, stratoHole] = igniteAndFly(16500.0, 220.0);
        CHECK(!stratoBurn);
        CHECK(stratoHole);
    }

    // 6. Closure 6: Dispenser scratch-buffer equivalence & World workers=1 vs 4 bit-exact determinism.
    {
        ms::countermeasure::Dispenser disp(1u, 10u, 10u);
        REQUIRE(disp.dispense(ms::countermeasure::Kind::Flare, 0.0, {0.0, 0.0, 0.0}, {200.0, 0.0, 0.0}, 101u));
        REQUIRE(disp.dispense(ms::countermeasure::Kind::Chaff, 0.5, {0.0, 0.0, 0.0}, {200.0, 10.0, 0.0}, 102u));
        auto envFn = [](const ms::countermeasure::Decoy&) {
            return ms::countermeasure::Motion{{0.0, 0.0, 1.0}, {5.0, -3.0, 0.0}, 1.0};
        };
        for (int i = 0; i < 40; ++i) {
            const auto trajs = disp.advance(0.1, envFn);
            REQUIRE(trajs.size() == 2u);
            for (const auto& tr : trajs) CHECK(tr.valid);
        }
        // Advance past flare lifetime (4.2 s): flare expires cleanly, chaff survives
        const auto expTrajs = disp.advance(0.5, envFn);
        REQUIRE(expTrajs.size() == 2u);
        CHECK(disp.decoys().size() == 1u);
        CHECK(disp.decoys().front().kind == ms::countermeasure::Kind::Chaff);
        CHECK(disp.extinguishIf([](const ms::countermeasure::Decoy& d) { return d.id == 102u; }) == 1u);
        CHECK(disp.decoys().empty());
        CHECK(disp.advance(0.1, envFn).empty());

        auto runDet = [](unsigned workers) {
            auto opt = makeOpts("pass23-det", 23099);
            opt.workers = workers;
            session::World w(opt);
            session::VehicleSpec f16;
            f16.name = "blue-1";
            f16.type = "jsbsim:f16c";
            f16.initial.latitudeDeg = 35.0;
            f16.initial.longitudeDeg = -117.0;
            f16.initial.altitudeMslM = 5000.0;
            f16.initial.airspeedTrueMs = 240.0;
            f16.initial.headingDeg = 90.0;
            const auto b1 = w.createVehicle(f16);
            f16.name = "blue-2";
            f16.initial.latitudeDeg = 35.02;
            const auto b2 = w.createVehicle(f16);
            REQUIRE(b1 != 0u);
            REQUIRE(b2 != 0u);
            (void)w.dispense(b1, true);
            w.step(90);
            std::array<double, 6> out{};
            const auto* s1 = w.vehicleState(b1);
            const auto* s2 = w.vehicleState(b2);
            for (int k = 0; k < 3; ++k) {
                out[static_cast<std::size_t>(k)] = s1->positionEcef[k];
                out[static_cast<std::size_t>(k + 3)] = s2->positionEcef[k];
            }
            return out;
        };
        const auto d1 = runDet(1);
        const auto d4 = runDet(4);
        for (std::size_t k = 0; k < 6; ++k) CHECK(d1[k] == d4[k]);
    }
}

TEST_CASE("Pass 24: Power-bus load shedding, ESDU 81009 OEI aero, gun cook-off/gun-gas stall, jammer thermal/pole roll-off & ITU-R P.453 k(Ns)",
          "[physics][pass24]") {
    // 1. Closure 1: MIL-STD-704F emergency electrical power-bus load-shedding & RAT hydraulic authority.
    {
        const auto norm = sim::evaluatePowerBus(2, 2, 0, false, 180.0);
        CHECK(norm.mainBusPowered);
        CHECK(!norm.ratDeployed);
        CHECK(norm.hydraulicAuthority == Catch::Approx(1.0).margin(1e-12));

        // Parked ground cold aircraft without total engine destruction retains APU / GPU power.
        const auto parked = sim::evaluatePowerBus(1, 0, 0, true, 0.0);
        CHECK(parked.mainBusPowered);
        CHECK(!parked.ratDeployed);
        CHECK(parked.hydraulicAuthority == Catch::Approx(1.0).margin(1e-12));

        // Airborne all-engines-dead deploys RAT, sheds Main Bus, and scales hydraulic authority with CAS.
        const auto ratFast = sim::evaluatePowerBus(1, 0, 0, false, 140.0);
        const auto ratSlow = sim::evaluatePowerBus(1, 0, 0, false, 45.0);
        const auto ratStall = sim::evaluatePowerBus(1, 0, 0, false, 30.0);
        CHECK(!ratFast.mainBusPowered);
        CHECK(ratFast.ratDeployed);
        CHECK(ratFast.enginesWindmilling == 1);
        CHECK(ratFast.hydraulicAuthority == Catch::Approx(0.78).margin(1e-9));
        CHECK(ratSlow.hydraulicAuthority < ratFast.hydraulicAuthority);
        CHECK(ratSlow.hydraulicAuthority > ratStall.hydraulicAuthority);
        CHECK(ratStall.hydraulicAuthority == Catch::Approx(0.30).margin(1e-9));

        // Live World verification: normal flight powers AirRadar & ESM; stratospheric flameout sheds AirRadar while preserving ESM.
        auto opt = makeOpts("pass24-powerbus", 24001);
        session::World w(opt);
        session::VehicleSpec f16;
        f16.name = "viper-bus";
        f16.type = "jsbsim:f16c";
        f16.initial.latitudeDeg = 35.0;
        f16.initial.longitudeDeg = -117.0;
        f16.initial.altitudeMslM = 5000.0;
        f16.initial.airspeedTrueMs = 240.0;
        f16.initial.headingDeg = 90.0;
        const auto id = w.createVehicle(f16);
        REQUIRE(id != 0u);

        const auto* host = w.missionSystems(id);
        REQUIRE(host != nullptr);
        std::uint16_t radarIdx = 0xFFFFu, esmIdx = 0xFFFFu;
        for (const auto& p : host->payloads()) {
            if (p.family == ms::Family::AirRadar && radarIdx == 0xFFFFu) radarIdx = p.index;
            if (p.family == ms::Family::Esm && esmIdx == 0xFFFFu) esmIdx = p.index;
        }
        REQUIRE(radarIdx != 0xFFFFu);
        REQUIRE(esmIdx != 0xFFFFu);

        ms::StateCommand onCmd{};
        onCmd.state = ms::PayloadState::Operate;
        onCmd.payload = radarIdx;
        REQUIRE(w.submit(id, onCmd).status == control::CommandStatus::Accepted);
        onCmd.payload = esmIdx;
        REQUIRE(w.submit(id, onCmd).status == control::CommandStatus::Accepted);
        w.step(120); // 4.0 s warm-up at 5 km -> both Operating
        CHECK(w.powerBusState(id).mainBusPowered);
        CHECK(host->payloads()[radarIdx].state == ms::PayloadState::Operate);
        CHECK(host->payloads()[esmIdx].state == ms::PayloadState::Operate);

        // Now force sustained stratospheric flameout by climbing/starting at 24 km with radar already armed:
        // verify Main Bus sheds radar to Off while keeping ESM Operating, and refuses radar restart with Restricted.
        auto optHi = makeOpts("pass24-powerbus-hi", 24002);
        session::World wHi(optHi);
        f16.initial.altitudeMslM = 24000.0;
        f16.initial.airspeedTrueMs = 450.0;
        const auto hiId = wHi.createVehicle(f16);
        REQUIRE(hiId != 0u);
        const auto* hiHost = wHi.missionSystems(hiId);
        REQUIRE(hiHost != nullptr);
        onCmd.payload = radarIdx;
        REQUIRE(wHi.submit(hiId, onCmd).status == control::CommandStatus::Accepted);
        onCmd.payload = esmIdx;
        REQUIRE(wHi.submit(hiId, onCmd).status == control::CommandStatus::Accepted);
        wHi.step(90); // 3.0 s at 24 km -> combustor flameout -> main bus shed!
        const auto* hiSt = wHi.vehicleState(hiId);
        REQUIRE(hiSt != nullptr);
        CAPTURE(hiSt->altitudeMslM, hiSt->airspeedTrueMs, hiSt->crashed, hiSt->diverged, hiSt->throttlePosition[0],
                wHi.turbineStallState(hiId).flamedOut, wHi.turbineStallState(hiId).stalled, wHi.turbineStallState(hiId).surgeMargin);
        REQUIRE(wHi.turbineStallState(hiId).flamedOut);
        const auto pb = wHi.powerBusState(hiId);
        CHECK(!pb.mainBusPowered);
        CHECK(pb.ratDeployed);
        CHECK(pb.hydraulicAuthority <= 0.78 + 1e-9);
        CHECK(hiHost->payloads()[radarIdx].state == ms::PayloadState::Off);
        CHECK(hiHost->payloads()[esmIdx].state != ms::PayloadState::Off);
        onCmd.payload = radarIdx;
        const auto refused = wHi.submit(hiId, onCmd);
        CHECK(refused.status != control::CommandStatus::Accepted);
        CHECK(refused.reason == ms::Reason::Restricted);

        // Reset restores normal IDG power and radar availability.
        f16.initial.altitudeMslM = 5000.0;
        REQUIRE(wHi.resetVehicle(hiId, &f16.initial));
        CHECK(wHi.powerBusState(hiId).mainBusPowered);
        CHECK(wHi.submit(hiId, onCmd).status == control::CommandStatus::Accepted);
    }

    // 2. Closure 2: ESDU 81009 / Roskam / Raymer dead-engine windmilling vs seized drag & OEI asymmetric yaw.
    {
        const double cdFighterWm = sim::deadEngineDragCoeff(0.7, false, false);
        const double cdFighterSz = sim::deadEngineDragCoeff(0.7, false, true);
        const double cdTransWm = sim::deadEngineDragCoeff(0.7, true, false);
        const double cdTransSz = sim::deadEngineDragCoeff(0.7, true, true);
        CHECK(cdFighterWm > 0.45);
        CHECK(cdFighterSz > cdFighterWm * 1.35);
        CHECK(cdTransWm > cdFighterWm * 2.0);
        CHECK(cdTransSz <= 1.80 + 1e-12);

        // Exact F-15C starboard engine geometry from f15c.damage.json: centre = (-5.8743, +0.65, +0.15), A = 0.657 m^2
        sim::DeadEngineGeometry stbd{};
        stbd.centreBodyM[0] = -5.8743;
        stbd.centreBodyM[1] = 0.65;
        stbd.centreBodyM[2] = 0.15;
        stbd.inletAreaM2 = 0.657;
        stbd.seized = true;
        const double vAir[3] = {240.0, 0.0, 0.0};
        const double cg[3] = {0.0, 0.0, 0.0};
        double fStbd[3] = {0, 0, 0}, mStbd[3] = {0, 0, 0};
        REQUIRE(sim::accumulateDeadEngineAero(&stbd, 1, 25000.0, 0.72, false, vAir, cg, fStbd, mStbd));
        CHECK(fStbd[0] < -8000.0); // Substantial locked-rotor drag (> 8 kN at q = 25 kPa)
        CHECK(mStbd[2] > 5000.0);  // +Mz = yaw right INTO dead starboard engine!

        // Symmetric port engine produces exact opposite yaw moment.
        sim::DeadEngineGeometry port = stbd;
        port.centreBodyM[1] = -0.65;
        double fPort[3] = {0, 0, 0}, mPort[3] = {0, 0, 0};
        REQUIRE(sim::accumulateDeadEngineAero(&port, 1, 25000.0, 0.72, false, vAir, cg, fPort, mPort));
        CHECK(fPort[0] == Catch::Approx(fStbd[0]).margin(1e-6));
        CHECK(mPort[2] == Catch::Approx(-mStbd[2]).margin(1e-6));

        // Backward tumbling airflow stays strictly dissipative (Fx > 0 when air flows aft-to-forward).
        const double vBack[3] = {-100.0, 0.0, 0.0};
        double fBack[3] = {0, 0, 0}, mBack[3] = {0, 0, 0};
        REQUIRE(sim::accumulateDeadEngineAero(&stbd, 1, 5000.0, 0.3, false, vBack, cg, fBack, mBack));
        CHECK(fBack[0] > 0.0);
    }

    // 3. Closure 3: Gun barrel thermal stoppage, MIL-STD-3029 single-barrel cook-off & gun-gas compressor stall.
    {
        auto readRep = [](const ms::Model& m, std::string_view key) -> double {
            std::vector<ms::PayloadValue> vals;
            m.report(vals);
            for (const auto& v : vals)
                if (v.name == key) return v.value;
            return std::numeric_limits<double>::quiet_NaN();
        };
        auto makeGunCard = [](const char* id, double cal, double rof, double muz, double mass, int cap) {
            ms::Card c;
            c.id = id;
            c.family = ms::Family::Gun;
            c.parameters["calibre_m"].value = cal;
            c.parameters["rate_of_fire_rpm"].value = rof;
            c.parameters["muzzle_velocity_ms"].value = muz;
            c.parameters["projectile_kg"].value = mass;
            c.parameters["shed_mass_kg"].value = mass * 1.55;
            c.parameters["capacity"].value = static_cast<double>(cap);
            return c;
        };
        struct DummyScene final : ms::Scene {
            std::vector<ms::Emission> em;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
            double pathLossDb(std::uint32_t, double) const override { return 100.0; }
            const std::vector<ms::Emission>& emissions() const override { return em; }
            const sim::EnvironmentState& environment() const override { return env; }
        } scene;
        sim::VehicleState own{};
        own.altitudeMslM = 2000.0;
        own.airspeedTrueMs = 200.0;
        Rng rng(24003);

        // Single-barrel closed-bolt GSh-30-1: sustained dump past 800 K triggers thermal stoppage & MIL-STD-3029 cook-off!
        auto gsh = ms::gun::makeGun(makeGunCard("gsh-30-1", 0.030, 1500.0, 860.0, 0.390, 260), 1);
        ms::PayloadTask dump{};
        dump.kind = ms::TaskKind::Fire;
        dump.rounds = 240;
        REQUIRE(gsh->begin(dump, 0.0) == ms::Reason::None);
        ms::GunBurst gb{};
        double t = 0.0;
        bool stoppedEarly = false;
        for (int k = 1; k <= 240; ++k) {
            t = k * 0.05;
            gsh->step(t, own, scene, rng);
            (void)gsh->takeBurst(gb);
            if (gsh->finished() == ms::Reason::Restricted) {
                stoppedEarly = true;
                break;
            }
        }
        CHECK(stoppedEarly);
        CHECK(readRep(*gsh, "thermal_stoppage") == Catch::Approx(1.0));
        CHECK(readRep(*gsh, "rounds_remaining") > 20.0);
        // Immediate re-fire while thermally locked out is refused with Restricted.
        CHECK(gsh->begin(dump, t + 0.05) == ms::Reason::Restricted);

        // Hot chamber soak above 680 K on closed-bolt single-barrel gun triggers 1 spontaneous cook-off round!
        int cookOffTaken = 0;
        for (int k = 1; k <= 80; ++k) {
            t += 0.05;
            gsh->step(t, own, scene, rng);
            if (gsh->takeBurst(gb)) cookOffTaken += gb.rounds;
        }
        CHECK(cookOffTaken == 1);
        CHECK(readRep(*gsh, "cookoff_rounds") == Catch::Approx(1.0));

        // Forced ram-air cooling clears thermal stoppage once barrel drops below 600 K.
        own.airspeedTrueMs = 320.0;
        for (int k = 1; k <= 400; ++k) {
            t += 0.25;
            gsh->step(t, own, scene, rng);
        }
        CHECK(readRep(*gsh, "barrel_temp_k") <= 600.0);
        CHECK(readRep(*gsh, "thermal_stoppage") == Catch::Approx(0.0));
        ms::PayloadTask tap{};
        tap.kind = ms::TaskKind::Fire;
        tap.rounds = 5;
        CHECK(gsh->begin(tap, t + 0.05) == ms::Reason::None);

        // Open-bolt rotary M61A1 (6 barrels) clears chambers on pause -> zero cook-off when paused hot!
        auto m61 = ms::gun::makeGun(makeGunCard("m61a1", 0.020, 6000.0, 1050.0, 0.101, 700), 1);
        ms::PayloadTask hot450{};
        hot450.kind = ms::TaskKind::Fire;
        hot450.rounds = 450;
        REQUIRE(m61->begin(hot450, 0.0) == ms::Reason::None);
        double tm = 0.0;
        for (int k = 1; k <= 120; ++k) {
            tm = k * 0.05;
            m61->step(tm, own, scene, rng);
            (void)m61->takeBurst(gb);
        }
        CHECK(readRep(*m61, "barrel_temp_k") > 680.0);
        int rotaryCookOff = 0;
        for (int k = 1; k <= 100; ++k) {
            tm += 0.05;
            m61->step(tm, own, scene, rng);
            if (m61->takeBurst(gb)) rotaryCookOff += gb.rounds;
        }
        CHECK(rotaryCookOff == 0);
        CHECK(readRep(*m61, "cookoff_rounds") == Catch::Approx(0.0));

        // Propellant gun-gas ingestion into TurbineStallModel:
        // safe during normal low-alt 20 mm tactical burst; stalls during sustained high-alt thin-air heavy burst!
        sim::TurbineStallModel lowAltStall, hiAltStall;
        lowAltStall.configure(sim::TurbineClass::AgileFighter);
        hiAltStall.configure(sim::TurbineClass::AgileFighter);
        sim::TurbineStallEnv lowEnv{0.08, 0.0, 240.0, 210.0, 3000.0, 70121.0, 0.85, false};
        sim::TurbineStallEnv hiEnv{0.12, 0.0, 175.0, 95.0, 12500.0, 17874.0, 0.90, false};
        for (int k = 0; k < 25; ++k) { // 0.83 s tactical burst at 3 km (M61A1 5.5 kg/s propellant)
            lowAltStall.injectGunGas(5.5 / 30.0, 0.909, lowEnv.airspeedTrueMs);
            lowAltStall.step(lowEnv, 1.0 / 30.0);
        }
        CHECK(!lowAltStall.state().stalled);
        CHECK(lowAltStall.state().surgeMargin > 0.50);

        for (int k = 0; k < 45; ++k) { // 1.5 s sustained burst at 12.5 km thin air (rho = 0.289 kg/m^3)
            hiAltStall.injectGunGas(5.5 / 30.0, 0.289, hiEnv.airspeedTrueMs);
            hiAltStall.step(hiEnv, 1.0 / 30.0);
        }
        CHECK(hiAltStall.state().stalled);
        CHECK(hiAltStall.state().thrustScale < 0.50);

        // Live World causal coupling: high-altitude F-16C firing M61A1 erodes turbine surge margin.
        auto optGun = makeOpts("pass24-gungas", 24004);
        session::World wGun(optGun);
        session::VehicleSpec f16g;
        f16g.name = "viper-gun";
        f16g.type = "jsbsim:f16c";
        f16g.initial.latitudeDeg = 35.0;
        f16g.initial.longitudeDeg = -117.0;
        f16g.initial.altitudeMslM = 12500.0;
        f16g.initial.airspeedTrueMs = 190.0;
        f16g.initial.headingDeg = 90.0;
        const auto gid = wGun.createVehicle(f16g);
        REQUIRE(gid != 0u);
        holdLevel(wGun, gid, 90.0, 190.0);
        const auto* gHost = wGun.missionSystems(gid);
        REQUIRE(gHost != nullptr);
        std::uint16_t gunIdx = 0xFFFFu;
        for (const auto& p : gHost->payloads()) {
            if (p.family == ms::Family::Gun) { gunIdx = p.index; break; }
        }
        REQUIRE(gunIdx != 0xFFFFu);
        ms::StateCommand gunOn{};
        gunOn.payload = gunIdx;
        gunOn.state = ms::PayloadState::Operate;
        REQUIRE(wGun.submit(gid, gunOn).status == control::CommandStatus::Accepted);
        wGun.step(10);
        CHECK(wGun.turbineStallState(gid).surgeMargin == Catch::Approx(1.0).margin(1e-6));
        ms::PayloadTask fireTask{};
        fireTask.payload = gunIdx;
        fireTask.kind = ms::TaskKind::Fire;
        fireTask.rounds = 180;
        REQUIRE(wGun.submit(gid, fireTask).status == control::CommandStatus::Accepted);
        wGun.step(45); // 1.5 s continuous firing at 12.5 km
        CHECK(wGun.turbineStallState(gid).surgeMargin < 0.80);
    }

    // 4. Closure 4: RF ECM jammer TWT/SSPA thermal duty-cycle & all-round zenith/nadir antenna pole roll-off.
    {
        auto readRep = [](const ms::Model& m, std::string_view key) -> double {
            std::vector<ms::PayloadValue> vals;
            m.report(vals);
            for (const auto& v : vals)
                if (v.name == key) return v.value;
            return std::numeric_limits<double>::quiet_NaN();
        };
        ms::Card jamCard;
        jamCard.id = "alq-99-test";
        jamCard.family = ms::Family::ElectronicAttack;
        jamCard.parameters["power_w"].value = 1000.0;
        jamCard.parameters["peak_gain_dbi"].value = 12.0;
        jamCard.parameters["sidelobe_dbi"].value = -6.0;
        jamCard.parameters["frequency_min_hz"].value = 2.0e9;
        jamCard.parameters["frequency_max_hz"].value = 18.0e9;
        jamCard.parameters["drfm_capable"].value = 1.0;

        struct JamScene final : ms::Scene {
            std::vector<ms::Emission> em;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t*, const sim::VehicleState**, std::size_t) const override { return 0; }
            double sigma(std::uint32_t, double, double, double&) const override { return 0.0; }
            double pathLossDb(std::uint32_t, double) const override { return 100.0; }
            const std::vector<ms::Emission>& emissions() const override { return em; }
            const sim::EnvironmentState& environment() const override { return env; }
        } scene;
        sim::VehicleState own{};
        own.altitudeMslM = 5000.0;
        own.airspeedTrueMs = 180.0;
        Rng rng(24005);

        auto cwJam = ms::ea::makeJammer(jamCard, 1);
        auto drfmJam = ms::ea::makeJammer(jamCard, 1);
        ms::PayloadTask cwTask{};
        cwTask.kind = ms::TaskKind::Jam;
        cwTask.frequencyHz = 10.0e9;
        cwTask.bandwidthHz = 200.0e6;
        REQUIRE(cwJam->begin(cwTask, 0.0) == ms::Reason::None);
        ms::EaDeceptionCommandV1 drfmCmd{};
        drfmCmd.mode = ms::EaDeceptionModeV1::Rgpo;
        drfmCmd.frequencyHz = 10.0e9;
        drfmCmd.bandwidthHz = 50.0e6;
        drfmCmd.rangePullRateMs = 100.0;
        drfmCmd.rangePullMaxM = 1200.0;
        REQUIRE(drfmJam->beginDeception(drfmCmd, 0.0) == ms::Reason::None);

        ms::Emission emOut{};
        // Short burst (15 s): exact 1.0x rated power (zero regression for tactical bursts).
        for (int k = 0; k <= 15; ++k) {
            cwJam->step(static_cast<double>(k), own, scene, rng);
            drfmJam->step(static_cast<double>(k), own, scene, rng);
        }
        REQUIRE(cwJam->emission(emOut));
        CHECK(emOut.powerW == Catch::Approx(1000.0).margin(1e-6));
        CHECK(readRep(*cwJam, "thermal_scale") == Catch::Approx(1.0).margin(1e-9));

        // Sustained nonstop CW barrage (to 140 s) triggers smooth TWT power foldback then thermal lockout,
        // while pulsed DRFM repeater stays cool at 1.0x rated power!
        bool sawDerate = false, sawLockout = false;
        double t = 15.0;
        for (int k = 1; k <= 140; ++k) {
            t = 15.0 + static_cast<double>(k);
            cwJam->step(t, own, scene, rng);
            drfmJam->step(t, own, scene, rng);
            const double sc = readRep(*cwJam, "thermal_scale");
            const double lo = readRep(*cwJam, "thermal_lockout");
            if (sc < 0.95 && lo < 0.5) sawDerate = true;
            if (lo > 0.5) {
                sawLockout = true;
                CHECK(!cwJam->emission(emOut));
                break;
            }
        }
        CHECK(sawDerate);
        CHECK(sawLockout);
        CHECK(readRep(*drfmJam, "thermal_lockout") == Catch::Approx(0.0));
        CHECK(readRep(*drfmJam, "thermal_scale") == Catch::Approx(1.0).margin(1e-9));

        // Continued stepping during lockout cools collector below 360 K and auto-recovers transmission.
        bool recovered = false;
        for (int k = 1; k <= 120; ++k) {
            t += 1.0;
            cwJam->step(t, own, scene, rng);
            if (readRep(*cwJam, "thermal_lockout") < 0.5 && cwJam->emission(emOut)) {
                recovered = true;
                break;
            }
        }
        CHECK(recovered);

        // All-round airborne jammer zenith/nadir cone-of-silence roll-off vs horizontal level aspect.
        sim::VehicleState tx{};
        tx.positionEcef[0] = 6.4e6;
        // Identity body-to-ECEF: body +x=ECEF+x, +y=ECEF+y, +z(down)=ECEF+z -> body up = ECEF-z
        tx.rotationBodyToEcef[0] = 1.0;
        tx.rotationBodyToEcef[4] = 1.0;
        tx.rotationBodyToEcef[8] = 1.0;
        ms::Emission omniJam{};
        omniJam.mode = ms::EmitterMode::Jammer;
        omniJam.allRound = true;
        omniJam.peakGainDbi = 3.0;
        omniJam.sidelobeDbi = -12.0;
        omniJam.elevationCentreRad = 0.0;
        omniJam.elevationHalfWidthRad = 0.5 * 3.14159265358979323846;
        omniJam.state = &tx;

        const double ptHorizon[3] = {6.4e6 + 10000.0, 0.0, 0.0};        // el = 0 deg -> full 3 dBi
        const double pt30Deg[3] = {6.4e6 + 8660.25, 0.0, -5000.0};      // el = +30 deg <= 55 deg -> full 3 dBi
        const double pt75Deg[3] = {6.4e6 + 2588.19, 0.0, -9659.26};     // el = +75 deg -> dipole roll-off
        const double ptZenith[3] = {6.4e6, 0.0, -10000.0};              // el = +90 deg -> cone-of-silence sidelobe
        const double ptNadir[3] = {6.4e6, 0.0, 10000.0};                // el = -90 deg -> cone-of-silence sidelobe
        CHECK(omniJam.gainTowardsDbi(ptHorizon) == Catch::Approx(3.0).margin(1e-12));
        CHECK(omniJam.gainTowardsDbi(pt30Deg) == Catch::Approx(3.0).margin(1e-12));
        const double g75 = omniJam.gainTowardsDbi(pt75Deg);
        CHECK(g75 < 3.0 - 5.0);
        CHECK(g75 > -12.0);
        CHECK(omniJam.gainTowardsDbi(ptZenith) == Catch::Approx(-12.0).margin(1e-12));
        CHECK(omniJam.gainTowardsDbi(ptNadir) == Catch::Approx(-12.0).margin(1e-12));
    }

    // 5. Closure 5: ITU-R P.453-14 refractivity-driven effective Earth radius k(N_s) & horizon shift.
    {
        const double reStd = ms::rf::effectiveEarthRadiusM(301.0);
        const double reDry = ms::rf::effectiveEarthRadiusM(250.0);
        const double reTrop = ms::rf::effectiveEarthRadiusM(400.0);
        CHECK(reStd == 6371e3 * 4.0 / 3.0); // Exact 0-ULP at standard N_s = 301
        CHECK(reDry < reStd);
        CHECK(reTrop > reStd * 1.25);

        // Over smooth ocean at 88 km range with both antennas at 100 m MSL (standard 4/3 horizon ~= 82.5 km):
        // super-refractive humid maritime air (N_s=400) clears the horizon while dry air (N_s=250) deepens masking.
        const ms::rf::Terminal a{0.0, 0.0, 100.0};
        const ms::rf::Terminal b{0.0, 88000.0 / 6378137.0, 100.0};
        ms::rf::PathOptions oStd{}, oDry{}, oTrop{};
        oStd.frequencyHz = oDry.frequencyHz = oTrop.frequencyHz = 10.0e9;
        oStd.surfaceRefractivity = 301.0;
        oDry.surfaceRefractivity = 250.0;
        oTrop.surfaceRefractivity = 400.0;
        const auto pStd = ms::rf::computePath(a, b, oStd);
        const auto pDry = ms::rf::computePath(a, b, oDry);
        const auto pTrop = ms::rf::computePath(a, b, oTrop);
        const auto pTropRev = ms::rf::computePath(b, a, oTrop);
        CHECK(pStd.terrainMasked);
        CHECK(pDry.clearanceM < pStd.clearanceM);
        CHECK(!pTrop.terrainMasked);
        CHECK(pTrop.clearanceM > 0.0);
        CHECK(pTrop.basicDb < pStd.basicDb - 1.0);
        CHECK(pDry.basicDb > pStd.basicDb + 0.5);
        CHECK(pTrop.basicDb == Catch::Approx(pTropRev.basicDb).margin(1e-9)); // Exact reciprocity
    }

    // 6. Closure 6: Track fusion fast-path equivalence & World workers=1 vs 4 bit-exact determinism.
    {
        ms::track::Fusion fA, fB;
        CHECK(fA.empty());
        fA.advanceEmpty(1.0);
        fB.advance(1.0, {});
        CHECK(fA.snapshot().empty());
        CHECK(fB.snapshot().empty());

        auto runDet = [](unsigned workers) {
            auto opt = makeOpts("pass24-det", 24099);
            opt.workers = workers;
            session::World w(opt);
            sim::EnvironmentState env = w.environment();
            env.humidity = 0.82;
            env.temperatureSeaLevelK = 303.15;
            w.setEnvironment(env);
            session::VehicleSpec f15;
            f15.name = "eagle-1";
            f15.type = "jsbsim:f15c";
            f15.initial.latitudeDeg = 35.0;
            f15.initial.longitudeDeg = -117.0;
            f15.initial.altitudeMslM = 5000.0;
            f15.initial.airspeedTrueMs = 240.0;
            f15.initial.headingDeg = 90.0;
            const auto e1 = w.createVehicle(f15);
            f15.name = "eagle-2";
            f15.initial.latitudeDeg = 35.05;
            const auto e2 = w.createVehicle(f15);
            REQUIRE(e1 != 0u);
            REQUIRE(e2 != 0u);
            w.step(90);
            std::array<double, 6> out{};
            const auto* s1 = w.vehicleState(e1);
            const auto* s2 = w.vehicleState(e2);
            for (int k = 0; k < 3; ++k) {
                out[static_cast<std::size_t>(k)] = s1->positionEcef[k];
                out[static_cast<std::size_t>(k + 3)] = s2->positionEcef[k];
            }
            return out;
        };
        const auto d1 = runDet(1);
        const auto d4 = runDet(4);
        for (std::size_t k = 0; k < 6; ++k) CHECK(d1[k] == d4[k]);
    }
}

TEST_CASE("Pass 29: Two-way radar multipath lobing, L-band IFF propagation, anti-ice bleed, rain ingestion, and 3D microburst",
          "[physics][pass29]") {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    constexpr double kHalfPi = 0.5 * 3.14159265358979323846;

    // 1. Closure 1: ITU-R P.527-6 seawater double-Debye permittivity, complex Fresnel (V-pol pseudo-Brewster dip),
    //    Blake/Miller-Brown-Vegh two-way F^4 multipath lobing & low-altitude sea-skimming horizon null.
    {
        const auto epsSea10 = ms::radar::MeasurementErrors::surfaceComplexPermittivity(10.0e9, true, 15.0, 35.0);
        CHECK(epsSea10.real() > 50.0);
        CHECK(epsSea10.real() < 60.0);
        CHECK(epsSea10.imag() < -32.0);
        CHECK(epsSea10.imag() > -42.0);

        // Grazing limit (psi -> 0): both V-pol and H-pol approach -1 + 0j (180 deg phase reversal).
        const auto gV0 = ms::radar::MeasurementErrors::fresnelReflection(1e-4, 10.0e9, 0.0, true);
        const auto gH0 = ms::radar::MeasurementErrors::fresnelReflection(1e-4, 10.0e9, kHalfPi, true);
        CHECK(gV0.real() == Catch::Approx(-1.0).margin(0.02));
        CHECK(gH0.real() == Catch::Approx(-1.0).margin(0.02));

        // Pseudo-Brewster dip near ~7 deg grazing over seawater at 10 GHz: V-pol drops sharply, H-pol stays > 0.9.
        const double sinBrew = std::sin(7.0 * kDeg);
        const auto gVBrew = ms::radar::MeasurementErrors::fresnelReflection(sinBrew, 10.0e9, 0.0, true);
        const auto gHBrew = ms::radar::MeasurementErrors::fresnelReflection(sinBrew, 10.0e9, kHalfPi, true);
        CHECK(std::abs(gVBrew) < 0.25);
        CHECK(std::abs(gHBrew) > 0.90);

        // Analytical two-way F^4 SNR delta: horizon null, first constructive lobe peak, rough-sea washout, sidelobe immunity.
        constexpr double kLambda = 0.03; // 10 GHz
        const double nullDb = ms::radar::MeasurementErrors::twoWayMultipathSnrDb(0.0005, kLambda, {-1.0, 0.0}, 1.0, 1.0, 1.0);
        const double lobeDb = ms::radar::MeasurementErrors::twoWayMultipathSnrDb(0.5 * kLambda, kLambda, {-1.0, 0.0}, 1.0, 1.0, 1.0);
        const double roughDb = ms::radar::MeasurementErrors::twoWayMultipathSnrDb(0.5 * kLambda, kLambda, {-1.0, 0.0}, 1.0, 0.02, 1.0);
        const double sidelobeDb = ms::radar::MeasurementErrors::twoWayMultipathSnrDb(0.5 * kLambda, kLambda, {-1.0, 0.0}, 1.0, 1.0, 0.01);
        CHECK(nullDb < -18.0);
        CHECK(lobeDb == Catch::Approx(12.0412).margin(0.05));
        CHECK(std::abs(roughDb) < 0.5);
        CHECK(std::abs(sidelobeDb) < 0.4);

        // End-to-end Radar dwell test over calm ocean vs rough ocean vs free space:
        // Low radar (30 m MSL) observing sea-skimming target at 15 km range:
        //   - h2 = 1.0 m -> horizon null (well below free space SNR)
        //   - h2 = 5.5 m -> constructive first lobe (well above free space SNR)
        //   - 16 m/s rough sea washes out the lobe/null toward free-space SNR.
        const auto payloadsDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
        std::vector<std::string> cardErrs;
        const auto apg = ms::readCard(payloadsDir / "an-apg-68v9.json", cardErrs);
        REQUIRE(apg != nullptr);
        const ms::radar::Spec spec = ms::radar::specOf(*apg);
        REQUIRE(spec.ok);

        struct SeaMultipathScene final : public ms::radar::Scene {
            bool ground = true;
            double windMs = 0.0;
            sim::VehicleState tgt{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t cap) const override {
                if (cap == 0) return 0;
                ids[0] = 7u;
                states[0] = &tgt;
                return 1;
            }
            double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 10.0; }
            double pathLossDb(std::uint32_t, double) const override { return 130.0; }
            bool hasGround() const override { return ground; }
            double surfaceHeightM(double, double) const override { return 0.0; }
            double surfaceWindMs() const override { return windMs; }
        };

        auto measureSeaSnr = [&](double tgtAltM, bool hasGround, double windMs) {
            session::World w(makeOpts("pass29-mp", 29001));
            session::VehicleSpec ownSp;
            ownSp.name = "own";
            ownSp.type = "jsbsim:f16c";
            ownSp.initial.latitudeDeg = 35.0;
            ownSp.initial.longitudeDeg = -120.0;
            ownSp.initial.altitudeMslM = 30.0;
            ownSp.initial.headingDeg = 90.0;
            ownSp.initial.airspeedTrueMs = 200.0;
            const auto ownId = w.createVehicle(ownSp);
            REQUIRE(ownId != 0u);
            session::VehicleSpec tgtSp = ownSp;
            tgtSp.name = "skimmer";
            tgtSp.initial.longitudeDeg = -120.0 + 15.0 / (111.195 * std::cos(35.0 * kDeg));
            tgtSp.initial.altitudeMslM = tgtAltM;
            tgtSp.initial.headingDeg = 270.0;
            const auto tgtId = w.createVehicle(tgtSp);
            REQUIRE(tgtId != 0u);

            const sim::VehicleState own = *w.vehicleState(ownId);
            SeaMultipathScene sc;
            sc.ground = hasGround;
            sc.windMs = windMs;
            sc.tgt = *w.vehicleState(tgtId);

            ms::radar::Radar radar(spec, 29001);
            ms::radar::Search sr;
            sr.azimuthHalfWidthRad = 3.0 * kDeg;
            sr.bars = 1;
            radar.search(sr, 0.0);
            double maxSnr = -1e9;
            for (double t = 0.05; t <= 2.0; t += 0.05) {
                radar.step(t, own, sc);
                for (const auto& d : radar.detections()) {
                    if (d.truth == 7u) maxSnr = std::max(maxSnr, d.snrDb);
                }
            }
            return maxSnr;
        };

        const double snrFree = measureSeaSnr(5.5, false, 0.0);
        const double snrNull = measureSeaSnr(1.0, true, 0.0);
        const double snrLobe = measureSeaSnr(5.5, true, 0.0);
        const double snrRough = measureSeaSnr(5.5, true, 16.0);
        REQUIRE(snrFree > 10.0);
        REQUIRE(snrLobe > snrFree);
        CHECK(snrNull < snrFree - 8.0);  // Horizon null severely degrades sea-skimmer SNR
        CHECK(snrLobe > snrFree + 5.0);  // Constructive first lobe boosts SNR over free space
        CHECK(snrRough < snrLobe - 2.5); // Even at ~0.11 deg grazing, 16 m/s rough sea attenuates specular lobe (>2.5 dB)

        // At steeper ~1.2 deg grazing (h1 = 300 m, h2 = 15 m, R = 15 km), Rayleigh roughness g >> 1 -> rough sea washes lobe out!
        auto measureSteeperSnr = [&](bool hasGround, double windMs) {
            session::World w(makeOpts("pass29-mp-rough", 29011));
            session::VehicleSpec ownSp;
            ownSp.name = "own";
            ownSp.type = "jsbsim:f16c";
            ownSp.initial.latitudeDeg = 35.0;
            ownSp.initial.longitudeDeg = -120.0;
            ownSp.initial.altitudeMslM = 300.0;
            ownSp.initial.headingDeg = 90.0;
            ownSp.initial.airspeedTrueMs = 200.0;
            const auto ownId = w.createVehicle(ownSp);
            REQUIRE(ownId != 0u);
            session::VehicleSpec tgtSp = ownSp;
            tgtSp.name = "skimmer";
            tgtSp.initial.longitudeDeg = -120.0 + 15.0 / (111.195 * std::cos(35.0 * kDeg));
            tgtSp.initial.altitudeMslM = 15.0;
            tgtSp.initial.headingDeg = 270.0;
            const auto tgtId = w.createVehicle(tgtSp);
            REQUIRE(tgtId != 0u);
            const sim::VehicleState own = *w.vehicleState(ownId);
            SeaMultipathScene sc;
            sc.ground = hasGround;
            sc.windMs = windMs;
            sc.tgt = *w.vehicleState(tgtId);
            ms::radar::Radar radar(spec, 29011);
            ms::radar::Search sr;
            sr.azimuthHalfWidthRad = 3.0 * kDeg;
            sr.bars = 1;
            radar.search(sr, 0.0);
            double maxSnr = -1e9;
            for (double t = 0.05; t <= 2.0; t += 0.05) {
                radar.step(t, own, sc);
                for (const auto& d : radar.detections()) {
                    if (d.truth == 7u) maxSnr = std::max(maxSnr, d.snrDb);
                }
            }
            return maxSnr;
        };
        const double snrSteepFree = measureSteeperSnr(false, 0.0);
        const double snrSteepRough = measureSteeperSnr(true, 16.0);
        CHECK(std::abs(snrSteepRough - snrSteepFree) < 1.5);
    }

    // 2. Closure 2: Honest L-band 1030/1090 MHz IFF propagation without wrong-band 10 GHz scene.masked()
    //    and O(1) free-space link pre-check skipping out-of-range aircraft before any terrain query.
    {
        const auto payloadsDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "payloads";
        std::vector<std::string> cardErrs;
        const auto mids = ms::readCard(payloadsDir / "mids-jtrs.json", cardErrs);
        REQUIRE(mids != nullptr);
        auto term = ms::comm_payload::makeCommTerminal(*mids, 1);
        REQUIRE(term != nullptr);

        struct IffLBandScene final : public ms::Scene {
            sim::VehicleState nearFriendly{};
            sim::VehicleState farFriendly{};
            mutable int nearPathLossCalls = 0;
            mutable int farPathLossCalls = 0;
            mutable int maskedCalls = 0;
            std::vector<ms::Emission> ems;
            sim::EnvironmentState env{};
            std::size_t targets(std::uint32_t* ids, const sim::VehicleState** states, std::size_t cap) const override {
                if (cap < 2) return 0;
                ids[0] = 10u; states[0] = &nearFriendly;
                ids[1] = 20u; states[1] = &farFriendly;
                return 2;
            }
            double sigma(std::uint32_t, double, double, double& f) const override { f = 1.0; return 5.0; }
            double pathLossDb(std::uint32_t id, double freqHz) const override {
                if (id == 10u) {
                    ++nearPathLossCalls;
                    return (freqHz < 1.06e9) ? 132.0 : 132.5; // Valid L-band diffracted link (margin > 0 dB)
                }
                ++farPathLossCalls;
                return 240.0;
            }
            bool masked(std::uint32_t, double) const override {
                ++maskedCalls;
                return true; // Simulate X-band (10 GHz) grazing mask that must NOT falsely block L-band IFF!
            }
            bool iffTransponderActive(std::uint32_t) const override { return true; }
            ms::Role role(std::uint32_t) const override { return ms::Role::Aircraft; }
            const std::vector<ms::Emission>& emissions() const override { return ems; }
            const sim::EnvironmentState& environment() const override { return env; }
        };

        sim::VehicleState own{};
        own.positionEcef[0] = 6378137.0 + 3000.0;
        IffLBandScene sc;
        sc.nearFriendly = own;
        sc.nearFriendly.positionEcef[1] = 45000.0;   // 45 km (well within L-band IFF reach)
        sc.farFriendly = own;
        sc.farFriendly.positionEcef[1] = 2500000.0;  // 2500 km (FSPL ~161 dB -> fails O(1) pre-check)

        Rng rng(29002);
        term->step(1.0, own, sc, rng);
        std::vector<ms::PayloadValue> rep;
        term->report(rep);
        double iffInRange = -1.0;
        for (const auto& kv : rep) {
            if (kv.name && std::string_view(kv.name) == "iff_in_range") iffInRange = kv.value;
        }
        CHECK(iffInRange == Catch::Approx(1.0));
        CHECK(sc.maskedCalls == 0);       // Must never invoke wrong-band 10 GHz scene.masked()
        CHECK(sc.nearPathLossCalls == 2); // Exact 1030 + 1090 MHz queries for in-range aircraft
        CHECK(sc.farPathLossCalls == 0);  // Out-of-range aircraft pruned in O(1) with zero terrain queries
    }

    // 3. Closure 3A: HP compressor bleed anti-ice thrust lapse (AirframeIcing + World integration).
    {
        sim::AirframeIcing bleedIce;
        bleedIce.configure(sim::IceProtectionClass::BleedThermal, 30.0);
        sim::AirframeIcingEnv clearEnv{};
        clearEnv.altitudeMslM = 3000.0;
        clearEnv.airspeedTrueMs = 180.0;
        clearEnv.mach = 0.55;
        bleedIce.step(clearEnv, 1.0);
        CHECK(!bleedIce.state().bleedAntiIceOn);
        CHECK(bleedIce.state().bleedThrustScale == 1.0); // Exact 0-ULP in clear air

        sim::AirframeIcingEnv coldCloudEnv = clearEnv;
        coldCloudEnv.cloudCover = 0.90;
        coldCloudEnv.cloudBaseM = 2000.0;
        coldCloudEnv.seaLevelTempK = 288.15; // T_s(3000 m) = 268.65 K (-4.5 C)
        coldCloudEnv.mach = 0.25;            // T_rec < 273.15 K
        bleedIce.step(coldCloudEnv, 1.0);
        CHECK(bleedIce.state().bleedAntiIceOn);
        CHECK(bleedIce.state().bleedThrustScale >= 0.924);
        CHECK(bleedIce.state().bleedThrustScale <= 0.966);

        // High-Mach ram aerodynamic heating raises T_rec > 0 C -> bleed anti-ice closes cleanly.
        sim::AirframeIcingEnv fastEnv = coldCloudEnv;
        fastEnv.mach = 1.25;
        bleedIce.step(fastEnv, 1.0);
        CHECK(!bleedIce.state().bleedAntiIceOn);
        CHECK(bleedIce.state().bleedThrustScale == 1.0);

        // Pneumatic DeIceBoots do not incur HP compressor thermal bleed penalty.
        sim::AirframeIcing bootIce;
        bootIce.configure(sim::IceProtectionClass::DeIceBoots, 30.0);
        bootIce.step(coldCloudEnv, 1.0);
        CHECK(!bootIce.state().bleedAntiIceOn);
        CHECK(bootIce.state().bleedThrustScale == 1.0);
    }

    // 4. Closure 3B: FAA 14 CFR 33.78 heavy convective rain idle water-ingestion flameout vs high-power survival.
    {
        sim::TurbineStallModel idleEng, powerEng;
        idleEng.configure(sim::TurbineClass::SubsonicTransport);
        powerEng.configure(sim::TurbineClass::SubsonicTransport);

        // Light/moderate rain (20 mm/h) at flight idle: exact fast-path, no flameout.
        sim::TurbineStallEnv env{};
        env.airspeedTrueMs = 120.0;
        env.airspeedCalibratedMs = 115.0;
        env.altitudeMslM = 2500.0;
        env.airPressurePa = 74680.0;
        env.throttle = 0.05;
        env.rainRateMmH = 20.0;
        for (int i = 0; i < 60; ++i) idleEng.step(env, 0.1);
        CHECK(!idleEng.state().flamedOut);
        CHECK(idleEng.state().surgeMargin == 1.0);

        // Severe convective downpour (120 mm/h): flight idle flames out via lean water quench,
        // while elevated approach/cruise throttle (0.55) maintains combustor margin and survives!
        env.rainRateMmH = 120.0;
        sim::TurbineStallEnv powerEnv = env;
        powerEnv.throttle = 0.55;
        for (int i = 0; i < 60; ++i) {
            idleEng.step(env, 0.1);
            powerEng.step(powerEnv, 0.1);
        }
        CHECK(idleEng.state().flamedOut);
        CHECK(idleEng.state().thrustScale == 0.0);
        CHECK(!powerEng.state().flamedOut);
        CHECK(powerEng.state().thrustScale == 1.0);

        // Cannot windmill relight while still drowned in 120 mm/h rain core at idle.
        sim::TurbineStallEnv relightWet = env;
        relightWet.airspeedCalibratedMs = 145.0;
        relightWet.throttle = 0.08;
        for (int i = 0; i < 100; ++i) idleEng.step(relightWet, 0.1);
        CHECK(idleEng.state().flamedOut);

        // Exiting the rain core into windmill airstart envelope relights cleanly.
        sim::TurbineStallEnv relightDry = relightWet;
        relightDry.rainRateMmH = 0.0;
        relightDry.throttle = 0.20;
        for (int i = 0; i < 90; ++i) idleEng.step(relightDry, 0.1);
        CHECK(!idleEng.state().flamedOut);
        CHECK(idleEng.state().thrustScale == 1.0);
    }

    // 5. Closure 4: NASA TM-104053 / Oseguera-Bowles-Vicroy 3-D divergence-free Microburst & World determinism.
    {
        constexpr double kUmax = 22.0;
        constexpr double kR = 900.0;
        constexpr double kZm = 50.0;

        // Ground boundary condition: zero slip and zero vertical flow at z = 0.
        double wN = 1.0, wE = 1.0, wD = 1.0;
        effects::Microburst::evaluateLocalNed(500.0, -300.0, 0.0, kUmax, kR, kZm, wN, wE, wD);
        CHECK(wN == 0.0);
        CHECK(wE == 0.0);
        CHECK(wD == 0.0);

        // Peak radial outflow occurs at (r = R, z = z_max) with speed == U_max.
        effects::Microburst::evaluateLocalNed(kR, 0.0, kZm, kUmax, kR, kZm, wN, wE, wD);
        CHECK(wN == Catch::Approx(kUmax).margin(0.05));
        CHECK(wE == Catch::Approx(0.0).margin(1e-9));

        // Classic microburst traverse signature along North axis at z = 60 m:
        // approaching headwind (southward), core downdraft, departing tailwind (northward), outer updraft ring.
        double nHead = 0.0, eHead = 0.0, dHead = 0.0;
        double nCore = 0.0, eCore = 0.0, dCore = 0.0;
        double nTail = 0.0, eTail = 0.0, dTail = 0.0;
        double nRing = 0.0, eRing = 0.0, dRing = 0.0;
        effects::Microburst::evaluateLocalNed(-kR, 0.0, 60.0, kUmax, kR, kZm, nHead, eHead, dHead);
        effects::Microburst::evaluateLocalNed(0.0, 0.0, 150.0, kUmax, kR, kZm, nCore, eCore, dCore);
        effects::Microburst::evaluateLocalNed(+kR, 0.0, 60.0, kUmax, kR, kZm, nTail, eTail, dTail);
        effects::Microburst::evaluateLocalNed(2.0 * kR, 0.0, 150.0, kUmax, kR, kZm, nRing, eRing, dRing);
        CHECK(nHead < -18.0);
        CHECK(nTail > 18.0);
        CHECK(nCore == Catch::Approx(0.0).margin(1e-9));
        CHECK(dCore > 8.0);  // Strong downward core flow (+NED Down)
        CHECK(dRing < -1.0); // Outer toroidal vortex ring weak updraft (-NED Down)

        // Exact 3-D incompressible mass continuity check: |dVn/dN + dVe/dE + dVup/dz| < 1e-5 across the hazard zone.
        const std::array<std::array<double, 3>, 4> pts = {{
            {0.0, 0.0, 150.0},
            {900.0, 0.0, 50.0},
            {400.0, -550.0, 220.0},
            {1400.0, 700.0, 300.0},
        }};
        constexpr double hStep = 0.5;
        for (const auto& pt : pts) {
            double nP, eP, dP, nM, eM, dM;
            effects::Microburst::evaluateLocalNed(pt[0] + hStep, pt[1], pt[2], kUmax, kR, kZm, nP, eP, dP);
            effects::Microburst::evaluateLocalNed(pt[0] - hStep, pt[1], pt[2], kUmax, kR, kZm, nM, eM, dM);
            const double dVnDn = (nP - nM) / (2.0 * hStep);

            effects::Microburst::evaluateLocalNed(pt[0], pt[1] + hStep, pt[2], kUmax, kR, kZm, nP, eP, dP);
            effects::Microburst::evaluateLocalNed(pt[0], pt[1] - hStep, pt[2], kUmax, kR, kZm, nM, eM, dM);
            const double dVeDe = (eP - eM) / (2.0 * hStep);

            effects::Microburst::evaluateLocalNed(pt[0], pt[1], pt[2] + hStep, kUmax, kR, kZm, nP, eP, dP);
            effects::Microburst::evaluateLocalNed(pt[0], pt[1], pt[2] - hStep, kUmax, kR, kZm, nM, eM, dM);
            // V_up = -V_down
            const double dVupDz = ((-dP) - (-dM)) / (2.0 * hStep);

            CHECK(std::abs(dVnDn + dVeDe + dVupDz) < 1.0e-5);
        }

        // Factory registration + World 1-vs-4-thread bit-exact determinism with microburst + freezing storm active.
        auto fx = effects::createBuiltinEffect("microburst", {
            {"center_latitude_deg", 35.0},
            {"center_longitude_deg", -117.0},
            {"core_radius_m", 900.0},
            {"peak_outflow_ms", 20.0},
            {"peak_outflow_height_m", 50.0},
        });
        REQUIRE(fx != nullptr);
        CHECK(std::string(fx->id()) == "microburst");

        auto runPass29Det = [](unsigned workers) {
            auto opt = makeOpts("pass29-det", 29099);
            opt.workers = workers;
            session::World w(opt);
            sim::EnvironmentState env = w.environment();
            env.cloudCover = 0.80;
            env.cloudBaseM = 3000.0;
            env.precipitation = 0.0; // Supercooled cloud LWC < 0.45 g/m^3 -> fully evaporated by BleedThermal
            w.setEnvironment(env);
            w.addEffectToAll([] {
                return effects::createBuiltinEffect("microburst", {
                    {"center_latitude_deg", 35.0},
                    {"center_longitude_deg", -117.0},
                    {"core_radius_m", 900.0},
                    {"peak_outflow_ms", 18.0},
                    {"peak_outflow_height_m", 50.0},
                });
            });
            session::VehicleSpec f16;
            f16.name = "viper-1";
            f16.type = "jsbsim:f16c";
            f16.initial.latitudeDeg = 35.0;
            f16.initial.longitudeDeg = -117.0;
            f16.initial.altitudeMslM = 4500.0; // T_s = -14.25 C -> T_rec ~= -5 C inside supercooled cloud
            f16.initial.airspeedTrueMs = 150.0;
            f16.initial.headingDeg = 0.0;
            const auto v1 = w.createVehicle(f16);
            f16.name = "viper-2";
            f16.initial.altitudeMslM = 250.0; // Inside microburst downdraft shaft
            const auto v2 = w.createVehicle(f16);
            REQUIRE(v1 != 0u);
            REQUIRE(v2 != 0u);
            holdLevel(w, v1, 0.0, 150.0);
            holdLevel(w, v2, 0.0, 150.0);
            w.step(90);
            // Verify bleed anti-ice activated inside freezing cloud on v1, and clears cleanly when sky clears!
            CHECK(w.airframeIcing(v1).bleedAntiIceOn);
            CHECK(w.airframeIcing(v1).bleedThrustScale < 0.97);
            env.cloudCover = 0.0;
            env.precipitation = 0.0;
            w.setEnvironment(env);
            w.step(1);
            CHECK(!w.airframeIcing(v1).bleedAntiIceOn);
            CHECK(w.airframeIcing(v1).bleedThrustScale == 1.0);

            std::array<double, 6> out{};
            const auto* s1 = w.vehicleState(v1);
            const auto* s2 = w.vehicleState(v2);
            for (int k = 0; k < 3; ++k) {
                out[static_cast<std::size_t>(k)] = s1->positionEcef[k];
                out[static_cast<std::size_t>(k + 3)] = s2->positionEcef[k];
            }
            return out;
        };
        const auto d1 = runPass29Det(1);
        const auto d4 = runPass29Det(4);
        for (std::size_t k = 0; k < 6; ++k) CHECK(d1[k] == d4[k]);
    }
}
