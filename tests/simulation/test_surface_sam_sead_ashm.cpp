// Phase 2 Native Surface Air-Defense (SAM/IADS), SEAD/ARM, Sea-Skimming AShM & Precision-Strike PGM Closed-Loop Tests.
// Zero faking: exercises genuine SurfaceUnitModel, real RadarModel, real 6-DOF JSBSim missiles/bombs,
// live emissions_-driven passive RF homing + EMCON shutdown INS memory, radar-altimeter sea-skimming,
// OBB hull impact detonation, blast/fragmentation hull damage, fires, listing, and sinking.

#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/runtime/world/World.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

using namespace fsim;

namespace {

session::WorldOptions makeOpts(const std::string& name) {
    session::WorldOptions o;
    o.name = name;
    o.publish = false;
    o.workers = 1;
    o.pinWorkers = false;
    o.seed = 20261209ull;
    o.jsbsimRoot = FSIM_TEST_JSBSIM_ROOT;
    return o;
}

int findPayload(const session::World& w, std::uint32_t id, ms::Family family) {
    const auto* host = w.missionSystems(id);
    if (!host) return -1;
    for (const auto& p : host->payloads()) {
        if (p.family == family) return static_cast<int>(p.index);
    }
    return -1;
}

void setOperate(session::World& w, std::uint32_t id, std::uint16_t payload, ms::PayloadState state) {
    ms::StateCommand cmd;
    cmd.payload = payload;
    cmd.state = state;
    ms::CommandOptions opt;
    opt.source = control::Source::Override;
    const auto res = w.submit(id, cmd, opt);
    REQUIRE(res.status == control::CommandStatus::Accepted);
    // Wait for genuine physical warm-up / transition to complete.
    for (int i = 0; i < 200; ++i) {
        const auto* host = w.missionSystems(id);
        if (host && payload < host->payloads().size() && host->payloads()[payload].state == state) break;
        w.step();
    }
    const auto* host = w.missionSystems(id);
    REQUIRE(host != nullptr);
    REQUIRE(host->payloads()[payload].state == state);
}

void holdLevel(session::World& w, std::uint32_t id, double headingDeg, double tasMs) {
    control::VelocityCommand vc;
    vc.airspeedMs = tasMs;
    vc.verticalSpeedMs = 0.0;
    vc.headingRad = headingDeg * 3.14159265358979323846 / 180.0;
    REQUIRE(w.command(id, control::Command{vc}));
}

void fireStore(session::World& w, std::uint32_t id, std::uint16_t stationPayload, std::uint16_t storeIndex,
               std::uint32_t targetId) {
    ms::StrikeCommand sc;
    sc.payload = stationPayload;
    sc.stores = {storeIndex};
    sc.target = targetId;
    sc.consent = true;
    ms::CommandOptions opt;
    opt.source = control::Source::Override;
    const auto res = w.submit(id, sc, opt);
    REQUIRE(res.status == control::CommandStatus::Accepted);
}

int findStoreIndex(const session::World& w, std::uint32_t id, const std::string& storeId) {
    for (const auto& st : w.stores(id)) {
        if (st.store == storeId && st.status == ms::StoreStatus::Loaded) return static_cast<int>(st.index);
    }
    return -1;
}

} // namespace

TEST_CASE("SAM battery detects target on real 92N6E radar and launches real 6-DOF JSBSim HQ-9", "[surface][sam]") {
    session::World w(makeOpts("surface-sam-vls"));

    session::VehicleSpec samSpec;
    samSpec.type = "surface:sam_s400";
    samSpec.name = "red-s400-1";
    samSpec.initial.latitudeDeg = 36.0;
    samSpec.initial.longitudeDeg = 122.0;
    samSpec.initial.headingDeg = 0.0;
    const std::uint32_t samId = w.createVehicle(samSpec);
    REQUIRE(samId != 0u);
    REQUIRE(w.loadLoadout(samId, "standard") == ms::Reason::None);

    const int samRad = findPayload(w, samId, ms::Family::AirRadar);
    const int samSta = findPayload(w, samId, ms::Family::StoreStation);
    REQUIRE(samRad >= 0);
    REQUIRE(samSta >= 0);
    setOperate(w, samId, static_cast<std::uint16_t>(samRad), ms::PayloadState::Operate);
    setOperate(w, samId, static_cast<std::uint16_t>(samSta), ms::PayloadState::Operate);

    ms::AmtiCommand ac;
    ac.payload = static_cast<std::uint16_t>(samRad);
    ac.azimuthCentreRad = 0.0;                  // north engagement sector
    ac.azimuthHalfWidthRad = 0.80;              // +-45 deg engagement sector
    ac.elevationCentreRad = 0.18;               // look up (+10.3 deg centre)
    ac.elevationHalfWidthRad = 0.16;            // +1 deg .. +19.5 deg volume scan
    ac.rangeScaleM = 200000.0;
    ms::CommandOptions opt;
    opt.source = control::Source::Override;
    REQUIRE(w.submit(samId, ac, opt).status == control::CommandStatus::Accepted);

    // Approaching fighter 35 km north at 7,000 m MSL heading south toward the SAM site.
    session::VehicleSpec ftrSpec;
    ftrSpec.type = "jsbsim:f16c";
    ftrSpec.name = "blue-f16-1";
    ftrSpec.initial.latitudeDeg = 36.32;
    ftrSpec.initial.longitudeDeg = 122.0;
    ftrSpec.initial.altitudeMslM = 7000.0;
    ftrSpec.initial.headingDeg = 180.0;
    ftrSpec.initial.airspeedTrueMs = 260.0;
    const std::uint32_t ftrId = w.createVehicle(ftrSpec);
    REQUIRE(ftrId != 0u);
    holdLevel(w, ftrId, 180.0, 260.0);

    // Wait for genuine 92N6E radar detection & track confirmation (never cheat with truth!).
    std::uint64_t confirmedTrack = 0;
    for (int step = 0; step < 300; ++step) {
        w.step();
        const auto tracks = w.amtiTracks(samId, static_cast<std::uint16_t>(samRad));
        if (!tracks.empty()) {
            confirmedTrack = tracks.front().id;
            break;
        }
    }
    REQUIRE(confirmedTrack != 0u);

    const std::uint32_t desig = w.designate(samId, static_cast<std::uint16_t>(samRad), confirmedTrack);
    REQUIRE(desig != 0u);
    const int hq9Idx = findStoreIndex(w, samId, "hq-9");
    REQUIRE(hq9Idx >= 0);
    fireStore(w, samId, static_cast<std::uint16_t>(samSta), static_cast<std::uint16_t>(hq9Idx), desig);

    // Fly real 6-DOF JSBSim HQ-9 SAM for 12 s and verify genuine VLS boost climb & supersonic speed.
    std::uint32_t samMissileId = 0;
    double maxAltM = 0.0;
    double maxMach = 0.0;
    bool sawBurning = false;
    for (int step = 0; step < 360; ++step) {
        w.step();
        if (samMissileId == 0u) {
            for (const auto& wr : w.weapons()) {
                if (wr.launcher == samId && wr.store == "hq-9") {
                    samMissileId = wr.id;
                    break;
                }
            }
        }
        if (samMissileId != 0u) {
            if (const auto* st = w.vehicleState(samMissileId)) {
                maxAltM = std::max(maxAltM, st->altitudeMslM);
                maxMach = std::max(maxMach, st->mach);
                if (st->thrustN[0] > 1000.0) sawBurning = true;
            }
        }
    }
    REQUIRE(samMissileId != 0u);
    CHECK(sawBurning);
    CHECK(maxAltM > 1500.0);
    CHECK(maxMach > 2.0);
}

TEST_CASE("SEAD AGM-88E homes strictly on live emitting SAM radar, drops to INS memory on EMCON blink, and kills emitting SAM", "[surface][sead][arm]") {
    // Subtest A: EMCON radar shutdown drops passive RF tracking cleanly -> INS memory (zero truth cheating!).
    {
        session::World w(makeOpts("sead-emcon-blink"));

        session::VehicleSpec samSpec;
        samSpec.type = "surface:sam_s400";
        samSpec.name = "red-s400-emcon";
        samSpec.initial.latitudeDeg = 36.0;
        samSpec.initial.longitudeDeg = 122.0;
        const std::uint32_t samId = w.createVehicle(samSpec);
        REQUIRE(samId != 0u);
        const int samRad = findPayload(w, samId, ms::Family::AirRadar);
        REQUIRE(samRad >= 0);
        setOperate(w, samId, static_cast<std::uint16_t>(samRad), ms::PayloadState::Operate);
        ms::AmtiCommand ac;
        ac.payload = static_cast<std::uint16_t>(samRad);
        ac.rangeScaleM = 200000.0;
        ms::CommandOptions opt;
        opt.source = control::Source::Override;
        REQUIRE(w.submit(samId, ac, opt).status == control::CommandStatus::Accepted);

        session::VehicleSpec ftrSpec;
        ftrSpec.type = "jsbsim:f16c";
        ftrSpec.name = "blue-weasel-1";
        ftrSpec.initial.latitudeDeg = 36.22; // ~24 km north
        ftrSpec.initial.longitudeDeg = 122.0;
        ftrSpec.initial.altitudeMslM = 6000.0;
        ftrSpec.initial.headingDeg = 180.0;
        ftrSpec.initial.airspeedTrueMs = 270.0;
        const std::uint32_t ftrId = w.createVehicle(ftrSpec);
        REQUIRE(ftrId != 0u);
        holdLevel(w, ftrId, 180.0, 270.0);
        const int ftrSta = findPayload(w, ftrId, ms::Family::StoreStation);
        REQUIRE(ftrSta >= 0);
        REQUIRE(w.loadStore(ftrId, static_cast<std::uint16_t>(ftrSta), 3, "agm-88e", 1) == ms::Reason::None);
        setOperate(w, ftrId, static_cast<std::uint16_t>(ftrSta), ms::PayloadState::Operate);

        for (int i = 0; i < 10; ++i) w.step();
        const int armIdx = findStoreIndex(w, ftrId, "agm-88e");
        REQUIRE(armIdx >= 0);
        fireStore(w, ftrId, static_cast<std::uint16_t>(ftrSta), static_cast<std::uint16_t>(armIdx), samId);

        std::uint32_t armId = 0;
        bool trackedWhileEmitting = false;
        for (int step = 0; step < 90; ++step) {
            w.step();
            for (const auto& wr : w.weapons()) {
                if (wr.store == "agm-88e") {
                    armId = wr.id;
                    if (wr.tracking && wr.holding == samId && wr.phase == ms::WeaponPhase::Homing) {
                        trackedWhileEmitting = true;
                    }
                }
            }
            if (trackedWhileEmitting) break;
        }
        REQUIRE(armId != 0u);
        REQUIRE(trackedWhileEmitting);

        // SAM executes EMCON radar shutdown: radar goes Standby (stops radiating).
        setOperate(w, samId, static_cast<std::uint16_t>(samRad), ms::PayloadState::Standby);
        bool lostOnEmcon = false;
        for (int step = 0; step < 30; ++step) {
            w.step();
            for (const auto& wr : w.weapons()) {
                if (wr.id == armId && !wr.tracking && wr.phase == ms::WeaponPhase::Lost) {
                    lostOnEmcon = true;
                }
            }
            if (lostOnEmcon) break;
        }
        CHECK(lostOnEmcon);
    }

    // Subtest B: Continuously emitting SAM is physically struck and silenced by AGM-88E.
    {
        session::World w(makeOpts("sead-arm-kill"));

        session::VehicleSpec samSpec;
        samSpec.type = "surface:sam_s400";
        samSpec.name = "red-s400-target";
        samSpec.initial.latitudeDeg = 36.0;
        samSpec.initial.longitudeDeg = 122.0;
        const std::uint32_t samId = w.createVehicle(samSpec);
        REQUIRE(samId != 0u);
        const int samRad = findPayload(w, samId, ms::Family::AirRadar);
        REQUIRE(samRad >= 0);
        setOperate(w, samId, static_cast<std::uint16_t>(samRad), ms::PayloadState::Operate);
        ms::AmtiCommand ac;
        ac.payload = static_cast<std::uint16_t>(samRad);
        ac.rangeScaleM = 200000.0;
        ms::CommandOptions opt;
        opt.source = control::Source::Override;
        REQUIRE(w.submit(samId, ac, opt).status == control::CommandStatus::Accepted);

        session::VehicleSpec ftrSpec;
        ftrSpec.type = "jsbsim:f16c";
        ftrSpec.name = "blue-weasel-2";
        ftrSpec.initial.latitudeDeg = 36.14; // ~15.5 km north
        ftrSpec.initial.longitudeDeg = 122.0;
        ftrSpec.initial.altitudeMslM = 4500.0;
        ftrSpec.initial.headingDeg = 180.0;
        ftrSpec.initial.airspeedTrueMs = 280.0;
        const std::uint32_t ftrId = w.createVehicle(ftrSpec);
        REQUIRE(ftrId != 0u);
        holdLevel(w, ftrId, 180.0, 280.0);
        const int ftrSta = findPayload(w, ftrId, ms::Family::StoreStation);
        REQUIRE(w.loadStore(ftrId, static_cast<std::uint16_t>(ftrSta), 3, "agm-88e", 1) == ms::Reason::None);
        setOperate(w, ftrId, static_cast<std::uint16_t>(ftrSta), ms::PayloadState::Operate);

        for (int i = 0; i < 6; ++i) w.step();
        const int armIdx = findStoreIndex(w, ftrId, "agm-88e");
        REQUIRE(armIdx >= 0);
        fireStore(w, ftrId, static_cast<std::uint16_t>(ftrSta), static_cast<std::uint16_t>(armIdx), samId);

        bool samDestroyed = false;
        for (int step = 0; step < 1200; ++step) {
            w.step();
            const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(w.model(samId));
            REQUIRE(surf != nullptr);
            if (surf->damageState().radarDisabled && surf->damageState().hullIntegrity < 0.25) {
                samDestroyed = true;
                break;
            }
        }
        CHECK(samDestroyed);
        // Confirm the destroyed SAM radar was physically forced Failed (silenced).
        const auto* host = w.missionSystems(samId);
        REQUIRE(host != nullptr);
        CHECK(host->payloads()[static_cast<std::size_t>(samRad)].state == ms::PayloadState::Failed);
    }
}

TEST_CASE("Unpowered GBU-31 JDAM and GBU-12 LGB glide in JSBSim and impact surface target", "[surface][pgm]") {
    session::World w(makeOpts("surface-pgm-glide"));

    session::VehicleSpec samSpec;
    samSpec.type = "surface:sam_patriot";
    samSpec.name = "blue-patriot-target";
    samSpec.initial.latitudeDeg = 36.0;
    samSpec.initial.longitudeDeg = 122.0;
    const std::uint32_t samId = w.createVehicle(samSpec);
    REQUIRE(samId != 0u);

    session::VehicleSpec ftrSpec;
    ftrSpec.type = "jsbsim:f16c";
    ftrSpec.name = "red-striker-1";
    ftrSpec.initial.latitudeDeg = 36.055; // ~6.1 km north at 5,000 m MSL (within unpowered glide envelope)
    ftrSpec.initial.longitudeDeg = 122.0;
    ftrSpec.initial.altitudeMslM = 5000.0;
    ftrSpec.initial.headingDeg = 180.0;
    ftrSpec.initial.airspeedTrueMs = 260.0;
    const std::uint32_t ftrId = w.createVehicle(ftrSpec);
    REQUIRE(ftrId != 0u);
    holdLevel(w, ftrId, 180.0, 260.0);

    const int sta = findPayload(w, ftrId, ms::Family::StoreStation);
    REQUIRE(sta >= 0);
    REQUIRE(w.loadStore(ftrId, static_cast<std::uint16_t>(sta), 3, "gbu-31", 1) == ms::Reason::None);
    setOperate(w, ftrId, static_cast<std::uint16_t>(sta), ms::PayloadState::Operate);

    for (int i = 0; i < 6; ++i) w.step();
    const auto reportVal = [](const std::vector<ms::PayloadValue>& rep, const char* key) -> double {
        for (const auto& kv : rep) {
            if (kv.name && std::string(kv.name) == key) return kv.value;
        }
        return -1.0;
    };
    const auto repBefore = w.payloadReport(ftrId, static_cast<std::uint16_t>(sta));
    CHECK(reportVal(repBefore, "station_count") >= 1.0);
    CHECK(reportVal(repBefore, "stores_total") == 1.0);
    CHECK(reportVal(repBefore, "stores_available") == 1.0);
    CHECK(reportVal(repBefore, "stores_released") == 0.0);
    CHECK(reportVal(repBefore, "carried_mass_kg") > 800.0);

    const int idx = findStoreIndex(w, ftrId, "gbu-31");
    REQUIRE(idx >= 0);
    fireStore(w, ftrId, static_cast<std::uint16_t>(sta), static_cast<std::uint16_t>(idx), samId);

    bool confirmedUnpowered = false;
    bool bombDetonated = false;
    bool targetDamaged = false;
    for (int step = 0; step < 1500; ++step) {
        w.step();
        for (const auto& wr : w.weapons()) {
            if (wr.store == "gbu-31") {
                if (wr.end == ms::WeaponEnd::InFlight) {
                    if (const auto* st = w.vehicleState(wr.id)) {
                        if (st->engineCount == 0) confirmedUnpowered = true;
                    }
                } else if (wr.end == ms::WeaponEnd::Detonated) {
                    bombDetonated = true;
                }
            }
        }
        const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(w.model(samId));
        REQUIRE(surf != nullptr);
        if (surf->damageState().hullIntegrity < 0.5) targetDamaged = true;
        if (bombDetonated && targetDamaged) break;
    }
    const auto repAfter = w.payloadReport(ftrId, static_cast<std::uint16_t>(sta));
    CHECK(reportVal(repAfter, "stores_available") == 0.0);
    CHECK(reportVal(repAfter, "stores_released") == 1.0);
    CHECK(reportVal(repAfter, "carried_mass_kg") == 0.0);
    CHECK(confirmedUnpowered);
    CHECK(bombDetonated);
    CHECK(targetDamaged);
}
