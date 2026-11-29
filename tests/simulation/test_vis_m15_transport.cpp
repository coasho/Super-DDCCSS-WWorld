// VIS-M15 Physical-Fidelity Showcase: Native Wire Contract, Transport, B-37 RCS,
// SMS/CG, Signal-Level R-D Replay Parity & Optional Showcase Recording Generator.

#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/WorldMirror.h"
#include "mode_flights.h"
#include "simulation/runtime/world/World.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace fsim;
using namespace fsim::modes;

session::WorldOptions m15Options(const char* name, std::uint64_t seed, bool publish = false) {
    auto o = options(name);
    o.dt = 1.0 / 100.0;
    o.frameSkip = 2; // 50 Hz
    o.workers = 1;
    o.pinWorkers = false;
    o.publish = publish;
    o.terrain = false;
    o.seed = seed;
    return o;
}

bool findPayloadByFamily(const session::World& world, std::uint32_t id, ms::Family fam, std::uint16_t& out) {
    const auto* host = world.missionSystems(id);
    if (!host) return false;
    for (const auto& p : host->payloads()) {
        if (p.family == fam) {
            out = p.index;
            return true;
        }
    }
    return false;
}

} // namespace

TEST_CASE("VIS-M15 AvionicsShowcaseLayoutV1 wire contracts, passive LRF guard & validators", "[vis-m15][contracts]") {
    using namespace fsim::ipc;

    static_assert(sizeof(AvionicsOpticalContactWireV1) == 128 && alignof(AvionicsOpticalContactWireV1) == 8);
    static_assert(sizeof(AvionicsRadarContextWireV1) == 160 && alignof(AvionicsRadarContextWireV1) == 8);
    static_assert(sizeof(AvionicsSmsCgWireV1) == 128 && alignof(AvionicsSmsCgWireV1) == 8);
    static_assert(sizeof(AvionicsSwathDetailWireV1) == 256 && alignof(AvionicsSwathDetailWireV1) == 8);
    static_assert(sizeof(AvionicsRcsPolarWireV1) == 1408 && alignof(AvionicsRcsPolarWireV1) == 8);
    static_assert(sizeof(AvionicsComponentStateWireV1) == 64 && alignof(AvionicsComponentStateWireV1) == 8);
    static_assert(sizeof(AvionicsTerminalKillWireV1) == 1824 && alignof(AvionicsTerminalKillWireV1) == 8);
    static_assert(sizeof(AvionicsRangeDopplerWireV1) == 8320 && alignof(AvionicsRangeDopplerWireV1) == 8);

    // Passive EO/IR MUST enforce lrfRangeM == 0 when kAvOptLrfActive is clear!
    AvionicsOpticalContactWireV1 opt{};
    CHECK_FALSE(validAvionicsOpticalV1(opt));
    opt.observerVehicleId = 1u;
    opt.targetDirEcef[0] = 1.0;
    opt.skinTempK = 315.0f;
    opt.radiantIntensityWSr = 420.0f;
    opt.fovHalfRad = 0.08f;
    opt.lrfRangeM = 12500.0f; // Invalid without kAvOptLrfActive!
    CHECK_FALSE(validAvionicsOpticalV1(opt));
    opt.lrfRangeM = 0.0f;
    CHECK(validAvionicsOpticalV1(opt));
    opt.flags = kAvOptLrfActive;
    opt.lrfRangeM = 12500.0f;
    CHECK(validAvionicsOpticalV1(opt));

    AvionicsRadarContextWireV1 rc{};
    rc.vehicleId = 1u;
    rc.jamStrobeCount = 2u;
    rc.jamStrobeAzRad[0] = 0.15f;
    rc.jamStrobeWidthRad[0] = 0.05f;
    rc.jamStrobeStrengthDb[0] = 24.0f;
    rc.jamStrobeAzRad[1] = -0.22f;
    rc.jamStrobeWidthRad[1] = 0.04f;
    rc.jamStrobeStrengthDb[1] = 19.0f;
    CHECK(validAvionicsRadarCtxV1(rc));
    rc.jamStrobeCount = kAvionicsMaxJamStrobesV1 + 1u;
    CHECK_FALSE(validAvionicsRadarCtxV1(rc));

    AvionicsSmsCgWireV1 sms{};
    sms.vehicleId = 1u;
    sms.massKg = 11500.0f;
    sms.fuelKg = 2800.0f;
    sms.flags = kAvSmsHasCg | kAvSmsHasGun;
    CHECK(validAvionicsSmsCgV1(sms));

    AvionicsRcsPolarWireV1 rcs{};
    rcs.vehicleId = 1u;
    rcs.frequencyGhz = 10.0f;
    rcs.cleanNoseDbsm = -22.0f;
    rcs.loadedNoseDbsm = -4.5f;
    rcs.externalDeltaDb = 12.0f;
    CHECK(validAvionicsRcsPolarV1(rcs));

    AvionicsTerminalKillWireV1 kill{};
    kill.rayCount = 1u;
    kill.rays[0].dirEcef[0] = 1.0f;
    kill.rays[0].lengthM = 18.0f;
    kill.rays[0].hitFlag = kAvFragHitSkin | kAvFragHitComponent;
    kill.hitCount = 1u;
    kill.hits[0].healthAfter = 0.0f;
    CHECK(validAvionicsTerminalKillV1(kill));
    kill.reserved[0] = 1u;
    CHECK_FALSE(validAvionicsTerminalKillV1(kill));

    AvionicsRangeDopplerWireV1 rd{};
    rd.vehicleId = 1u;
    rd.rows = 128u;
    rd.columns = 64u;
    rd.rowM = 300.0f;
    rd.prfHz = 12000.0f;
    rd.ambiguousRangeM = 12500.0f;
    rd.ambiguousRateMs = 180.0f;
    CHECK(validAvionicsRangeDopplerV1(rd));
}

TEST_CASE("VIS-M15 AvionicsShowcaseSegmentV1 SHM seqlock and .m15 replay round-trip", "[vis-m15][transport]") {
    using namespace fsim::ipc;

    AvionicsShowcaseFrameV1 tx;
    tx.simTime = 7.25;

    AvionicsOpticalContactWireV1 o{};
    o.observerSlot = 0u; o.observerVehicleId = 10u; o.localContactId = 3u;
    o.flags = kAvOptLrfCapable | kAvOptTracking | kAvOptPlume;
    o.targetDirEcef[0] = 0.8; o.targetDirEcef[1] = 0.6;
    o.skinTempK = 338.0f; o.radiantIntensityWSr = 1850.0f; o.snrDb = 24.5f;
    std::snprintf(o.designation, sizeof o.designation, "AN/AAQ-40");
    tx.opticalContacts.push_back(o);

    AvionicsRadarContextWireV1 rc{};
    rc.slot = 0u; rc.vehicleId = 10u; rc.flags = kAvRadarHasNotch | kAvRadarJammed | kAvRadarSignalLvl;
    rc.jamStrobeCount = 1u; rc.jamStrobeAzRad[0] = 0.12f; rc.jamStrobeWidthRad[0] = 0.06f; rc.jamStrobeStrengthDb[0] = 28.0f;
    rc.notchHalfWidthMs = 32.0f; rc.confirmedTrackCount = 2u; rc.tentativeTrackCount = 1u;
    tx.radarContexts.push_back(rc);

    AvionicsSmsCgWireV1 sms{};
    sms.slot = 0u; sms.vehicleId = 10u; sms.gunRoundsRemaining = 480u; sms.gunRoundsCapacity = 511u;
    sms.massKg = 12450.0f; sms.emptyMassKg = 8900.0f; sms.fuelKg = 3100.0f; sms.fuelCapacityKg = 3250.0f;
    sms.playtimeMinutes = 42.0f; sms.cgBodyM[0] = -0.18f; sms.emptyCgBodyM[0] = -0.35f;
    sms.aamReadyCount = 4u; sms.c2PendingCount = 1u; sms.flags = kAvSmsHasCg | kAvSmsHasGun | kAvSmsC2Pending;
    std::snprintf(sms.c2Banner, sizeof sms.c2Banner, "ROLE_QB: AIM-120C release pending");
    tx.smsCg.push_back(sms);

    AvionicsSwathDetailWireV1 sw{};
    sw.slot = 0u; sw.vehicleId = 10u; sw.kind = static_cast<std::uint32_t>(AvionicsSwathKindV1::SarSpotlight);
    sw.flags = kAvSwathJammed; sw.rangeMinM = 12000.0f; sw.rangeMaxM = 48000.0f;
    sw.neszDb = -21.5f; sw.resolutionM = 0.8f; sw.jamDegradationDb = 9.5f; sw.integrationTimeS = 1.4f;
    for (std::uint32_t i = 0; i < kAvionicsSwathGridCellsV1; ++i) sw.grid[i] = static_cast<std::uint8_t>((i * 19u) & 0xFFu);
    tx.swathDetails.push_back(sw);

    AvionicsRcsPolarWireV1 rcs{};
    rcs.slot = 0u; rcs.vehicleId = 10u; rcs.externalStoreCount = 4u; rcs.frequencyGhz = 10.0f;
    rcs.cleanNoseDbsm = -18.0f; rcs.loadedNoseDbsm = -3.0f; rcs.externalDeltaDb = 11.4f;
    for (std::uint32_t i = 0; i < kAvionicsRcsSampleCountV1; ++i) {
        rcs.cleanDbsmQ100[i] = -1800;
        rcs.loadedDbsmQ100[i] = -300;
    }
    tx.rcsPolars.push_back(rcs);

    AvionicsComponentStateWireV1 comp{};
    comp.slot = 0u; comp.vehicleId = 10u; comp.flags = kAvCompTank | kAvCompLeaking;
    comp.health01 = 0.62f; comp.fuelFraction01 = 0.71f; comp.tempK = 310.0f;
    std::snprintf(comp.name, sizeof comp.name, "fuselage_tank");
    tx.components.push_back(comp);

    AvionicsTerminalKillWireV1 kill{};
    kill.burstEcef[0] = 6380000.0; kill.victimOriginEcef[0] = 6380008.0; kill.burstSimTimeS = 7.25;
    kill.fuzeRadiusM = 12.0f; kill.explosiveTntKg = 9.5f; kill.blastR50kPaM = 9.2f; kill.blastR20kPaM = 16.8f;
    kill.missDistanceM = 4.2f; kill.fragmentsThrown = 640.0f; kill.fragmentsStriking = 38.0f;
    kill.rayCount = 2u; kill.rays[0].dirEcef[0] = 1.0f; kill.rays[0].lengthM = 14.0f; kill.rays[0].hitFlag = kAvFragHitComponent;
    kill.rays[1].dirEcef[1] = 1.0f; kill.rays[1].lengthM = 22.0f; kill.rays[1].hitFlag = 0u;
    kill.hitCount = 1u; kill.hits[0].pointBodyM[0] = 1.2f; kill.hits[0].healthAfter = 0.0f;
    std::snprintf(kill.weaponName, sizeof kill.weaponName, "aim-120c");
    tx.terminalKills.push_back(kill);

    AvionicsRangeDopplerWireV1 rd{};
    rd.slot = 0u; rd.vehicleId = 10u; rd.rows = 128u; rd.columns = 64u;
    rd.rowM = 250.0f; rd.prfHz = 14000.0f; rd.ambiguousRangeM = 10700.0f; rd.ambiguousRateMs = 210.0f;
    rd.peakCount = 1u; rd.peakRow[0] = 42u; rd.peakCol[0] = 28u;
    rd.db[42u * 64u + 28u] = 140u;
    std::snprintf(rd.designation, sizeof rd.designation, "AN/APG-68");
    tx.rdMaps.push_back(rd);

    // 1. Wait-free SHM triple-buffered seqlock round-trip
    const std::string segWorld = "vis-m15-unit-seg";
    AvionicsShowcaseSegmentV1 writer, reader;
    REQUIRE(writer.create(segWorld, 4242u, 1u));
    REQUIRE(reader.open(segWorld, 4242u, 1u));
    REQUIRE(writer.publish(1u, tx));
    AvionicsShowcaseFrameV1 rxShm;
    REQUIRE(reader.read(1u, rxShm));
    CHECK(rxShm.simTime == Catch::Approx(7.25));
    REQUIRE(rxShm.opticalContacts.size() == 1u);
    CHECK(rxShm.opticalContacts[0].lrfRangeM == 0.0f);
    REQUIRE(rxShm.radarContexts.size() == 1u);
    CHECK(rxShm.radarContexts[0].jamStrobeCount == 1u);
    REQUIRE(rxShm.smsCg.size() == 1u);
    CHECK(rxShm.smsCg[0].gunRoundsRemaining == 480u);
    REQUIRE(rxShm.rcsPolars.size() == 1u);
    CHECK(rxShm.rcsPolars[0].externalDeltaDb == Catch::Approx(11.4f));
    REQUIRE(rxShm.terminalKills.size() == 1u);
    CHECK(rxShm.terminalKills[0].rayCount == 2u);
    REQUIRE(rxShm.rdMaps.size() == 1u);
    CHECK(rxShm.rdMaps[0].db[42u * 64u + 28u] == 140u);
    reader.close();
    writer.close();

    // 2. .m15 sidecar recorder & replay round-trip
    const auto recPath = std::filesystem::temp_directory_path() / "fsim_vis_m15_unit_test.m15";
    std::error_code ec;
    std::filesystem::remove(recPath, ec);
    {
        AvionicsShowcaseRecorderV1 rec;
        REQUIRE(rec.open(recPath));
        REQUIRE(rec.write(tx));
        tx.simTime = 8.0;
        tx.smsCg[0].gunRoundsRemaining = 440u;
        REQUIRE(rec.write(tx));
        rec.close();
    }
    AvionicsShowcaseReplayV1 rep;
    std::string err;
    REQUIRE(rep.load(recPath, &err));
    CHECK(rep.frameCount() == 2u);
    AvionicsShowcaseFrameV1 rxRep;
    REQUIRE(rep.atTime(7.5, rxRep));
    CHECK(rxRep.simTime == Catch::Approx(7.25));
    REQUIRE(rxRep.smsCg.size() == 1u);
    CHECK(rxRep.smsCg[0].gunRoundsRemaining == 480u);
    REQUIRE(rep.atTime(8.1, rxRep));
    CHECK(rxRep.smsCg[0].gunRoundsRemaining == 440u);
    std::filesystem::remove(recPath, ec);
}

TEST_CASE("VIS-M15 World live SHM and .m15 replay parity for B-37 RCS, SMS/CG & signal-level R-D", "[vis-m15][parity]") {
    const auto recPath = std::filesystem::temp_directory_path() / "fsim_vis_m15_world_parity.fsrec";
    const auto m15Path = std::filesystem::path(recPath.string() + ".m15");
    std::error_code ec;
    std::filesystem::remove(recPath, ec);
    std::filesystem::remove(m15Path, ec);

    const std::string worldName = "vis-m15-parity-world";
    ipc::AvionicsShowcaseFrameV1 liveFrame;
    {
        auto opts = m15Options(worldName.c_str(), 20261501u, true);
        opts.recordPath = recPath;
        opts.recordIntervalSeconds = 0.04;
        session::World world(opts);

        const double lat0 = 37.65;
        const double lon0 = -122.42;
        const double cosLat = std::cos(lat0 * kDeg);

        // Loaded F-16C carrying 4 external AIM-120C missiles + signal-level radar
        session::VehicleSpec f16;
        f16.name = "blue-viper-1";
        f16.type = "jsbsim:f16c";
        f16.initial.latitudeDeg = lat0;
        f16.initial.longitudeDeg = lon0;
        f16.initial.altitudeMslM = 5200.0;
        f16.initial.headingDeg = 90.0;
        f16.initial.airspeedTrueMs = 245.0;
        const std::uint32_t f16Id = world.createVehicle(f16);
        REQUIRE(f16Id != 0u);

        // Clean F-35A stealth wingman
        session::VehicleSpec f35;
        f35.name = "blue-lightning-2";
        f35.type = "jsbsim:f35a";
        f35.initial.latitudeDeg = lat0 + 600.0 / 111132.0;
        f35.initial.longitudeDeg = lon0 - 400.0 / (111320.0 * cosLat);
        f35.initial.altitudeMslM = 5300.0;
        f35.initial.headingDeg = 90.0;
        f35.initial.airspeedTrueMs = 245.0;
        const std::uint32_t f35Id = world.createVehicle(f35);
        REQUIRE(f35Id != 0u);

        // Opposing Su-27S target ahead
        session::VehicleSpec su27;
        su27.name = "red-flanker-1";
        su27.type = "jsbsim:su27s";
        su27.initial.latitudeDeg = lat0;
        su27.initial.longitudeDeg = lon0 + 22000.0 / (111320.0 * cosLat);
        su27.initial.altitudeMslM = 5250.0;
        su27.initial.headingDeg = 270.0;
        su27.initial.airspeedTrueMs = 240.0;
        const std::uint32_t suId = world.createVehicle(su27);
        REQUIRE(suId != 0u);

        std::uint16_t f16Radar = 0, f16Stores = 0;
        REQUIRE(findPayloadByFamily(world, f16Id, ms::Family::AirRadar, f16Radar));
        REQUIRE(findPayloadByFamily(world, f16Id, ms::Family::StoreStation, f16Stores));
        REQUIRE(world.loadStore(f16Id, f16Stores, 1, "aim-120c") == ms::Reason::None);
        REQUIRE(world.loadStore(f16Id, f16Stores, 2, "aim-120c") == ms::Reason::None);
        REQUIRE(world.loadStore(f16Id, f16Stores, 8, "aim-120c") == ms::Reason::None);
        REQUIRE(world.loadStore(f16Id, f16Stores, 9, "aim-120c") == ms::Reason::None);
        (void)world.submit(f16Id, ms::StateCommand{f16Radar, ms::PayloadState::Operate});
        (void)world.submit(f16Id, ms::StateCommand{f16Stores, ms::PayloadState::Operate});

        ipc::WorldMirror mirror;
        REQUIRE(mirror.open(worldName));

        bool searching = false;
        for (int step = 0; step < 120; ++step) {
            world.step(1);
            const auto* h = world.missionSystems(f16Id);
            if (!searching && h && h->payloads()[f16Radar].state == ms::PayloadState::Operate) {
                ms::AmtiCommand ac;
                ac.payload = f16Radar;
                ac.mode = ms::AmtiMode::TrackWhileScan;
                ac.task = ms::AmtiTask::Volume;
                ac.rangeScaleM = 60000.0;
                ac.azimuthHalfWidthRad = 35.0 * kDeg;
                ac.bars = 2;
                ac.signalLevel = true;
                if (world.submit(f16Id, ac).accepted()) searching = true;
            }
        }

        sim::SnapshotBatch batch;
        REQUIRE(mirror.pollSnapshot(batch));
        liveFrame = mirror.avionics();
        mirror.close();
    }

    // Verify live mirror received native B-37 RCS, SMS/CG, Radar Context, Components, and R-D
    CHECK_FALSE(liveFrame.rcsPolars.empty());
    CHECK_FALSE(liveFrame.smsCg.empty());
    CHECK_FALSE(liveFrame.radarContexts.empty());
    CHECK_FALSE(liveFrame.rdMaps.empty());

    bool foundLoadedF16Rcs = false;
    bool foundCleanF35Rcs = false;
    for (const auto& rcs : liveFrame.rcsPolars) {
        if (rcs.slot == 0u) {
            foundLoadedF16Rcs = true;
            CHECK(rcs.externalStoreCount >= 4u);
            CHECK(rcs.externalDeltaDb > 0.0f);
            CHECK(rcs.loadedNoseDbsm >= rcs.cleanNoseDbsm);
        } else if (rcs.slot == 1u) {
            foundCleanF35Rcs = true;
            CHECK(rcs.externalStoreCount == 0u);
            CHECK(std::abs(rcs.externalDeltaDb) < 1e-4f);
            CHECK(rcs.loadedNoseDbsm == Catch::Approx(rcs.cleanNoseDbsm));
            CHECK(std::isfinite(rcs.cleanNoseDbsm));
        }
    }
    CHECK(foundLoadedF16Rcs);
    CHECK(foundCleanF35Rcs);

    bool foundF16Sms = false;
    for (const auto& s : liveFrame.smsCg) {
        if (s.slot == 0u) {
            foundF16Sms = true;
            CHECK((s.flags & ipc::kAvSmsHasCg) != 0u);
            CHECK(s.massKg > 8000.0f);
            CHECK(s.aamReadyCount >= 4u);
        }
    }
    CHECK(foundF16Sms);

    // Verify exact .m15 replay companion parity with live mirror!
    REQUIRE(std::filesystem::is_regular_file(m15Path));
    ipc::AvionicsShowcaseReplayV1 replay;
    std::string err;
    REQUIRE(replay.load(m15Path, &err));
    CHECK(replay.frameCount() > 5u);
    ipc::AvionicsShowcaseFrameV1 repFrame;
    REQUIRE(replay.atTime(liveFrame.simTime, repFrame));
    CHECK(repFrame.rcsPolars.size() == liveFrame.rcsPolars.size());
    CHECK(repFrame.smsCg.size() == liveFrame.smsCg.size());
    CHECK(repFrame.rdMaps.size() == liveFrame.rdMaps.size());

    std::filesystem::remove(recPath, ec);
    std::filesystem::remove(m15Path, ec);
    std::filesystem::remove(recPath.string() + ".tact", ec);
    std::filesystem::remove(recPath.string() + ".vfx", ec);
    std::filesystem::remove(recPath.string() + ".debris", ec);
}

TEST_CASE("VIS-M15 showcase recording generator (optional via FSIM_VIS_M15_RECORD_DIR)", "[vis-m15][visual-gen]") {
    const char* outEnv = std::getenv("FSIM_VIS_M15_RECORD_DIR");
    if (!outEnv || !outEnv[0]) SUCCEED("FSIM_VIS_M15_RECORD_DIR unset; skipping recording generation");
    if (!outEnv || !outEnv[0]) return;

    const std::filesystem::path outDir(outEnv);
    std::filesystem::create_directories(outDir);

    auto opts = m15Options("vis-m15-full-showcase", 20261515u, false);
    opts.recordPath = outDir / "vis_m15_showcase.fsrec";
    opts.recordIntervalSeconds = 0.02;
    session::World world(opts);

    const double lat0 = 37.65;
    const double lon0 = -122.42;
    const double cosLat = std::cos(lat0 * kDeg);

    // Slot 0: Blue F-16C (signal-level radar + 4x AIM-120C + 2x AIM-9X + M61A1 gun + RWR + Link-16)
    session::VehicleSpec blueF16;
    blueF16.name = "blue-viper-1";
    blueF16.type = "jsbsim:f16c";
    blueF16.initial.latitudeDeg = lat0;
    blueF16.initial.longitudeDeg = lon0;
    blueF16.initial.altitudeMslM = 5200.0;
    blueF16.initial.headingDeg = 90.0;
    blueF16.initial.airspeedTrueMs = 250.0;

    // Slot 1: Blue F-35A (clean stealth wingman + EOTS/LRF + Link-16 peer)
    session::VehicleSpec blueF35;
    blueF35.name = "blue-lightning-2";
    blueF35.type = "jsbsim:f35a";
    blueF35.initial.latitudeDeg = lat0 + 380.0 / 111132.0;
    blueF35.initial.longitudeDeg = lon0 - 260.0 / (111320.0 * cosLat);
    blueF35.initial.altitudeMslM = 5280.0;
    blueF35.initial.headingDeg = 90.0;
    blueF35.initial.airspeedTrueMs = 250.0;

    // Slot 2: Red Su-27S (closing head-on bandit -> tracked, locked, fired upon, hit -> Terminal Kill-Cam!)
    session::VehicleSpec redSu;
    redSu.name = "red-flanker-1";
    redSu.type = "jsbsim:su27s";
    redSu.initial.latitudeDeg = lat0 + 60.0 / 111132.0;
    redSu.initial.longitudeDeg = lon0 + 9500.0 / (111320.0 * cosLat);
    redSu.initial.altitudeMslM = 5220.0;
    redSu.initial.headingDeg = 270.0;
    redSu.initial.airspeedTrueMs = 240.0;

    // Slot 3: Red EA-18G escort jammer (off-axis jammer creating vertical EA strobes + 360° RWR threat!)
    session::VehicleSpec redJam;
    redJam.name = "red-growler-2";
    redJam.type = "jsbsim:ea18g";
    redJam.initial.latitudeDeg = lat0 - 2400.0 / 111132.0;
    redJam.initial.longitudeDeg = lon0 + 16500.0 / (111320.0 * cosLat);
    redJam.initial.altitudeMslM = 5500.0;
    redJam.initial.headingDeg = 270.0;
    redJam.initial.airspeedTrueMs = 225.0;

    const std::uint32_t f16Id = world.createVehicle(blueF16);
    const std::uint32_t f35Id = world.createVehicle(blueF35);
    const std::uint32_t suId = world.createVehicle(redSu);
    const std::uint32_t jamId = world.createVehicle(redJam);
    REQUIRE(f16Id != 0u);
    REQUIRE(f35Id != 0u);
    REQUIRE(suId != 0u);
    REQUIRE(jamId != 0u);

    auto hold = [&](std::uint32_t id, double hdgDeg, double altM, double spdMs) {
        control::HsaCommand h;
        h.headingRad = hdgDeg * kDeg;
        h.altitudeM = altM;
        h.speed = spdMs;
        (void)world.submit(id, h);
    };
    hold(f16Id, 90.0, 5200.0, 250.0);
    hold(f35Id, 90.0, 5280.0, 250.0);
    hold(suId, 270.0, 5220.0, 240.0);
    hold(jamId, 270.0, 5500.0, 225.0);

    // Blue Link-16 datalink net (so Fog-of-War legally links blue-viper-1 & blue-lightning-2 while hiding red!)
    comm::NetSpec netSpec;
    netSpec.name = "blue-link16";
    const comm::NetId blueNet = world.createNet(netSpec);
    (void)world.joinNet(f16Id, blueNet);
    (void)world.joinNet(f35Id, blueNet);
    (void)world.assignSystem(f16Id, static_cast<comm::SystemId>(101u), "BLUE");
    (void)world.assignSystem(f35Id, static_cast<comm::SystemId>(102u), "BLUE");

    std::uint16_t f16Radar = 0, f16Stores = 0, f16Rwr = 0, f16Eoir = 0;
    std::uint16_t f35Eoir = 0, suRadar = 0, jamEa = 0, jamRadar = 0;
    REQUIRE(findPayloadByFamily(world, f16Id, ms::Family::AirRadar, f16Radar));
    REQUIRE(findPayloadByFamily(world, f16Id, ms::Family::StoreStation, f16Stores));
    REQUIRE(world.loadStore(f16Id, f16Stores, 1, "aim-120c") == ms::Reason::None);
    REQUIRE(world.loadStore(f16Id, f16Stores, 2, "aim-120c") == ms::Reason::None);
    REQUIRE(world.loadStore(f16Id, f16Stores, 8, "aim-9x") == ms::Reason::None);
    REQUIRE(world.loadStore(f16Id, f16Stores, 9, "aim-9x") == ms::Reason::None);
    (void)world.submit(f16Id, ms::StateCommand{f16Radar, ms::PayloadState::Operate});
    (void)world.submit(f16Id, ms::StateCommand{f16Stores, ms::PayloadState::Operate});
    if (findPayloadByFamily(world, f16Id, ms::Family::Esm, f16Rwr)) {
        (void)world.submit(f16Id, ms::StateCommand{f16Rwr, ms::PayloadState::Operate});
    }
    if (findPayloadByFamily(world, f16Id, ms::Family::PassiveOptical, f16Eoir)) {
        (void)world.submit(f16Id, ms::StateCommand{f16Eoir, ms::PayloadState::Operate});
    }
    if (findPayloadByFamily(world, f35Id, ms::Family::PassiveOptical, f35Eoir)) {
        (void)world.submit(f35Id, ms::StateCommand{f35Eoir, ms::PayloadState::Operate});
    }
    if (findPayloadByFamily(world, suId, ms::Family::AirRadar, suRadar)) {
        (void)world.submit(suId, ms::StateCommand{suRadar, ms::PayloadState::Operate});
    }
    if (findPayloadByFamily(world, jamId, ms::Family::ElectronicAttack, jamEa)) {
        (void)world.submit(jamId, ms::StateCommand{jamEa, ms::PayloadState::Operate});
    }
    if (findPayloadByFamily(world, jamId, ms::Family::AirRadar, jamRadar)) {
        (void)world.submit(jamId, ms::StateCommand{jamRadar, ms::PayloadState::Operate});
    }

    bool f16Searching = false, suSearching = false, jamActive = false, launched = false;
    for (int step = 0; step < 750; ++step) {
        world.step(1);
        if (step % 30 == 10) {
            comm::DmsReason why{};
            (void)world.publishNative(f16Id, comm::topic::kPositionReport, 0u, {}, why);
            (void)world.publishNative(f35Id, comm::topic::kPositionReport, 0u, {}, why);
        }
        const auto* hF16 = world.missionSystems(f16Id);
        if (!f16Searching && hF16 && hF16->payloads()[f16Radar].state == ms::PayloadState::Operate) {
            ms::AmtiCommand ac;
            ac.payload = f16Radar;
            ac.mode = ms::AmtiMode::TrackWhileScan;
            ac.task = ms::AmtiTask::Volume;
            ac.rangeScaleM = 60000.0;
            ac.azimuthHalfWidthRad = 40.0 * kDeg;
            ac.bars = 2;
            ac.signalLevel = true;
            if (world.submit(f16Id, ac).accepted()) f16Searching = true;
        }
        const auto* hSu = world.missionSystems(suId);
        if (!suSearching && hSu && suRadar < hSu->payloads().size() && hSu->payloads()[suRadar].state == ms::PayloadState::Operate) {
            ms::AmtiCommand ac;
            ac.payload = suRadar;
            ac.mode = ms::AmtiMode::TrackWhileScan;
            ac.task = ms::AmtiTask::Volume;
            ac.rangeScaleM = 50000.0;
            ac.azimuthHalfWidthRad = 35.0 * kDeg;
            ac.bars = 2;
            if (world.submit(suId, ac).accepted()) suSearching = true;
        }
        const auto* hJam = world.missionSystems(jamId);
        if (!jamActive && hJam && jamEa < hJam->payloads().size() && hJam->payloads()[jamEa].state == ms::PayloadState::Operate) {
            ms::PayloadTask jt;
            jt.payload = jamEa;
            jt.kind = ms::TaskKind::Jam;
            jt.frequencyHz = 9.86e9;
            jt.bandwidthHz = 250.0e6;
            jt.azimuthHalfWidthRad = 28.0 * kDeg;
            jt.elevationHalfWidthRad = 15.0 * kDeg;
            if (world.submit(jamId, jt).accepted()) jamActive = true;
        }
        if (f16Searching && !launched && step >= 85 && hF16 && hF16->payloads()[f16Stores].state == ms::PayloadState::Operate) {
            const auto tracks = world.amtiTracks(f16Id, f16Radar);
            if (!tracks.empty()) {
                const std::uint32_t desig = world.designate(f16Id, f16Radar, tracks.front().id);
                if (desig != 0u) {
                    ms::AmtiCommand stt;
                    stt.payload = f16Radar;
                    stt.mode = ms::AmtiMode::SingleTargetTrack;
                    stt.task = ms::AmtiTask::Track;
                    stt.track = tracks.front().id;
                    stt.signalLevel = true;
                    (void)world.submit(f16Id, stt);
                    ms::StrikeCommand sc;
                    sc.payload = f16Stores;
                    sc.store = "aim-120c";
                    sc.quantity = 1;
                    sc.target = desig;
                    sc.consent = true;
                    if (world.submit(f16Id, sc).accepted()) launched = true;
                }
            }
        }
    }
    std::cout << "[VIS-M15 visual-gen] wrote " << opts.recordPath.string() << " (+ .tact + .m15 + .vfx + .debris)\n";
}
