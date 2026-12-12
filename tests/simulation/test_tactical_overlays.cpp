// VIS-M14: Tactical & EMSO 3-D Overlays, Fleet Propulsion Extension (B-57/B-59),
// and Replay/Live Sidecar Transport Unit Tests.
// Validates:
//   1. Frozen TacticalOverlayLayoutV1 wire struct sizes, alignment, and strict validators
//   2. TacticalOverlaySegmentV1 wait-free seqlock IPC and .tact companion recorder/replay
//   3. Native World::tacticalOverlayFrame() authority:
//      - Radar scan volumes, STT/TWS tracks, B-37 RCS contrast
//      - EA jammer lobes (EA-18G AN/ALQ-99) and live burn-through pocket reduction
//      - ESM/RWR DF rays and geolocation
//      - Link 16 / DMS packets, Mode 5 IFF, PNT GNSS drift
//      - 5-D launchZoneV2 DLZ/WEZ (Rmax > Rnez > Rmin) and McCoy gun LCOS
//      - B-57 8-engine B-52H independent propulsion telemetry (engines 0..7)
//      - B-59 UH-60 rotorcraft propulsion telemetry
//   4. Optional FSIM_VIS_M14_RECORD_DIR showcase replay generator for 4K desktop-gui acceptance.

#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "mode_flights.h"
#include "simulation/runtime/world/World.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace fsim;
using namespace fsim::modes;

session::WorldOptions tacticalOptions(const char* name, std::uint64_t seed) {
    auto o = options(name);
    o.dt = 1.0 / 100.0;
    o.frameSkip = 2; // 50 Hz
    o.workers = 1;
    o.pinWorkers = false;
    o.publish = false;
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

TEST_CASE("VIS-M14 TacticalOverlayLayoutV1 wire contracts and validators", "[tactical_overlays][vis-m14]") {
    using namespace fsim::ipc;

    static_assert(sizeof(TacticalRadarVolumeWireV1) == 96 && alignof(TacticalRadarVolumeWireV1) == 8);
    static_assert(sizeof(TacticalJammerLobeWireV1) == 96 && alignof(TacticalJammerLobeWireV1) == 8);
    static_assert(sizeof(TacticalEsmRayWireV1) == 96 && alignof(TacticalEsmRayWireV1) == 8);
    static_assert(sizeof(TacticalLinkPulseWireV1) == 80 && alignof(TacticalLinkPulseWireV1) == 8);
    static_assert(sizeof(TacticalWeaponCueWireV1) == 128 && alignof(TacticalWeaponCueWireV1) == 8);
    static_assert(sizeof(TacticalSwathWireV1) == 96 && alignof(TacticalSwathWireV1) == 8);
    static_assert(sizeof(TacticalPropulsionExtWireV1) == 192 && alignof(TacticalPropulsionExtWireV1) == 8);

    TacticalRadarVolumeWireV1 r{};
    CHECK_FALSE(validTacticalRadarV1(r));
    r.vehicleId = 1;
    r.rangeScaleM = 80000.0f;
    r.detectionRangeM = 75000.0f;
    r.burnThroughRangeM = 35000.0f;
    r.azimuthHalfWidthRad = 0.5f;
    r.elevationHalfWidthRad = 0.2f;
    CHECK(validTacticalRadarV1(r));
    r.reserved[0] = 1;
    CHECK_FALSE(validTacticalRadarV1(r));
    r.reserved[0] = 0;
    r.detectionRangeM = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(validTacticalRadarV1(r));

    TacticalJammerLobeWireV1 j{};
    CHECK_FALSE(validTacticalJammerV1(j));
    j.vehicleId = 2;
    j.boresightEcef[0] = 1.0;
    j.rangeM = 90000.0f;
    j.erpDbw = 45.0f;
    j.frequencyGhz = 9.86f;
    j.bandwidthMhz = 40.0f;
    j.halfAngleRad = 0.35f;
    CHECK(validTacticalJammerV1(j));
    j.rangeM = -10.0f;
    CHECK_FALSE(validTacticalJammerV1(j));

    TacticalEsmRayWireV1 e{};
    CHECK_FALSE(validTacticalEsmRayV1(e));
    e.observerVehicleId = 1;
    e.rayDirEcef[1] = 1.0f;
    e.rayLengthM = 45000.0f;
    CHECK(validTacticalEsmRayV1(e));

    TacticalLinkPulseWireV1 l{};
    CHECK_FALSE(validTacticalLinkPulseV1(l));
    l.fromVehicleId = 1;
    l.kind = static_cast<std::uint8_t>(TacticalLinkKindV1::Link16Dms);
    CHECK(validTacticalLinkPulseV1(l));
    l.kind = 99;
    CHECK_FALSE(validTacticalLinkPulseV1(l));

    TacticalWeaponCueWireV1 w{};
    CHECK_FALSE(validTacticalWeaponCueV1(w));
    w.vehicleId = 1;
    w.flags = kTactWeaponHasDlz;
    w.rMaxM = 60000.0f;
    w.rNeM = 28000.0f;
    w.rMinM = 2000.0f;
    CHECK(validTacticalWeaponCueV1(w));

    TacticalSwathWireV1 s{};
    CHECK_FALSE(validTacticalSwathV1(s));
    s.vehicleId = 3;
    s.kind = static_cast<std::uint8_t>(TacticalSwathKindV1::SarSpotlight);
    s.halfWidthM = 2000.0f;
    s.halfLengthM = 2000.0f;
    CHECK(validTacticalSwathV1(s));

    TacticalPropulsionExtWireV1 p{};
    CHECK_FALSE(validTacticalPropulsionExtV1(p));
    p.vehicleId = 4;
    p.engineCount = 8;
    CHECK(validTacticalPropulsionExtV1(p));
    p.engineCount = 9;
    CHECK_FALSE(validTacticalPropulsionExtV1(p));

    static_assert(sizeof(TacticalRadarTrackWireV1) == 64 && alignof(TacticalRadarTrackWireV1) == 8);
    TacticalRadarTrackWireV1 rt{};
    CHECK_FALSE(validTacticalRadarTrackV1(rt));
    rt.vehicleId = 1;
    rt.slot = 0;
    rt.trackId = 7;
    rt.rangeM = 16500.0f;
    rt.flags = kTactTrackConfirmed | kTactTrackDesignated;
    CHECK(validTacticalRadarTrackV1(rt));
    rt.flags = kTactTrackRawPlot | kTactTrackFalseTarget;
    CHECK(validTacticalRadarTrackV1(rt));
    rt.reserved[0] = 1;
    CHECK_FALSE(validTacticalRadarTrackV1(rt));

    static_assert(sizeof(TacticalDircmBeamWireV1) == 80 && alignof(TacticalDircmBeamWireV1) == 8);
    TacticalDircmBeamWireV1 db{};
    CHECK_FALSE(validTacticalDircmBeamV1(db));
    db.vehicleId = 7;
    db.slot = 2;
    db.aimDirEcef[0] = 1.0;
    db.halfDivergenceRad = 0.0018f;
    db.rangeM = 3500.0f;
    db.powerW = 12.0f;
    db.wavelengthUm = 4.15f;
    db.passbandNm = 900.0f;
    CHECK(validTacticalDircmBeamV1(db));
    db.wavelengthUm = 0.0f;
    CHECK_FALSE(validTacticalDircmBeamV1(db));
    db.wavelengthUm = 4.15f;
    db.reserved[0] = 1;
    CHECK_FALSE(validTacticalDircmBeamV1(db));
}

TEST_CASE("VIS-M14 TacticalOverlaySegmentV1 live seqlock IPC and .tact replay roundtrip", "[tactical_overlays][vis-m14]") {
    using namespace fsim::ipc;

    TacticalOverlayFrameV1 f0;
    f0.simTime = 1.0;
    {
        TacticalRadarVolumeWireV1 r{};
        r.vehicleId = 1;
        r.slot = 0;
        r.rangeScaleM = 80000.0f;
        r.detectionRangeM = 72000.0f;
        r.burnThroughRangeM = 24000.0f;
        r.jammerRatioDb = 18.5f;
        r.azimuthHalfWidthRad = 0.5f;
        r.elevationHalfWidthRad = 0.2f;
        r.flags = kTactRadarSearching | kTactRadarJammed;
        f0.radars.push_back(r);

        TacticalJammerLobeWireV1 j{};
        j.vehicleId = 2;
        j.slot = 1;
        j.boresightEcef[0] = 1.0;
        j.rangeM = 85000.0f;
        j.erpDbw = 45.0f;
        j.frequencyGhz = 9.86f;
        j.bandwidthMhz = 40.0f;
        j.halfAngleRad = 0.35f;
        f0.jammers.push_back(j);

        TacticalEsmRayWireV1 e{};
        e.observerVehicleId = 1;
        e.observerSlot = 0;
        e.rayDirEcef[0] = 0.7071f;
        e.rayDirEcef[1] = 0.7071f;
        e.rayLengthM = 35000.0f;
        e.flags = kTactEsmHasGeo | kTactEsmWarning;
        e.crlbCep50M = 420.0f;
        e.crlbVertM = 180.0f;
        f0.esmRays.push_back(e);

        TacticalLinkPulseWireV1 l{};
        l.fromVehicleId = 1;
        l.toVehicleId = 2;
        l.kind = static_cast<std::uint8_t>(TacticalLinkKindV1::Mode5IffReply);
        l.ageS = 0.5f;
        l.durationS = 2.0f;
        f0.links.push_back(l);

        TacticalWeaponCueWireV1 w{};
        w.vehicleId = 1;
        w.slot = 0;
        w.flags = kTactWeaponHasDlz | kTactWeaponHasLcos;
        w.rMaxM = 62000.0f;
        w.rNeM = 31000.0f;
        w.rMinM = 1800.0f;
        f0.weapons.push_back(w);

        TacticalSwathWireV1 sw{};
        sw.vehicleId = 1;
        sw.kind = static_cast<std::uint8_t>(TacticalSwathKindV1::SarSpotlight);
        sw.halfWidthM = 2000.0f;
        sw.halfLengthM = 2000.0f;
        sw.metricDb = -26.0f;
        f0.swaths.push_back(sw);

        TacticalPropulsionExtWireV1 pr{};
        pr.vehicleId = 5;
        pr.slot = 4;
        pr.engineCount = 8;
        for (int i = 0; i < 8; ++i) {
            pr.engineN2[i] = 90.0f + static_cast<float>(i);
            pr.thrustN[i] = 52000.0f;
        }
        f0.propulsion.push_back(pr);

        TacticalRadarTrackWireV1 rtConfirmed{};
        rtConfirmed.vehicleId = 1;
        rtConfirmed.slot = 0;
        rtConfirmed.trackId = 42;
        rtConfirmed.positionEcef[0] = -2700000.0;
        rtConfirmed.positionEcef[1] = -4260000.0;
        rtConfirmed.positionEcef[2] = 3890000.0;
        rtConfirmed.rangeM = 15200.0f;
        rtConfirmed.flags = kTactTrackConfirmed | kTactTrackDesignated;
        f0.radarTracks.push_back(rtConfirmed);

        TacticalRadarTrackWireV1 rtFalse{};
        rtFalse.vehicleId = 1;
        rtFalse.slot = 0;
        rtFalse.trackId = 0;
        rtFalse.positionEcef[0] = -2701200.0;
        rtFalse.positionEcef[1] = -4259500.0;
        rtFalse.positionEcef[2] = 3890400.0;
        rtFalse.rangeM = 14800.0f;
        rtFalse.snrDb = 16.5f;
        rtFalse.flags = kTactTrackRawPlot | kTactTrackFalseTarget;
        f0.radarTracks.push_back(rtFalse);

        TacticalDircmBeamWireV1 dircm{};
        dircm.vehicleId = 5;
        dircm.slot = 4;
        dircm.originEcef[0] = -2700000.0;
        dircm.originEcef[1] = -4260000.0;
        dircm.originEcef[2] = 3890000.0;
        dircm.aimDirEcef[0] = 1.0;
        dircm.halfDivergenceRad = 0.002f;
        dircm.rangeM = 4200.0f;
        dircm.powerW = 14.0f;
        dircm.wavelengthUm = 4.15f;
        dircm.passbandNm = 900.0f;
        f0.dircmBeams.push_back(dircm);
    }

    TacticalOverlayFrameV1 f1 = f0;
    f1.simTime = 1.5;
    f1.radars[0].burnThroughRangeM = 28000.0f;

    // 1. Live triple-buffered shared memory seqlock roundtrip
    const std::string worldName = "vis_m14_tact_unit_test";
    TacticalOverlaySegmentV1 writer, reader;
    REQUIRE(writer.create(worldName, 9911u, 1u));
    REQUIRE(reader.open(worldName, 9911u, 1u));
    REQUIRE(writer.publish(12u, f0));
    TacticalOverlayFrameV1 got;
    REQUIRE(reader.read(12u, got));
    REQUIRE(got.radars.size() == 1u);
    CHECK(got.radars[0].jammerRatioDb == Catch::Approx(18.5f));
    REQUIRE(got.jammers.size() == 1u);
    REQUIRE(got.esmRays.size() == 1u);
    CHECK(got.esmRays[0].crlbCep50M == Catch::Approx(420.0f));
    REQUIRE(got.links.size() == 1u);
    REQUIRE(got.weapons.size() == 1u);
    REQUIRE(got.swaths.size() == 1u);
    REQUIRE(got.propulsion.size() == 1u);
    CHECK(got.propulsion[0].engineCount == 8u);
    CHECK(got.propulsion[0].engineN2[7] == Catch::Approx(97.0f));
    REQUIRE(got.dircmBeams.size() == 1u);
    CHECK(got.dircmBeams[0].wavelengthUm == Catch::Approx(4.15f));
    CHECK(got.dircmBeams[0].powerW == Catch::Approx(14.0f));
    REQUIRE(got.radarTracks.size() == 2u);
    CHECK((got.radarTracks[1].flags & kTactTrackFalseTarget) != 0u);
    reader.close();
    writer.close();

    // 2. Lazy .tact companion recorder & replay roundtrip
    const auto tmpPath = std::filesystem::temp_directory_path() / "fsim_vis_m14_test.tact";
    {
        TacticalOverlayRecorderV1 rec;
        REQUIRE(rec.open(tmpPath));
        REQUIRE(rec.write(f0));
        REQUIRE(rec.write(f1));
        rec.close();
    }
    TacticalOverlayReplayV1 rep;
    std::string err;
    REQUIRE(rep.load(tmpPath, &err));
    CHECK(rep.frameCount() == 2u);
    TacticalOverlayFrameV1 sampled;
    REQUIRE(rep.atTime(1.25, sampled));
    CHECK(sampled.simTime == Catch::Approx(1.0));
    CHECK(sampled.radars[0].burnThroughRangeM == Catch::Approx(24000.0f));
    REQUIRE(sampled.radarTracks.size() == 2u);
    CHECK(sampled.radarTracks[0].trackId == 42u);
    CHECK((sampled.radarTracks[0].flags & kTactTrackDesignated) != 0u);
    CHECK((sampled.radarTracks[1].flags & kTactTrackFalseTarget) != 0u);
    CHECK(sampled.radarTracks[1].snrDb == Catch::Approx(16.5f));
    REQUIRE(sampled.dircmBeams.size() == 1u);
    CHECK(sampled.dircmBeams[0].wavelengthUm == Catch::Approx(4.15f));
    CHECK(sampled.dircmBeams[0].powerW == Catch::Approx(14.0f));
    REQUIRE(rep.atTime(1.55, sampled));
    CHECK(sampled.simTime == Catch::Approx(1.5));
    CHECK(sampled.radars[0].burnThroughRangeM == Catch::Approx(28000.0f));

    std::error_code ec;
    std::filesystem::remove(tmpPath, ec);
}

TEST_CASE("VIS-M14 native World publishes EMSO overlays (Radar, EA Burn-Through, ESM, Weapons) and B-57/B-59 propulsion", "[tactical_overlays][vis-m14]") {
    // --- A. Native EMSO scene: F-16C radar + AIM-120C DLZ + M61A1 gun LCOS vs EA-18G Growler spot jammer ---
    {
        session::World world(tacticalOptions("vis-m14-emso", 20261401u));
        const double lat0 = 37.65;
        const double lon0 = -122.42;
        const double cosLat = std::cos(lat0 * kDeg);

        session::VehicleSpec blueSpec;
        blueSpec.name = "viper-1";
        blueSpec.type = "jsbsim:f16c";
        blueSpec.initial.latitudeDeg = lat0;
        blueSpec.initial.longitudeDeg = lon0;
        blueSpec.initial.altitudeMslM = 5500.0;
        blueSpec.initial.headingDeg = 90.0;
        blueSpec.initial.airspeedTrueMs = 240.0;

        session::VehicleSpec growlerSpec = blueSpec;
        growlerSpec.name = "growler-red";
        growlerSpec.type = "jsbsim:ea18g";
        growlerSpec.initial.longitudeDeg = lon0 + 16000.0 / (111320.0 * cosLat);
        growlerSpec.initial.headingDeg = 270.0;

        const std::uint32_t viper = world.createVehicle(blueSpec);
        const std::uint32_t growler = world.createVehicle(growlerSpec);
        REQUIRE(viper != 0u);
        REQUIRE(growler != 0u);

        // Hold level head-on flight during payload warmup so Growler's directional jammer & Viper's radar stay aligned.
        {
            control::HsaCommand hBlue;
            hBlue.headingRad = 90.0 * kDeg;
            hBlue.altitudeM = 5500.0;
            hBlue.speed = 240.0;
            (void)world.submit(viper, hBlue);
            control::HsaCommand hRed;
            hRed.headingRad = 270.0 * kDeg;
            hRed.altitudeM = 5500.0;
            hRed.speed = 240.0;
            (void)world.submit(growler, hRed);
        }

        std::uint16_t radarIdx = 0, rwrIdx = 0, gunIdx = 0, storesIdx = 0, jamIdx = 0;
        REQUIRE(findPayloadByFamily(world, viper, ms::Family::AirRadar, radarIdx));
        REQUIRE(findPayloadByFamily(world, viper, ms::Family::Esm, rwrIdx));
        REQUIRE(findPayloadByFamily(world, viper, ms::Family::Gun, gunIdx));
        REQUIRE(findPayloadByFamily(world, viper, ms::Family::StoreStation, storesIdx));
        REQUIRE(findPayloadByFamily(world, growler, ms::Family::ElectronicAttack, jamIdx));
        REQUIRE(world.loadStore(viper, storesIdx, 1, "aim-120c") == ms::Reason::None);

        // Warm all payloads concurrently so head-on range stays inside AN/ALR-56M RWR sensitivity (-60 dBm).
        REQUIRE(world.submit(viper, ms::StateCommand{radarIdx, ms::PayloadState::Operate}).accepted());
        REQUIRE(world.submit(viper, ms::StateCommand{rwrIdx, ms::PayloadState::Operate}).accepted());
        REQUIRE(world.submit(viper, ms::StateCommand{gunIdx, ms::PayloadState::Operate}).accepted());
        REQUIRE(world.submit(viper, ms::StateCommand{storesIdx, ms::PayloadState::Operate}).accepted());
        REQUIRE(world.submit(growler, ms::StateCommand{jamIdx, ms::PayloadState::Operate}).accepted());
        for (int i = 0; i < 600; ++i) {
            const auto* hv = world.missionSystems(viper);
            const auto* hg = world.missionSystems(growler);
            REQUIRE(hv != nullptr);
            REQUIRE(hg != nullptr);
            if (hv->payloads()[radarIdx].state == ms::PayloadState::Operate &&
                hv->payloads()[rwrIdx].state == ms::PayloadState::Operate &&
                hv->payloads()[gunIdx].state == ms::PayloadState::Operate &&
                hv->payloads()[storesIdx].state == ms::PayloadState::Operate &&
                hg->payloads()[jamIdx].state == ms::PayloadState::Operate) {
                break;
            }
            world.step(1);
        }
        REQUIRE(world.missionSystems(viper)->payloads()[radarIdx].state == ms::PayloadState::Operate);
        REQUIRE(world.missionSystems(viper)->payloads()[rwrIdx].state == ms::PayloadState::Operate);
        REQUIRE(world.missionSystems(growler)->payloads()[jamIdx].state == ms::PayloadState::Operate);

        // Start TWS scan on Viper
        ms::AmtiCommand search;
        search.payload = radarIdx;
        search.mode = ms::AmtiMode::TrackWhileScan;
        search.task = ms::AmtiTask::Volume;
        search.rangeScaleM = 80000.0;
        search.azimuthHalfWidthRad = 25.0 * kDeg;
        search.bars = 2;
        REQUIRE(world.submit(viper, search).accepted());
        world.step(50);

        const auto cleanFrame = world.tacticalOverlayFrame();
        REQUIRE_FALSE(cleanFrame.radars.empty());
        const ipc::TacticalRadarVolumeWireV1* cleanRadar = nullptr;
        for (const auto& r : cleanFrame.radars) {
            if (r.vehicleId == viper) cleanRadar = &r;
        }
        REQUIRE(cleanRadar != nullptr);
        CHECK(ipc::validTacticalRadarV1(*cleanRadar));
        CHECK(cleanRadar->detectionRangeM > 15000.0f);
        CHECK(cleanRadar->jammerRatioDb == Catch::Approx(0.0f).margin(0.1f));

        // Verify 5-D launchZoneV2 DLZ + McCoy gun LCOS once TWS detects Growler!
        const ipc::TacticalWeaponCueWireV1* cleanWpn = nullptr;
        for (const auto& w : cleanFrame.weapons) {
            if (w.vehicleId == viper) cleanWpn = &w;
        }
        REQUIRE(cleanWpn != nullptr);
        CHECK(ipc::validTacticalWeaponCueV1(*cleanWpn));
        CHECK((cleanWpn->flags & ipc::kTactWeaponHasLcos) != 0u);
        if ((cleanWpn->flags & ipc::kTactWeaponHasDlz) != 0u) {
            CHECK(cleanWpn->rMaxM > cleanWpn->rNeM);
            CHECK(cleanWpn->rNeM > cleanWpn->rMinM);
            CHECK(cleanWpn->rMinM > 0.0f);
        }

        // Now turn on EA-18G AN/ALQ-99 spot noise jamming right in AN/APG-68 X-band (9.86 GHz)!
        ms::PayloadTask jam;
        jam.payload = jamIdx;
        jam.kind = ms::TaskKind::Jam;
        jam.frequencyHz = 9.86e9;
        jam.bandwidthHz = 40e6;
        jam.azimuthCentreRad = 0.0;
        jam.elevationCentreRad = 0.0;
        jam.azimuthHalfWidthRad = 25.0 * kDeg;
        jam.elevationHalfWidthRad = 15.0 * kDeg;
        REQUIRE(world.submit(growler, jam).accepted());
        world.step(80);

        const auto jammedFrame = world.tacticalOverlayFrame();
        REQUIRE_FALSE(jammedFrame.jammers.empty());
        CHECK(ipc::validTacticalJammerV1(jammedFrame.jammers.front()));
        CHECK(jammedFrame.jammers.front().vehicleId == growler);
        CHECK(jammedFrame.jammers.front().erpDbw > 20.0f);

        const ipc::TacticalRadarVolumeWireV1* jammedRadar = nullptr;
        for (const auto& r : jammedFrame.radars) {
            if (r.vehicleId == viper) jammedRadar = &r;
        }
        REQUIRE(jammedRadar != nullptr);
        CHECK((jammedRadar->flags & ipc::kTactRadarJammed) != 0u);
        CHECK(jammedRadar->jammerRatioDb > 1.0f);
        CHECK(jammedRadar->burnThroughRangeM < jammedRadar->detectionRangeM);

        // ESM receiver on Viper detects Growler's active jamming emission and produces a DF ray!
        CHECK_FALSE(jammedFrame.esmRays.empty());
        bool sawJamStrobe = false;
        for (const auto& ray : jammedFrame.esmRays) {
            CHECK(ipc::validTacticalEsmRayV1(ray));
            if (ray.observerVehicleId == viper && ray.emitterMode == static_cast<std::uint8_t>(ms::EmitterMode::Jammer))
                sawJamStrobe = true;
        }
        CHECK(sawJamStrobe);
    }

    // --- B. Native B-57 (8-engine B-52H) & B-59 (UH-60 rotorcraft) propulsion sidecar ---
    {
        session::World world(tacticalOptions("vis-m14-fleet", 20261402u));

        session::VehicleSpec b52Spec;
        b52Spec.name = "buff-1";
        b52Spec.type = "jsbsim:b52h";
        b52Spec.initial.latitudeDeg = 37.65;
        b52Spec.initial.longitudeDeg = -122.42;
        b52Spec.initial.altitudeMslM = 8500.0;
        b52Spec.initial.headingDeg = 90.0;
        b52Spec.initial.airspeedTrueMs = 230.0;

        session::VehicleSpec uh60Spec;
        uh60Spec.name = "hawk-1";
        uh60Spec.type = "jsbsim:uh60";
        uh60Spec.initial.latitudeDeg = 37.66;
        uh60Spec.initial.longitudeDeg = -122.42;
        uh60Spec.initial.altitudeMslM = 120.0;
        uh60Spec.initial.headingDeg = 90.0;
        uh60Spec.initial.airspeedTrueMs = 15.0;

        const std::uint32_t b52 = world.createVehicle(b52Spec);
        const std::uint32_t uh60 = world.createVehicle(uh60Spec);
        REQUIRE(b52 != 0u);
        REQUIRE(uh60 != 0u);

        world.step(10);
        const auto frame = world.tacticalOverlayFrame();
        const ipc::TacticalPropulsionExtWireV1* b52Prop = nullptr;
        const ipc::TacticalPropulsionExtWireV1* uh60Prop = nullptr;
        for (const auto& p : frame.propulsion) {
            CHECK(ipc::validTacticalPropulsionExtV1(p));
            if (p.vehicleId == b52) b52Prop = &p;
            if (p.vehicleId == uh60) uh60Prop = &p;
        }
        REQUIRE(b52Prop != nullptr);
        CHECK(b52Prop->engineCount == 8u);
        CHECK((b52Prop->flags & (ipc::kTactPropRotorcraft | ipc::kTactPropPropeller)) == 0u);
        for (int e = 0; e < 8; ++e) {
            CHECK(b52Prop->engineN2[e] > 20.0f);
            CHECK(b52Prop->thrustN[e] > 0.0f);
        }

        REQUIRE(uh60Prop != nullptr);
        CHECK((uh60Prop->flags & ipc::kTactPropRotorcraft) != 0u);
        CHECK(uh60Prop->rotorRadiusM == Catch::Approx(8.18f).margin(0.05f));
        CHECK(uh60Prop->engineCount >= 1u);
    }

    // --- C. Guided missile in-flight seeker volume (kTactRadarSeeker) + launcher support link ---
    {
        session::World world(tacticalOptions("vis-m14-missile-seeker", 20261403u));
        const double lat0 = 37.65;
        const double lon0 = -122.42;
        const double cosLat = std::cos(lat0 * kDeg);

        session::VehicleSpec blueSpec;
        blueSpec.name = "viper-1";
        blueSpec.type = "jsbsim:f16c";
        blueSpec.initial.latitudeDeg = lat0;
        blueSpec.initial.longitudeDeg = lon0;
        blueSpec.initial.altitudeMslM = 5500.0;
        blueSpec.initial.headingDeg = 90.0;
        blueSpec.initial.airspeedTrueMs = 260.0;

        session::VehicleSpec redSpec = blueSpec;
        redSpec.name = "bandit-red";
        redSpec.initial.longitudeDeg = lon0 + 16000.0 / (111320.0 * cosLat);
        redSpec.initial.headingDeg = 270.0;
        redSpec.initial.airspeedTrueMs = 240.0;

        const std::uint32_t blue = world.createVehicle(blueSpec);
        const std::uint32_t red = world.createVehicle(redSpec);
        REQUIRE(blue != 0u);
        REQUIRE(red != 0u);

        std::uint16_t radarIdx = 0, storesIdx = 0;
        REQUIRE(findPayloadByFamily(world, blue, ms::Family::AirRadar, radarIdx));
        REQUIRE(findPayloadByFamily(world, blue, ms::Family::StoreStation, storesIdx));
        REQUIRE(world.loadStore(blue, storesIdx, 1, "aim-120c") == ms::Reason::None);
        REQUIRE(world.submit(blue, ms::StateCommand{radarIdx, ms::PayloadState::Operate}).accepted());
        REQUIRE(world.submit(blue, ms::StateCommand{storesIdx, ms::PayloadState::Operate}).accepted());

        bool searching = false, launched = false;
        bool sawSeekerVolume = false;
        bool sawSupportLink = false;
        for (int step = 0; step < 360; ++step) {
            world.step(1);
            const auto* host = world.missionSystems(blue);
            if (!searching && host && host->payloads()[radarIdx].state == ms::PayloadState::Operate) {
                ms::AmtiCommand ac;
                ac.payload = radarIdx;
                ac.mode = ms::AmtiMode::TrackWhileScan;
                ac.task = ms::AmtiTask::Volume;
                ac.rangeScaleM = 50000.0;
                ac.azimuthHalfWidthRad = 30.0 * kDeg;
                ac.bars = 2;
                if (world.submit(blue, ac).accepted()) searching = true;
            }
            if (!launched && searching && step >= 60 && host && host->payloads()[storesIdx].state == ms::PayloadState::Operate) {
                const auto tracks = world.amtiTracks(blue, radarIdx);
                if (!tracks.empty()) {
                    const std::uint32_t desig = world.designate(blue, radarIdx, tracks.front().id);
                    if (desig != 0u) {
                        ms::StrikeCommand sc;
                        sc.payload = storesIdx;
                        sc.store = "aim-120c";
                        sc.quantity = 1;
                        sc.target = desig;
                        sc.consent = true;
                        if (world.submit(blue, sc).accepted()) launched = true;
                    }
                }
            }
            if (launched && (step % 15 == 0)) {
                const auto frame = world.tacticalOverlayFrame();
                for (const auto& r : frame.radars) {
                    if ((r.flags & ipc::kTactRadarSeeker) != 0u) {
                        CHECK(ipc::validTacticalRadarV1(r));
                        CHECK(r.vehicleId != blue);
                        CHECK(r.vehicleId != red);
                        CHECK(r.mode == 1u); // ActiveRadar
                        CHECK(r.azimuthHalfWidthRad > 0.3f);
                        CHECK(r.elevationHalfWidthRad > 0.01f);
                        CHECK(r.detectionRangeM > 5000.0f);
                        sawSeekerVolume = true;
                    }
                }
                for (const auto& lk : frame.links) {
                    if (lk.fromVehicleId == blue && lk.toVehicleId != blue && lk.toVehicleId != red &&
                        lk.kind == static_cast<std::uint8_t>(ipc::TacticalLinkKindV1::Link16Dms)) {
                        CHECK(ipc::validTacticalLinkPulseV1(lk));
                        sawSupportLink = true;
                    }
                }
                if (sawSeekerVolume && sawSupportLink) break;
            }
        }
        CHECK(launched);
        CHECK(sawSeekerVolume);
        CHECK(sawSupportLink);
    }
}

TEST_CASE("VIS-M14 4K visual acceptance showcase replay generator", "[tactical_overlays][vis-m14][visual-gen]") {
    const char* outEnv = std::getenv("FSIM_VIS_M14_RECORD_DIR");
    if (!outEnv || !outEnv[0]) return;

    const std::filesystem::path outDir(outEnv);
    std::filesystem::create_directories(outDir);

    // Showcase 1: Rich EMSO + Multi-Camera + PiP Combat Scenario (.fsrec + .tact + .vfx + .debris)
    {
        auto opts = tacticalOptions("vis-m14-emso-showcase", 20261410u);
        opts.recordPath = outDir / "emso_tactical_showcase.fsrec";
        opts.recordIntervalSeconds = 0.02;
        session::World world(opts);
        world.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        const double lat0 = 37.65;
        const double lon0 = -122.42;
        const double cosLat = std::cos(lat0 * kDeg);

        session::VehicleSpec blue1;
        blue1.name = "viper-1";
        blue1.type = "jsbsim:f16c";
        blue1.initial.latitudeDeg = lat0;
        blue1.initial.longitudeDeg = lon0;
        blue1.initial.altitudeMslM = 4800.0;
        blue1.initial.headingDeg = 90.0;
        blue1.initial.airspeedTrueMs = 260.0;

        session::VehicleSpec blue2 = blue1;
        blue2.name = "viper-2";
        blue2.initial.latitudeDeg = lat0 + 600.0 / 111132.0;
        blue2.initial.longitudeDeg = lon0 - 400.0 / (111320.0 * cosLat);

        session::VehicleSpec growler = blue1;
        growler.name = "growler-red";
        growler.type = "jsbsim:ea18g";
        growler.initial.longitudeDeg = lon0 + 18500.0 / (111320.0 * cosLat);
        growler.initial.latitudeDeg = lat0 + 300.0 / 111132.0;
        growler.initial.altitudeMslM = 5000.0;
        growler.initial.headingDeg = 270.0;
        growler.initial.airspeedTrueMs = 235.0;

        session::VehicleSpec bandit = blue1;
        bandit.name = "bandit-red";
        bandit.type = "jsbsim:f16c";
        bandit.initial.longitudeDeg = lon0 + 14500.0 / (111320.0 * cosLat);
        bandit.initial.latitudeDeg = lat0 - 200.0 / 111132.0;
        bandit.initial.altitudeMslM = 4850.0;
        bandit.initial.headingDeg = 270.0;
        bandit.initial.airspeedTrueMs = 240.0;

        const std::uint32_t b1 = world.createVehicle(blue1);
        const std::uint32_t b2 = world.createVehicle(blue2);
        const std::uint32_t gr = world.createVehicle(growler);
        const std::uint32_t br = world.createVehicle(bandit);
        REQUIRE(b1 != 0u);
        REQUIRE(b2 != 0u);
        REQUIRE(gr != 0u);
        REQUIRE(br != 0u);

        auto holdHsa = [&](std::uint32_t id, double hdgDeg, double altM, double spdMs) {
            control::HsaCommand h;
            h.headingRad = hdgDeg * kDeg;
            h.altitudeM = altM;
            h.speed = spdMs;
            (void)world.submit(id, h);
        };
        holdHsa(b1, 90.0, 4800.0, 260.0);
        holdHsa(b2, 90.0, 4800.0, 260.0);
        holdHsa(gr, 270.0, 5000.0, 235.0);
        holdHsa(br, 270.0, 4850.0, 240.0);

        std::uint16_t b1Radar = 0, b1Rwr = 0, b1Gun = 0, b1Stores = 0, grJam = 0, grEsm = 0, brRadar = 0, brCm = 0;
        REQUIRE(findPayloadByFamily(world, b1, ms::Family::AirRadar, b1Radar));
        REQUIRE(findPayloadByFamily(world, b1, ms::Family::Esm, b1Rwr));
        REQUIRE(findPayloadByFamily(world, b1, ms::Family::Gun, b1Gun));
        REQUIRE(findPayloadByFamily(world, b1, ms::Family::StoreStation, b1Stores));
        REQUIRE(findPayloadByFamily(world, gr, ms::Family::ElectronicAttack, grJam));
        const bool hasGrEsm = findPayloadByFamily(world, gr, ms::Family::Esm, grEsm);
        REQUIRE(findPayloadByFamily(world, br, ms::Family::AirRadar, brRadar));
        REQUIRE(findPayloadByFamily(world, br, ms::Family::Countermeasures, brCm));

        REQUIRE(world.loadStore(b1, b1Stores, 1, "aim-120c") == ms::Reason::None);
        REQUIRE(world.loadStore(b1, b1Stores, 9, "aim-120c") == ms::Reason::None);

        (void)world.submit(b1, ms::StateCommand{b1Radar, ms::PayloadState::Operate});
        (void)world.submit(b1, ms::StateCommand{b1Rwr, ms::PayloadState::Operate});
        (void)world.submit(b1, ms::StateCommand{b1Gun, ms::PayloadState::Operate});
        (void)world.submit(b1, ms::StateCommand{b1Stores, ms::PayloadState::Operate});
        (void)world.submit(gr, ms::StateCommand{grJam, ms::PayloadState::Operate});
        if (hasGrEsm) (void)world.submit(gr, ms::StateCommand{grEsm, ms::PayloadState::Operate});
        (void)world.submit(br, ms::StateCommand{brRadar, ms::PayloadState::Operate});
        (void)world.submit(br, ms::StateCommand{brCm, ms::PayloadState::Operate});

        bool b1Searching = false, brSearching = false, jamming = false, launched = false;
        for (int step = 0; step < 900; ++step) {
            world.step(1);
            const auto* h1 = world.missionSystems(b1);
            const auto* hg = world.missionSystems(gr);
            const auto* hb = world.missionSystems(br);
            if (!b1Searching && h1 && h1->payloads()[b1Radar].state == ms::PayloadState::Operate) {
                ms::AmtiCommand ac;
                ac.payload = b1Radar;
                ac.mode = ms::AmtiMode::TrackWhileScan;
                ac.task = ms::AmtiTask::Volume;
                ac.rangeScaleM = 50000.0;
                ac.azimuthHalfWidthRad = 30.0 * kDeg;
                ac.bars = 2;
                if (world.submit(b1, ac).accepted()) b1Searching = true;
            }
            if (!brSearching && hb && hb->payloads()[brRadar].state == ms::PayloadState::Operate) {
                ms::AmtiCommand ac;
                ac.payload = brRadar;
                ac.mode = ms::AmtiMode::TrackWhileScan;
                ac.task = ms::AmtiTask::Volume;
                ac.rangeScaleM = 50000.0;
                ac.azimuthHalfWidthRad = 25.0 * kDeg;
                ac.bars = 2;
                if (world.submit(br, ac).accepted()) brSearching = true;
            }
            if (!jamming && step >= 260 && hg && hg->payloads()[grJam].state == ms::PayloadState::Operate) {
                ms::PayloadTask jt;
                jt.payload = grJam;
                jt.kind = ms::TaskKind::Jam;
                jt.frequencyHz = 9.86e9;
                jt.bandwidthHz = 40e6;
                jt.azimuthHalfWidthRad = 25.0 * kDeg;
                jt.elevationHalfWidthRad = 15.0 * kDeg;
                if (world.submit(gr, jt).accepted()) jamming = true;
            }
            if (!launched && step >= 180 && b1Searching && h1 && h1->payloads()[b1Stores].state == ms::PayloadState::Operate) {
                const auto tracks = world.amtiTracks(b1, b1Radar);
                if (!tracks.empty()) {
                    const std::uint32_t desig = world.designate(b1, b1Radar, tracks.front().id);
                    if (desig != 0u) {
                        ms::StrikeCommand sc;
                        sc.payload = b1Stores;
                        sc.store = "aim-120c";
                        sc.quantity = 1;
                        sc.target = desig;
                        sc.consent = true;
                        if (world.submit(b1, sc).accepted()) launched = true;
                    }
                }
            }
            if (launched && (step % 35 == 0)) (void)world.dispense(br, (step % 70) == 0);
        }
        std::cout << "[VIS-M14 visual-gen] wrote " << opts.recordPath.string() << " (+ .tact + .vfx + .debris)\n";
    }

    // Showcase 2: Fleet VFX Parity (B-52H 8 engines, UH-60 low hover downwash + tips + exhaust haze, C-130J 4-prop)
    {
        auto opts = tacticalOptions("vis-m14-fleet-showcase", 20261411u);
        opts.recordPath = outDir / "fleet_vfx_parity.fsrec";
        opts.recordIntervalSeconds = 0.02;
        session::World world(opts);
        sim::EnvironmentState env = world.environment();
        env.humidity = 0.88;
        world.setEnvironment(env);

        session::VehicleSpec uh60;
        uh60.name = "uh60-hover";
        uh60.type = "jsbsim:uh60";
        uh60.initial.latitudeDeg = 37.62;
        uh60.initial.longitudeDeg = -122.38;
        uh60.initial.altitudeMslM = 12.0;
        uh60.initial.headingDeg = 90.0;
        uh60.initial.airspeedTrueMs = 8.0;

        session::VehicleSpec b52;
        b52.name = "b52h-8eng";
        b52.type = "jsbsim:b52h";
        b52.initial.latitudeDeg = 37.622;
        b52.initial.longitudeDeg = -122.38;
        b52.initial.altitudeMslM = 10200.0;
        b52.initial.headingDeg = 90.0;
        b52.initial.airspeedTrueMs = 235.0;

        session::VehicleSpec c130;
        c130.name = "c130j-prop";
        c130.type = "jsbsim:c130j";
        c130.initial.latitudeDeg = 37.624;
        c130.initial.longitudeDeg = -122.38;
        c130.initial.altitudeMslM = 1200.0;
        c130.initial.headingDeg = 90.0;
        c130.initial.airspeedTrueMs = 135.0;

        const std::uint32_t uId = world.createVehicle(uh60);
        const std::uint32_t bId = world.createVehicle(b52);
        const std::uint32_t cId = world.createVehicle(c130);
        REQUIRE(uId != 0u);
        REQUIRE(bId != 0u);
        REQUIRE(cId != 0u);

        auto hold = [&](std::uint32_t id, double altM, double spdMs) {
            control::HsaCommand h;
            h.headingRad = 90.0 * kDeg;
            h.altitudeM = altM;
            h.speed = spdMs;
            (void)world.submit(id, h);
        };
        hold(uId, 12.0, 8.0);
        hold(bId, 10200.0, 235.0);
        hold(cId, 1200.0, 135.0);

        for (int step = 0; step < 300; ++step) world.step(1);
        std::cout << "[VIS-M14 visual-gen] wrote " << opts.recordPath.string() << " (+ .tact)\n";
    }

    // Showcase 3: High-altitude Su-27S @ 7,600 m (cirrus shell above cumulus deck) + R-27ET IR launch
    // (direct reproduction of cloud-occlusion bug + thermal IR missile 3-D seeker zone!)
    {
        auto opts = tacticalOptions("vis-m14-cloud-su27-r27et", 20261412u);
        opts.recordPath = outDir / "cloud_su27_r27et_7600m.fsrec";
        opts.recordIntervalSeconds = 0.02;
        session::World world(opts);

        const double lat0 = 37.65;
        const double lon0 = -122.42;
        const double cosLat = std::cos(lat0 * kDeg);

        session::VehicleSpec su;
        su.name = "su27s_r-27et";
        su.type = "jsbsim:su27s";
        su.initial.latitudeDeg = lat0;
        su.initial.longitudeDeg = lon0;
        su.initial.altitudeMslM = 7650.0; // Right inside the 7,500-8,000 m cirrus shell above the 1,500-2,950 m cumulus deck!
        su.initial.headingDeg = 90.0;
        su.initial.airspeedTrueMs = 265.0;

        session::VehicleSpec tgt;
        tgt.name = "viper-target";
        tgt.type = "jsbsim:f16c";
        tgt.initial.latitudeDeg = lat0 + 180.0 / 111132.0;
        tgt.initial.longitudeDeg = lon0 + 6500.0 / (111320.0 * cosLat);
        tgt.initial.altitudeMslM = 7600.0;
        tgt.initial.headingDeg = 90.0;
        tgt.initial.airspeedTrueMs = 235.0;

        const std::uint32_t suId = world.createVehicle(su);
        const std::uint32_t tgtId = world.createVehicle(tgt);
        REQUIRE(suId != 0u);
        REQUIRE(tgtId != 0u);

        control::HsaCommand hSu, hTgt;
        hSu.headingRad = 90.0 * kDeg; hSu.altitudeM = 7650.0; hSu.speed = 265.0;
        hTgt.headingRad = 90.0 * kDeg; hTgt.altitudeM = 7600.0; hTgt.speed = 235.0;
        (void)world.submit(suId, hSu);
        (void)world.submit(tgtId, hTgt);

        std::uint16_t suRadar = 0, suStores = 0;
        REQUIRE(findPayloadByFamily(world, suId, ms::Family::AirRadar, suRadar));
        REQUIRE(findPayloadByFamily(world, suId, ms::Family::StoreStation, suStores));
        REQUIRE(world.loadStore(suId, suStores, 3, "r-27et") == ms::Reason::None);
        (void)world.submit(suId, ms::StateCommand{suRadar, ms::PayloadState::Operate});
        (void)world.submit(suId, ms::StateCommand{suStores, ms::PayloadState::Operate});

        bool searching = false, locked = false, launched = false;
        for (int step = 0; step < 500; ++step) {
            world.step(1);
            const auto* hs = world.missionSystems(suId);
            if (!searching && hs && hs->payloads()[suRadar].state == ms::PayloadState::Operate) {
                ms::AmtiCommand ac;
                ac.payload = suRadar;
                ac.mode = ms::AmtiMode::TrackWhileScan;
                ac.task = ms::AmtiTask::Volume;
                ac.rangeScaleM = 50000.0;
                ac.azimuthHalfWidthRad = 30.0 * kDeg;
                ac.bars = 2;
                if (world.submit(suId, ac).accepted()) searching = true;
            }
            if (searching && !locked && step >= 60) {
                const auto tracks = world.amtiTracks(suId, suRadar);
                if (!tracks.empty()) {
                    const std::uint32_t desig = world.designate(suId, suRadar, tracks.front().id);
                    if (desig != 0u) {
                        ms::AmtiCommand sttCmd;
                        sttCmd.payload = suRadar;
                        sttCmd.mode = ms::AmtiMode::SingleTargetTrack;
                        sttCmd.task = ms::AmtiTask::Track;
                        sttCmd.track = tracks.front().id;
                        (void)world.submit(suId, sttCmd);
                        locked = true;
                        if (!launched && hs && hs->payloads()[suStores].state == ms::PayloadState::Operate) {
                            ms::StrikeCommand sc;
                            sc.payload = suStores;
                            sc.store = "r-27et";
                            sc.quantity = 1;
                            sc.target = desig;
                            sc.consent = true;
                            if (world.submit(suId, sc).accepted()) launched = true;
                        }
                    }
                }
            }
        }
        std::cout << "[VIS-M14 visual-gen] wrote " << opts.recordPath.string() << " (+ .tact)\n";
    }

    // Showcase 4: Multi-Category Fleet Icons Showcase (all aircraft categories + missile + radar tracks)
    {
        auto opts = tacticalOptions("vis-m14-all-icons", 20261413u);
        opts.recordPath = outDir / "all_icons_fleet_showcase.fsrec";
        opts.recordIntervalSeconds = 0.02;
        session::World world(opts);

        const double lat0 = 37.65;
        const double lon0 = -122.42;
        const double cosLat = std::cos(lat0 * kDeg);

        struct FleetDef { const char* name; const char* type; double dxM; double dyM; double altM; double spdMs; };
        const FleetDef fleet[] = {
            {"blue-f16",     "jsbsim:f16c",   0.0,     0.0, 5000.0, 230.0},
            {"blue-e3g",     "jsbsim:e3g",   280.0, -240.0, 5050.0, 200.0},
            {"blue-b52h",    "jsbsim:b52h",  320.0,  220.0, 5060.0, 210.0},
            {"blue-a10c",    "jsbsim:a10c",  220.0, -110.0, 4960.0, 165.0},
            {"blue-c130j",   "jsbsim:c130j", 360.0,  -20.0, 4980.0, 165.0},
            {"blue-kc135r",  "jsbsim:kc135r",440.0, -190.0, 5080.0, 210.0},
            {"blue-rq4b",    "jsbsim:rq4b",  420.0,  140.0, 5040.0, 155.0},
            {"blue-ea18g",   "jsbsim:ea18g", 210.0,  120.0, 5010.0, 225.0},
            {"blue-uh60",    "jsbsim:uh60",  150.0,  -55.0, 4920.0,  60.0},
            {"blue-skua",    "jsbsim:skua",  170.0,   65.0, 4950.0,  45.0},
            {"blue-c172",    "jsbsim:c172",  260.0,   45.0, 4940.0,  55.0},
        };
        std::vector<std::uint32_t> blueIds;
        for (const auto& f : fleet) {
            session::VehicleSpec sp;
            sp.name = f.name;
            sp.type = f.type;
            sp.initial.latitudeDeg = lat0 + f.dyM / 111132.0;
            sp.initial.longitudeDeg = lon0 + f.dxM / (111320.0 * cosLat);
            sp.initial.altitudeMslM = f.altM;
            sp.initial.headingDeg = 90.0;
            sp.initial.airspeedTrueMs = f.spdMs;
            const std::uint32_t id = world.createVehicle(sp);
            REQUIRE(id != 0u);
            blueIds.push_back(id);
            control::HsaCommand h;
            h.headingRad = 90.0 * kDeg; h.altitudeM = f.altM; h.speed = f.spdMs;
            (void)world.submit(id, h);
        }
        // Put all blue platforms on one modeled Link-16 / DMS net so every peer appears legally via datalink
        comm::NetSpec netSpec;
        netSpec.name = "blue-link16";
        const comm::NetId blueNet = world.createNet(netSpec);
        for (std::size_t idx = 0; idx < blueIds.size(); ++idx) {
            (void)world.joinNet(blueIds[idx], blueNet);
            (void)world.assignSystem(blueIds[idx], static_cast<comm::SystemId>(100u + idx), "BLUE");
        }

        // Add hostile Su-27S ahead so blue-f16's radar tracks + locks it and fires AIM-120C
        session::VehicleSpec redSu;
        redSu.name = "red-su27";
        redSu.type = "jsbsim:su27s";
        redSu.initial.latitudeDeg = lat0;
        redSu.initial.longitudeDeg = lon0 + 14000.0 / (111320.0 * cosLat);
        redSu.initial.altitudeMslM = 5050.0;
        redSu.initial.headingDeg = 270.0;
        redSu.initial.airspeedTrueMs = 235.0;
        const std::uint32_t redId = world.createVehicle(redSu);
        REQUIRE(redId != 0u);

        std::uint16_t f16Radar = 0, f16Stores = 0;
        REQUIRE(findPayloadByFamily(world, blueIds[0], ms::Family::AirRadar, f16Radar));
        REQUIRE(findPayloadByFamily(world, blueIds[0], ms::Family::StoreStation, f16Stores));
        REQUIRE(world.loadStore(blueIds[0], f16Stores, 1, "aim-120c") == ms::Reason::None);
        (void)world.submit(blueIds[0], ms::StateCommand{f16Radar, ms::PayloadState::Operate});
        (void)world.submit(blueIds[0], ms::StateCommand{f16Stores, ms::PayloadState::Operate});

        bool searching = false, launched = false;
        for (int step = 0; step < 300; ++step) {
            world.step(1);
            if (step % 35 == 10) {
                comm::DmsReason why{};
                (void)world.publishNative(blueIds[0], comm::topic::kPositionReport, 0u, {}, why);
            }
            const auto* h0 = world.missionSystems(blueIds[0]);
            if (!searching && h0 && h0->payloads()[f16Radar].state == ms::PayloadState::Operate) {
                ms::AmtiCommand ac;
                ac.payload = f16Radar;
                ac.mode = ms::AmtiMode::TrackWhileScan;
                ac.task = ms::AmtiTask::Volume;
                ac.rangeScaleM = 50000.0;
                ac.azimuthHalfWidthRad = 30.0 * kDeg;
                ac.bars = 2;
                if (world.submit(blueIds[0], ac).accepted()) searching = true;
            }
            if (searching && !launched && step >= 70 && h0 && h0->payloads()[f16Stores].state == ms::PayloadState::Operate) {
                const auto tracks = world.amtiTracks(blueIds[0], f16Radar);
                if (!tracks.empty()) {
                    const std::uint32_t desig = world.designate(blueIds[0], f16Radar, tracks.front().id);
                    if (desig != 0u) {
                        ms::AmtiCommand sttCmd;
                        sttCmd.payload = f16Radar;
                        sttCmd.mode = ms::AmtiMode::SingleTargetTrack;
                        sttCmd.task = ms::AmtiTask::Track;
                        sttCmd.track = tracks.front().id;
                        (void)world.submit(blueIds[0], sttCmd);
                        ms::StrikeCommand sc;
                        sc.payload = f16Stores;
                        sc.store = "aim-120c";
                        sc.quantity = 1;
                        sc.target = desig;
                        sc.consent = true;
                        if (world.submit(blueIds[0], sc).accepted()) launched = true;
                    }
                }
            }
        }
        std::cout << "[VIS-M14 visual-gen] wrote " << opts.recordPath.string() << " (+ .tact)\n";
    }
}

TEST_CASE("interpolateTacticalRadarsV1 synchronizes continuous sweeps without faking AESA jumps", "[tactical_overlay][radar_sync]") {
    using namespace fsim::ipc;
    constexpr float kPiF = 3.14159265358979323846f;

    // 1. Continuous sector raster sweep (interpolates smoothly between bracketing snapshots)
    {
        TacticalRadarVolumeWireV1 r0{};
        r0.vehicleId = 1u;
        r0.payloadIndex = 0u;
        r0.azimuthCentreRad = 0.0f;
        r0.azimuthHalfWidthRad = 1.0f;
        r0.beamAzimuthRad = 0.10f;
        r0.beamElevationRad = 0.02f;
        r0.flags = kTactRadarSearching | kTactRadarElectronic;

        TacticalRadarVolumeWireV1 r1 = r0;
        r1.beamAzimuthRad = 0.22f; // +6.9 deg over 50 ms (~138 deg/s)
        r1.beamElevationRad = 0.02f;

        std::vector<TacticalRadarVolumeWireV1> out;
        interpolateTacticalRadarsV1({r0}, {r1}, 0.5, 0.05, out);
        REQUIRE(out.size() == 1u);
        CHECK(out[0].beamAzimuthRad == Catch::Approx(0.16f).margin(1e-5f));
        CHECK(out[0].beamElevationRad == Catch::Approx(0.02f).margin(1e-5f));
    }

    // 2. 360-degree rotodome wrap across +pi / -pi (continuous circular shortest arc, never sweeps backward!)
    {
        TacticalRadarVolumeWireV1 r0{};
        r0.vehicleId = 2u;
        r0.payloadIndex = 0u;
        r0.beamAzimuthRad = kPiF - 0.05f;
        r0.beamElevationRad = 0.0f;
        r0.flags = kTactRadarSearching | kTactRadarRotodome;

        TacticalRadarVolumeWireV1 r1 = r0;
        r1.beamAzimuthRad = -kPiF + 0.05f; // +0.10 rad across +/-pi seam

        std::vector<TacticalRadarVolumeWireV1> out;
        interpolateTacticalRadarsV1({r0}, {r1}, 0.5, 0.05, out);
        REQUIRE(out.size() == 1u);
        CHECK(std::fabs(std::fabs(out[0].beamAzimuthRad) - kPiF) < 1e-4f);
    }

    // 3. Instantaneous AESA electronic track-interleave jump (> maxSweepRad): snaps honestly, ZERO fake sweep!
    {
        TacticalRadarVolumeWireV1 r0{};
        r0.vehicleId = 3u;
        r0.payloadIndex = 0u;
        r0.azimuthCentreRad = 0.0f;
        r0.azimuthHalfWidthRad = 1.0f;
        r0.beamAzimuthRad = -0.75f;
        r0.beamElevationRad = 0.0f;
        r0.flags = kTactRadarSearching | kTactRadarElectronic;

        TacticalRadarVolumeWireV1 r1 = r0;
        r1.beamAzimuthRad = 0.65f; // +80 deg electronic jump in 16 ms

        std::vector<TacticalRadarVolumeWireV1> outEarly, outLate;
        interpolateTacticalRadarsV1({r0}, {r1}, 0.25, 0.0167, outEarly);
        interpolateTacticalRadarsV1({r0}, {r1}, 0.75, 0.0167, outLate);
        REQUIRE(outEarly.size() == 1u);
        REQUIRE(outLate.size() == 1u);
        CHECK(outEarly[0].beamAzimuthRad == Catch::Approx(-0.75f).margin(1e-6f));
        CHECK(outLate[0].beamAzimuthRad == Catch::Approx(0.65f).margin(1e-6f));
    }

    // 4. STT lock / missile seeker smooth target tracking + targetEcef ray endpoint interpolation
    {
        TacticalRadarVolumeWireV1 r0{};
        r0.vehicleId = 4u;
        r0.payloadIndex = 0u;
        r0.beamAzimuthRad = 0.12f;
        r0.beamElevationRad = -0.04f;
        r0.flags = kTactRadarSearching | kTactRadarSttLock | kTactRadarHasTarget;
        r0.targetId = 99u;
        r0.targetRangeM = 20000.0f;
        r0.targetEcef[0] = 1000.0;
        r0.targetEcef[1] = 2000.0;
        r0.targetEcef[2] = 3000.0;

        TacticalRadarVolumeWireV1 r1 = r0;
        r1.beamAzimuthRad = 0.16f;
        r1.beamElevationRad = -0.02f;
        r1.targetRangeM = 19960.0f;
        r1.targetEcef[0] = 1020.0;
        r1.targetEcef[1] = 2040.0;
        r1.targetEcef[2] = 3060.0;

        std::vector<TacticalRadarVolumeWireV1> out;
        interpolateTacticalRadarsV1({r0}, {r1}, 0.5, 0.05, out);
        REQUIRE(out.size() == 1u);
        CHECK(out[0].beamAzimuthRad == Catch::Approx(0.14f).margin(1e-5f));
        CHECK(out[0].beamElevationRad == Catch::Approx(-0.03f).margin(1e-5f));
        CHECK(out[0].targetRangeM == Catch::Approx(19980.0f).margin(1e-3f));
        CHECK(out[0].targetEcef[0] == Catch::Approx(1010.0).margin(1e-6));
        CHECK(out[0].targetEcef[1] == Catch::Approx(2020.0).margin(1e-6));
        CHECK(out[0].targetEcef[2] == Catch::Approx(3030.0).margin(1e-6));
    }
}
