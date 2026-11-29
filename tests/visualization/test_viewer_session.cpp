#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "applications/viewer/CameraDirector.h"
#include "applications/viewer/LiveMirrorSessionSource.h"
#include "applications/viewer/ReplaySessionSource.h"
#include "applications/viewer/SessionSnapshot.h"
#include "applications/viewer/TacticalHudBuilder.h"
#include "applications/viewer/ViewerResetCoordinator.h"

#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/platform/Threads.h"
#include "foundation/transport/Recording.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/WorldPublisher.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/maths/transform.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

using namespace fsim;
using namespace fsim::app;

namespace {

sim::VehicleState makeState(double simTime, double px, double py, double pz, double vxBody = 250.0) {
    sim::VehicleState s{};
    s.simTime = simTime;
    s.positionEcef[0] = px;
    s.positionEcef[1] = py;
    s.positionEcef[2] = pz;
    s.velocityBodyMs[0] = vxBody;
    s.airspeedTrueMs = vxBody;
    s.altitudeMslM = 7500.0;
    s.altitudeAglM = 7000.0;
    s.rotationBodyToEcef[0] = 1.0;
    s.rotationBodyToEcef[4] = 1.0;
    s.rotationBodyToEcef[8] = 1.0;
    s.attitudeEcefToBody[0] = 1.0;
    return s;
}

ipc::RecordedVehicle makeRecVehicle(std::uint32_t id, std::uint64_t gen, bool alive,
                                    const char* name, const char* type) {
    ipc::RecordedVehicle rv{};
    rv.id = id;
    rv.generation = gen;
    rv.alive = alive ? 1u : 0u;
    std::strncpy(rv.name, name, sizeof(rv.name) - 1);
    std::strncpy(rv.type, type, sizeof(rv.type) - 1);
    return rv;
}

void fillLiveVehicle(ipc::VehicleRecord& vr, std::uint32_t id, std::uint64_t gen, bool alive,
                     const char* name, const char* type) {
    vr.id = id;
    vr.generation = gen;
    vr.alive = alive ? 1u : 0u;
    std::memset(vr.name, 0, sizeof vr.name);
    std::memset(vr.type, 0, sizeof vr.type);
    std::strncpy(vr.name, name, sizeof(vr.name) - 1);
    std::strncpy(vr.type, type, sizeof(vr.type) - 1);
}

ipc::TacticalRadarVolumeWireV1 makeSeekerVolume(std::uint32_t slot, std::uint32_t vehicleId,
                                                std::uint8_t seekerMode, std::uint16_t phase,
                                                float gimbalRad, float ifovRad, float acqM,
                                                float targetRangeM, const double targetEcef[3],
                                                bool locked) {
    ipc::TacticalRadarVolumeWireV1 w{};
    w.slot = slot;
    w.vehicleId = vehicleId;
    w.payloadIndex = phase;
    w.mode = seekerMode;
    w.azimuthHalfWidthRad = gimbalRad;
    w.elevationHalfWidthRad = ifovRad;
    w.beamAzimuthRad = 0.12f;
    w.beamElevationRad = -0.05f;
    w.rangeScaleM = acqM;
    w.detectionRangeM = acqM;
    w.burnThroughRangeM = acqM;
    w.flags = ipc::kTactRadarSearching | ipc::kTactRadarSeeker | ipc::kTactRadarHasTarget;
    if (locked) w.flags |= ipc::kTactRadarSttLock;
    w.targetRangeM = targetRangeM;
    w.targetEcef[0] = targetEcef[0];
    w.targetEcef[1] = targetEcef[1];
    w.targetEcef[2] = targetEcef[2];
    w.targetId = 99u;
    return w;
}

std::filesystem::path writeTestReplayWithSeeker(const std::string& tag) {
    const auto dir = std::filesystem::temp_directory_path() / ("fsim_viewer_session_" + tag);
    std::filesystem::create_directories(dir);
    const auto recPath = dir / "encounter.fsrec";
    const auto tactPath = std::filesystem::path(recPath.string() + ".tact");

    ipc::RecordWriter rw;
    ipc::RecordingHeader hdr{};
    hdr.capacity = 4;
    hdr.dt = 1.0 / 120.0;
    hdr.frameSkip = 4;
    REQUIRE(rw.open(recPath, hdr));

    ipc::TacticalOverlayRecorderV1 tr;
    REQUIRE(tr.open(tactPath));

    // Frame 0..3 (t = 0.0..1.5 s): carrier only in slot 0
    rw.writeVehicle(0, makeRecVehicle(1, 1, true, "su27s_r-27et", "jsbsim:su27s"));
    for (int k = 0; k < 4; ++k) {
        const double t = 0.5 * k;
        ipc::VehicleSample smp{};
        smp.state = makeState(t, 6378000.0 + k * 125.0, 0.0, 7500.0);
        rw.writeSnapshot(t, {{0u, smp}});

        ipc::TacticalOverlayFrameV1 tf{};
        tf.simTime = t;
        REQUIRE(tr.write(tf));
    }

    // Frame 4..6 (t = 2.0..3.0 s): missile spawns in slot 1 at launch point and flies 4.5 km ahead
    rw.writeVehicle(1, makeRecVehicle(3, 1, true, "su27s_r-27et-r27et-3", "r-27et"));
    const double tgtPos[3] = {6390000.0, 400.0, 7500.0};
    for (int k = 4; k <= 6; ++k) {
        const double t = 0.5 * k;
        const double missileOffset = (k - 4) * 2250.0; // 0 m -> 2250 m -> 4500 m
        ipc::VehicleSample carrierSmp{};
        carrierSmp.state = makeState(t, 6378000.0 + k * 125.0, 0.0, 7500.0);
        ipc::VehicleSample missileSmp{};
        missileSmp.state = makeState(t, 6378500.0 + missileOffset, 0.0, 7500.0, 900.0);
        rw.writeSnapshot(t, {{0u, carrierSmp}, {1u, missileSmp}});

        ipc::TacticalOverlayFrameV1 tf{};
        tf.simTime = t;
        tf.radars.push_back(makeSeekerVolume(1u, 3u, 3u /*Infrared*/, 3u /*Terminal*/, 0.85f, 0.06f, 22000.0f, 0.0f, tgtPos, true));
        REQUIRE(tr.write(tf));
    }

    // Frame 7 (t = 3.5 s): missile removed after detonation
    rw.writeVehicle(1, makeRecVehicle(3, 2, false, "su27s_r-27et-r27et-3", "r-27et"));
    {
        ipc::VehicleSample carrierSmp{};
        carrierSmp.state = makeState(3.5, 6378000.0 + 7 * 125.0, 0.0, 7500.0);
        rw.writeSnapshot(3.5, {{0u, carrierSmp}});

        ipc::TacticalOverlayFrameV1 tf{};
        tf.simTime = 3.5;
        REQUIRE(tr.write(tf));
    }

    rw.close();
    tr.close();
    return recPath;
}

} // namespace

TEST_CASE("ViewerResetCoordinator invokes every registered participant on all reset reasons", "[viewer][session]") {
    ViewerResetCoordinator coord;
    std::vector<std::string> log;
    coord.registerParticipant("airflow", [&](SessionResetReason r) { log.push_back(std::string("airflow:") + sessionResetReasonName(r)); });
    coord.registerParticipant("trails", [&](SessionResetReason r) { log.push_back(std::string("trails:") + sessionResetReasonName(r)); });
    coord.registerParticipant("camera", [&](SessionResetReason r) { log.push_back(std::string("camera:") + sessionResetReasonName(r)); });
    coord.registerParticipant("hud", [&](SessionResetReason r) { log.push_back(std::string("hud:") + sessionResetReasonName(r)); });

    coord.resetAll(SessionResetReason::None);
    CHECK(log.empty());
    CHECK(coord.resetCount() == 0);

    coord.resetAll(SessionResetReason::ReplayLoop);
    REQUIRE(log.size() == 4);
    CHECK(log[0] == "airflow:replay_loop");
    CHECK(log[1] == "trails:replay_loop");
    CHECK(log[2] == "camera:replay_loop");
    CHECK(log[3] == "hud:replay_loop");
    CHECK(coord.resetCount() == 1);
    CHECK(coord.lastReason() == SessionResetReason::ReplayLoop);

    log.clear();
    coord.resetAll(SessionResetReason::WorldReplace);
    REQUIRE(log.size() == 4);
    CHECK(log[0] == "airflow:world_replace");
    CHECK(log[3] == "hud:world_replace");
    CHECK(coord.resetCount() == 2);
}

TEST_CASE("ReplaySessionSource zeroes dead slots across loop wraparound and seek without ghost trails", "[viewer][replay]") {
    const std::string tag = "loop_" + std::to_string(platform::currentProcessId());
    const auto recPath = writeTestReplayWithSeeker(tag);

    std::string err;
    auto source = ReplaySessionSource::load(recPath.string(), "", err);
    REQUIRE(source != nullptr);
    REQUIRE(err.empty());
    REQUIRE(source->capacity() == 4);

    SessionFrame frame;
    SessionAdvanceInput in{};
    in.interpolate = true;

    auto stepDisplay = [&](double simSeconds) {
        constexpr double kDt = 1.0 / 60.0;
        const int n = std::max(1, static_cast<int>(std::lround(simSeconds / kDt)));
        for (int k = 0; k < n; ++k) {
            in.frameSeconds = kDt;
            in.wallSeconds += kDt;
            in.seekTo = -1.0;
            source->advance(in, frame);
        }
    };

    // Loop #1: prime at t = 0.0 s, then play at 60 Hz to t = 3.1 s (renderTime > 2.0 s)
    in.frameSeconds = 0.0;
    source->advance(in, frame);
    REQUIRE(frame.hasBatch);
    REQUIRE((*frame.alive)[0] == 1u);
    REQUIRE((*frame.alive)[1] == 0u);
    CHECK(frame.rawBatch->states[1].positionEcef[0] == 0.0);

    stepDisplay(3.1);
    // At t = 3.0 s: missile is alive in slot 1 at +4500 m with seeker volume in .tact
    REQUIRE(frame.hasBatch);
    REQUIRE((*frame.alive)[1] == 1u);
    CHECK(frame.rawBatch->states[1].positionEcef[0] == Catch::Approx(6378500.0 + 4500.0));
    REQUIRE(frame.tacticalFrame != nullptr);
    REQUIRE(frame.tacticalFrame->radars.size() == 1u);
    CHECK((frame.tacticalFrame->radars[0].flags & ipc::kTactRadarSeeker) != 0u);

    // Advance past end (t = 3.5 s -> wraps to Loop #2 at t = 0.0 s)
    bool sawLoopReset = false;
    for (int k = 0; k < 60 && !sawLoopReset; ++k) {
        in.frameSeconds = 1.0 / 60.0;
        in.wallSeconds += 1.0 / 60.0;
        source->advance(in, frame);
        if (frame.resetReason == SessionResetReason::ReplayLoop) {
            sawLoopReset = true;
            break;
        }
    }
    REQUIRE(sawLoopReset);
    REQUIRE(frame.hasBatch);
    CHECK((*frame.alive)[0] == 1u);
    CHECK((*frame.alive)[1] == 0u);
    // Critical invariant: slot 1 MUST be completely zeroed on Loop #2 so no 4.5 km ghost trail can ever form
    CHECK(frame.rawBatch->states[1].positionEcef[0] == 0.0);
    CHECK(frame.drawnStates[1].positionEcef[0] == 0.0);

    // Advance Loop #2 to t = 2.05 s (launch) and t = 3.1 s (interpolator render clock > 2.0 s):
    // missile spawns cleanly at exact Loop #1 launch position with identical seeker cone.
    stepDisplay(2.05);
    CHECK(frame.resetReason == SessionResetReason::None);
    REQUIRE((*frame.alive)[1] == 1u);
    CHECK(frame.rawBatch->states[1].positionEcef[0] == Catch::Approx(6378500.0));
    stepDisplay(1.05);
    REQUIRE(frame.tacticalFrame != nullptr);
    REQUIRE(frame.tacticalFrame->radars.size() == 1u);
    CHECK((frame.tacticalFrame->radars[0].flags & ipc::kTactRadarSeeker) != 0u);

    // Explicit backward seek to t = 0.0 s must fire ReplaySeek and zero slot 1 again
    in.frameSeconds = 0.0;
    in.seekTo = 0.0;
    source->advance(in, frame);
    CHECK(frame.resetReason == SessionResetReason::ReplaySeek);
    CHECK((*frame.alive)[1] == 0u);
    CHECK(frame.rawBatch->states[1].positionEcef[0] == 0.0);
    CHECK(frame.drawnStates[1].positionEcef[0] == 0.0);

    std::error_code ec;
    std::filesystem::remove_all(recPath.parent_path(), ec);
}

TEST_CASE("LiveMirrorSessionSource delivers identical missile seeker zones to Replay and resets cleanly on WorldReplace", "[viewer][live][parity]") {
    const std::string worldName = "test-viewer-live-parity-" + std::to_string(platform::currentProcessId());
    const double tgtPos[3] = {6392000.0, 200.0, 8000.0};
    const auto expectedSeeker = makeSeekerVolume(1u, 11u, 1u /*ActiveRadar*/, 3u /*Terminal*/, 0.95f, 0.07f, 18000.0f, 4200.0f, tgtPos, true);

    ipc::WorldPublisher::Options pubOpt{};
    pubOpt.name = worldName;
    pubOpt.capacity = 4;
    pubOpt.dt = 1.0 / 120.0;
    pubOpt.frameSkip = 4;
    pubOpt.publishIntervalSeconds = 0.0;

    auto pub = std::make_unique<ipc::WorldPublisher>(pubOpt);
    REQUIRE(pub->active());

    ipc::VehicleRecord vr0{}, vr1{};
    fillLiveVehicle(vr0, 10, 1, true, "f16c_aim-120c", "jsbsim:f16c");
    fillLiveVehicle(vr1, 11, 1, true, "f16c_aim-120c-aim120c-11", "aim-120c");
    pub->setVehicle(0, vr0);
    pub->setVehicle(1, vr1);

    std::vector<sim::VehicleState> states(4);
    states[0] = makeState(1.0, 6378000.0, 0.0, 8000.0, 260.0);
    states[1] = makeState(1.0, 6378600.0, 0.0, 8000.0, 1050.0);
    std::vector<sim::ControlInputs> inputs(4);
    std::vector<ipc::FlightStatus> statuses(4);

    ipc::TacticalOverlayFrameV1 tf{};
    tf.simTime = 1.0;
    tf.radars.push_back(expectedSeeker);
    pub->setTacticalOverlay(tf);
    REQUIRE(pub->publish(1.0, Span<const sim::VehicleState>(states), Span<const sim::ControlInputs>(inputs),
                         true, Span<const ipc::FlightStatus>(statuses)));

    LiveMirrorSessionSource live(4, worldName, "f16c");
    SessionFrame frame;
    SessionAdvanceInput in{};
    in.wallSeconds = 1.0;
    in.frameSeconds = 1.0 / 60.0;
    in.interpolate = false;

    live.advance(in, frame);
    CHECK(frame.resetReason == SessionResetReason::WorldAttach);
    REQUIRE(frame.hasBatch);
    REQUIRE((*frame.alive)[0] == 1u);
    REQUIRE((*frame.alive)[1] == 1u);
    CHECK((*frame.alive)[2] == 0u);
    CHECK(frame.rawBatch->states[2].positionEcef[0] == 0.0);

    // Core parity assertion: Live shared-memory stream delivers the exact missile seeker zone!
    REQUIRE(frame.tacticalFrame != nullptr);
    REQUIRE(frame.tacticalFrame->radars.size() == 1u);
    const auto& got = frame.tacticalFrame->radars[0];
    CHECK(got.slot == expectedSeeker.slot);
    CHECK(got.vehicleId == expectedSeeker.vehicleId);
    CHECK(got.flags == expectedSeeker.flags);
    CHECK(got.mode == expectedSeeker.mode);
    CHECK(got.azimuthHalfWidthRad == Catch::Approx(expectedSeeker.azimuthHalfWidthRad));
    CHECK(got.elevationHalfWidthRad == Catch::Approx(expectedSeeker.elevationHalfWidthRad));
    CHECK(got.targetRangeM == Catch::Approx(expectedSeeker.targetRangeM));

    // Now replace the live world under the exact same name (simulating continuous 24-AAM rounds)
    pub.reset();
    auto pub2 = std::make_unique<ipc::WorldPublisher>(pubOpt);
    REQUIRE(pub2->active());
    ipc::VehicleRecord vr20{}, vr21{};
    fillLiveVehicle(vr20, 20, 1, true, "su27s_r-73", "jsbsim:su27s");
    fillLiveVehicle(vr21, 21, 1, true, "su27s_r-73-r73-21", "r-73");
    pub2->setVehicle(0, vr20);
    pub2->setVehicle(1, vr21);
    states[0] = makeState(0.5, 6379000.0, 100.0, 6000.0, 250.0);
    states[1] = makeState(0.5, 6379200.0, 100.0, 6000.0, 820.0);
    ipc::TacticalOverlayFrameV1 tf2{};
    tf2.simTime = 0.5;
    tf2.radars.push_back(makeSeekerVolume(1u, 21u, 3u /*Infrared*/, 3u, 1.05f, 0.08f, 15000.0f, 0.0f, tgtPos, true));
    pub2->setTacticalOverlay(tf2);
    REQUIRE(pub2->publish(0.5, Span<const sim::VehicleState>(states), Span<const sim::ControlInputs>(inputs),
                          true, Span<const ipc::FlightStatus>(statuses)));

    // First advance after replacement triggers WorldReplace & re-attaches seamlessly on the same or next tick
    in.wallSeconds += 0.05;
    live.advance(in, frame);
    CHECK(frame.resetReason == SessionResetReason::WorldReplace);
    if (!frame.hasBatch) {
        in.wallSeconds += 0.6;
        live.advance(in, frame);
    }
    REQUIRE(frame.hasBatch);
    REQUIRE(frame.tacticalFrame != nullptr);
    REQUIRE(frame.tacticalFrame->radars.size() == 1u);
    CHECK(frame.tacticalFrame->radars[0].vehicleId == 21u);
    CHECK((frame.tacticalFrame->radars[0].flags & ipc::kTactRadarSeeker) != 0u);
    CHECK(frame.tacticalFrame->radars[0].mode == 3u);
}

TEST_CASE("CameraDirector handles unified weapon auto-follow, detonation freeze, debris glide, and reset", "[viewer][camera]") {
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->followLaunchedWeapon.store(true);
    controls->selectedVehicle.store(0);
    controls->cameraMode.store(0);

    CameraDirector director(CameraDirectorConfig{4, 0, 40.0, false});

    std::vector<unsigned char> alive{1u, 0u, 0u, 0u};
    std::vector<VehicleSlotDescriptor> descs(4);
    descs[0] = VehicleSlotDescriptor{1u, 1u, true, 0u, "su27s_r-27et", "jsbsim:su27s", ""};
    std::vector<ui::MonitorGui::VehicleMeta> meta(4);
    meta[0] = ui::MonitorGui::VehicleMeta{"su27s_r-27et", "jsbsim:su27s", true, ""};
    sim::SnapshotBatch batch{};
    batch.states.assign(4, sim::VehicleState{});
    batch.states[0] = makeState(0.5, 6378000.0, 0.0, 7500.0);

    auto makeFrame = [&](double t, std::optional<FocusRequest> req = std::nullopt) {
        SessionFrame f;
        f.hasBatch = true;
        f.simTime = t;
        f.renderTime = t;
        f.rawBatch = &batch;
        f.drawnStates = Span<const sim::VehicleState>(batch.states);
        f.alive = &alive;
        f.slots = &descs;
        f.vehicleMeta = &meta;
        f.pendingFocus = req;
        return f;
    };

    auto eval = [&](const SessionFrame& f, bool hasTarget) {
        CameraFrameContext ctx{
            f, *controls, world::CameraController::Mode::Chase, 40.0, 40.0, hasTarget,
            vsg::dvec3(6378000.0, 0.0, 7500.0), vsg::dvec3(6378000.0, 0.0, 7500.0),
            [&](std::size_t s) { return s == 1u && alive[1] != 0u; },
            [](std::size_t) { return 8.0; },
            nullptr, nullptr, nullptr, nullptr,
        };
        return director.evaluateFrame(ctx);
    };

    // Frame 0: prime on carrier in slot 0
    auto p0 = eval(makeFrame(0.5), false);
    CHECK(p0.selectedSlot == 0);
    CHECK(director.hadFollowedVehicle());

    // Frame 1 (Replay-style spawn without FocusRequest): missile spawns in slot 1 -> auto-follow switches smoothly!
    alive[1] = 1u;
    descs[1] = VehicleSlotDescriptor{3u, 1u, true, 0u, "su27s_r-27et-r27et-3", "r-27et", ""};
    meta[1] = ui::MonitorGui::VehicleMeta{"su27s_r-27et-r27et-3", "r-27et", true, ""};
    batch.states[1] = makeState(1.0, 6378015.0, 0.0, 7500.0, 800.0);
    auto p1 = eval(makeFrame(1.0), true);
    CHECK(p1.selectedSlot == 1);
    CHECK(p1.beginVehicleTransition);

    // Frame 2: missile detonates -> rocket detonation freezes strictly in place (NO debris glide!)
    ipc::EngagementEvent det{};
    det.kind = static_cast<std::uint8_t>(ipc::EngagementKind::Detonation);
    det.slot = 1u;
    det.simTime = 5.0;
    det.amountKg = 10.0;
    det.positionEcef[0] = 6382000.0;
    det.positionEcef[2] = 7500.0;
    director.recordDetonation(det);
    alive[1] = 0u;
    descs[1].alive = false;
    meta[1].alive = false;
    batch.states[1] = sim::VehicleState{};
    auto p2 = eval(makeFrame(5.0), true);
    CHECK(p2.selectedSlot == -1);
    CHECK(director.cameraHeldAfterDeath());
    CHECK_FALSE(director.deathGlideActive());

    // Loop / WorldReplace reset restores fresh selection so carrier in slot 0 is followed again!
    director.reset(SessionResetReason::WorldReplace);
    CHECK_FALSE(director.hadFollowedVehicle());
    CHECK_FALSE(director.cameraHeldAfterDeath());

    // Live-style FocusRequest with followLaunchedWeapon = false must NOT switch to missile, and must acknowledge seq
    controls->followLaunchedWeapon.store(false);
    auto p3 = eval(makeFrame(0.5), false);
    CHECK(p3.selectedSlot == 0);

    alive[1] = 1u;
    descs[1] = VehicleSlotDescriptor{4u, 1u, true, 0u, "su27s_r-27et-r27et-4", "r-27et", ""};
    meta[1] = ui::MonitorGui::VehicleMeta{"su27s_r-27et-r27et-4", "r-27et", true, ""};
    batch.states[1] = makeState(1.0, 6378020.0, 0.0, 7500.0, 800.0);
    auto p4 = eval(makeFrame(1.0, FocusRequest{7u, 4u}), true);
    CHECK(p4.selectedSlot == 0);
    REQUIRE(p4.acknowledgeFocusSeq.has_value());
    CHECK(*p4.acknowledgeFocusSeq == 7u);
}

TEST_CASE("TacticalHudBuilder enforces zero god-view and skips fake range dots for passive IR seekers", "[viewer][hud]") {
    TacticalHudBuilder builder;
    std::vector<unsigned char> alive{1u, 1u, 1u};
    std::vector<VehicleSlotDescriptor> descs(3);
    descs[0] = VehicleSlotDescriptor{1u, 1u, true, 0u, "blue_f16-aim9x-1", "aim-9x", ""};
    descs[1] = VehicleSlotDescriptor{2u, 1u, true, 0u, "red_su27", "jsbsim:su27s", ""};
    descs[2] = VehicleSlotDescriptor{3u, 1u, true, 0u, "blue_wingman", "jsbsim:f16c", ""};
    std::vector<ui::MonitorGui::VehicleMeta> meta{
        {"blue_f16-aim9x-1", "aim-9x", true, ""},
        {"red_su27", "jsbsim:su27s", true, ""},
        {"blue_wingman", "jsbsim:f16c", true, ""},
    };
    sim::SnapshotBatch batch{};
    batch.states = {
        makeState(2.0, 6378000.0, 0.0, 7000.0),
        makeState(2.0, 6382000.0, 0.0, 7000.0),
        makeState(2.0, 6377500.0, 500.0, 7000.0),
    };

    ipc::TacticalOverlayFrameV1 tf{};
    tf.simTime = 2.0;
    const double tgtPos[3] = {6382000.0, 0.0, 7000.0};
    // Passive IR seeker (targetRangeM == 0): must NOT emit a fabricated target range dot!
    tf.radars.push_back(makeSeekerVolume(0u, 1u, 3u /*Infrared*/, 3u, 0.9f, 0.06f, 15000.0f, 0.0f, tgtPos, true));

    SessionFrame f;
    f.hasBatch = true;
    f.simTime = 2.0;
    f.renderTime = 2.0;
    f.rawBatch = &batch;
    f.drawnStates = Span<const sim::VehicleState>(batch.states);
    f.alive = &alive;
    f.slots = &descs;
    f.vehicleMeta = &meta;
    f.tacticalFrame = &tf;

    const vsg::dvec3 eye(6377950.0, -30.0, 7020.0);
    const vsg::dmat4 view = vsg::lookAt(eye, vsg::dvec3(6378000.0, 0.0, 7000.0), vsg::dvec3(0.0, 0.0, 1.0));
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(60.0), 16.0 / 9.0, 1.0, 1e7);

    // Focused on passive IR missile: ONLY own-ship label emitted (no enemy god-view, no fake IR range dot)
    const auto irLabels = builder.buildLabels(f, nullptr, 0, view, proj, 1920, 1080, eye);
    REQUIRE(irLabels.size() == 1u);
    CHECK(irLabels[0].selected);
    CHECK(irLabels[0].glyph == ui::MonitorGui::LabelGlyph::Missile);

    // Active radar seeker WITH valid rangeM > 1.0: emits own-ship + seeker lock target (still never leaks red_su27 name)
    tf.radars[0].mode = 1u;
    tf.radars[0].targetRangeM = 4000.0f;
    const auto arhLabels = builder.buildLabels(f, nullptr, 0, view, proj, 1920, 1080, eye);
    REQUIRE(arhLabels.size() == 2u);
    CHECK(arhLabels[1].glyph == ui::MonitorGui::LabelGlyph::RadarLock);
    CHECK(arhLabels[1].text.find("red_su27") == std::string::npos);

    builder.reset();
}
