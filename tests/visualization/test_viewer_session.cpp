#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "applications/viewer/CameraDirector.h"
#include "applications/viewer/LiveMirrorSessionSource.h"
#include "applications/viewer/ReplaySessionSource.h"
#include "applications/viewer/ScenarioLoader.h"
#include "applications/viewer/SessionSnapshot.h"
#include "applications/viewer/TacticalHudBuilder.h"
#include "applications/viewer/ViewerResetCoordinator.h"

#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/platform/Threads.h"
#include "foundation/transport/Recording.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/WorldPublisher.h"
#include "visualization/render/Viewer.h"
#include "visualization/scene/CameraController.h"
#include "visualization/scene/WeaponFollowPolicy.h"
#include "visualization/ui/FogOfWarView.h"
#include "visualization/ui/TacticalOverlays.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"

#include <vsg/maths/transform.h>
#include <vsgImGui/imgui.h>
#include <vsgImGui/imgui_internal.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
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

TEST_CASE("Viewer SceneViewportRect clamps safely, maps proportionally, and updates projection aspect ratio",
          "[viewer][camera][viewport]") {
    // 1. Default windowless Viewer round-trips requested rect and resets cleanly on {0,0,0,0}.
    render::Viewer headlessViewer;
    CHECK(headlessViewer.sceneViewportRect() == render::SceneViewportRect{0u, 0u, 0u, 0u});
    headlessViewer.setSceneViewportRect(1280u, 72u, 1920u, 1740u);
    CHECK(headlessViewer.sceneViewportRect() == render::SceneViewportRect{1280u, 72u, 1920u, 1740u});
    headlessViewer.setSceneViewportRect(0u, 0u, 0u, 0u);
    CHECK(headlessViewer.sceneViewportRect() == render::SceneViewportRect{0u, 0u, 0u, 0u});

    // 2. Full swapchain backward compatibility when unset ({0,0,0,0}) or zero width/height.
    const VkExtent2D swap4k{3840u, 2160u};
    CHECK(render::Viewer::resolveSceneViewportRect({0u, 0u, 0u, 0u}, swap4k) ==
          render::SceneViewportRect{0u, 0u, 3840u, 2160u});
    CHECK(render::Viewer::resolveSceneViewportRect({1280u, 72u, 1920u, 1740u}, swap4k) ==
          render::SceneViewportRect{1280u, 72u, 1920u, 1740u});

    // 3. Minimum 64x64 clamping and out-of-bounds clamping stay strictly within swapchain extent.
    CHECK(render::Viewer::resolveSceneViewportRect({500u, 300u, 12u, 20u}, swap4k) ==
          render::SceneViewportRect{500u, 300u, 64u, 64u});
    CHECK(render::Viewer::resolveSceneViewportRect({3810u, 2140u, 200u, 200u}, swap4k) ==
          render::SceneViewportRect{3776u, 2096u, 64u, 64u});
    CHECK(render::Viewer::resolveSceneViewportRect({1000u, 100u, 5000u, 5000u}, swap4k) ==
          render::SceneViewportRect{1000u, 100u, 2840u, 2060u});

    // 4. Proportional mapping into native 4K and scaled 1K internal render extents.
    const render::SceneViewportRect centerPane{1280u, 72u, 1920u, 1740u};
    CHECK(render::Viewer::mapViewportToRenderExtent(centerPane, swap4k, swap4k) == centerPane);
    CHECK(render::Viewer::mapViewportToRenderExtent(centerPane, swap4k, VkExtent2D{1920u, 1080u}) ==
          render::SceneViewportRect{640u, 36u, 960u, 870u});
    CHECK(render::Viewer::mapViewportToRenderExtent({0u, 0u, 3840u, 2160u}, swap4k, VkExtent2D{1920u, 1080u}) ==
          render::SceneViewportRect{0u, 0u, 1920u, 1080u});

    // 5. Projection aspectRatio updates cleanly for both EllipsoidPerspective and Perspective.
    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create(vsg::dvec3(0.0, -2.5e7, 0.0), vsg::dvec3(0.0, 0.0, 0.0), vsg::dvec3(0.0, 0.0, 1.0));
    auto ellProj = vsg::EllipsoidPerspective::create(lookAt, ellipsoid, 30.0, 16.0 / 9.0, 1.0e-8, 9000.0);
    auto stdProj = vsg::Perspective::create(30.0, 16.0 / 9.0, 1.0, 1.0e6);
    REQUIRE(render::Viewer::updateProjectionAspectRatio(ellProj.get(), 1920u, 1740u));
    REQUIRE(render::Viewer::updateProjectionAspectRatio(stdProj.get(), 1920u, 1740u));
    CHECK(ellProj->aspectRatio == Catch::Approx(1920.0 / 1740.0).epsilon(1e-12));
    CHECK(stdProj->aspectRatio == Catch::Approx(1920.0 / 1740.0).epsilon(1e-12));
}

TEST_CASE("Viewer resolveSubRectRenderExtent resolves native 4K, scaled 1K/2K, and fullscreen extents accurately",
          "[viewer][camera][viewport]") {
    const VkExtent2D swap4k{3840u, 2160u};
    const render::SceneViewportRect centerPane{1280u, 72u, 1920u, 1740u};

    // 1. Native 4K sub-rect (unset {0,0} or >= swapExtent) -> exact 1:1 {vpW, vpH}.
    {
        const VkExtent2D extUnset = render::Viewer::resolveSubRectRenderExtent(centerPane, swap4k, {0u, 0u});
        CHECK(extUnset.width == 1920u);
        CHECK(extUnset.height == 1740u);

        const VkExtent2D extNative = render::Viewer::resolveSubRectRenderExtent(centerPane, swap4k, swap4k);
        CHECK(extNative.width == 1920u);
        CHECK(extNative.height == 1740u);

        const VkExtent2D extOver = render::Viewer::resolveSubRectRenderExtent(centerPane, swap4k, {4096u, 2304u});
        CHECK(extOver.width == 1920u);
        CHECK(extOver.height == 1740u);
    }

    // 2. Scaled 1K / 2K sub-rect -> proportional {rw, rh} preserving aspect ratio.
    {
        const VkExtent2D ext1k = render::Viewer::resolveSubRectRenderExtent(centerPane, swap4k, {1920u, 1080u});
        CHECK(ext1k.width == 960u);
        CHECK(ext1k.height == 870u);

        const VkExtent2D ext2k = render::Viewer::resolveSubRectRenderExtent(centerPane, swap4k, {2560u, 1440u});
        CHECK(ext2k.width == 1280u);
        CHECK(ext2k.height == 1160u);
    }

    // 3. Compact sub-rect under aggressive downscale clamps cleanly to [min(64, vpW)..vpW] x [min(64, vpH)..vpH].
    {
        const VkExtent2D extSmall = render::Viewer::resolveSubRectRenderExtent({100u, 100u, 90u, 80u}, swap4k, {640u, 360u});
        CHECK(extSmall.width == 64u);
        CHECK(extSmall.height == 64u);
    }

    // 4. Fullscreen ({0,0,0,0} or full swapExtent) -> keeps standard render resolution behavior.
    {
        const VkExtent2D fullNative = render::Viewer::resolveSubRectRenderExtent({0u, 0u, 0u, 0u}, swap4k, {0u, 0u});
        CHECK(fullNative.width == 3840u);
        CHECK(fullNative.height == 2160u);

        const VkExtent2D full4k = render::Viewer::resolveSubRectRenderExtent({0u, 0u, 3840u, 2160u}, swap4k, swap4k);
        CHECK(full4k.width == 3840u);
        CHECK(full4k.height == 2160u);

        const VkExtent2D full1k = render::Viewer::resolveSubRectRenderExtent({0u, 0u, 3840u, 2160u}, swap4k, {1920u, 1080u});
        CHECK(full1k.width == 1920u);
        CHECK(full1k.height == 1080u);

        const VkExtent2D full2k = render::Viewer::resolveSubRectRenderExtent({0u, 0u, 0u, 0u}, swap4k, {2560u, 1440u});
        CHECK(full2k.width == 2560u);
        CHECK(full2k.height == 1440u);
    }

    // 5. Zero swapExtent is handled safely.
    {
        const VkExtent2D zeroExt = render::Viewer::resolveSubRectRenderExtent(centerPane, {0u, 0u}, {1920u, 1080u});
        CHECK(zeroExt.width == 0u);
        CHECK(zeroExt.height == 0u);
    }
}

TEST_CASE("CameraController setInputViewportRect maps sub-rect orbit, pan, and zoomToMouse accurately",
          "[viewer][camera][viewport]") {
    constexpr int kVpX = 1280;
    constexpr int kVpY = 72;
    constexpr std::uint32_t kVpW = 1920u;
    constexpr std::uint32_t kVpH = 1740u;

    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create();
    auto projection = vsg::EllipsoidPerspective::create(
        lookAt, ellipsoid, 30.0, static_cast<double>(kVpW) / static_cast<double>(kVpH), 1.0e-8, 9000.0);
    auto cam = vsg::Camera::create(projection, lookAt, vsg::ViewportState::create(kVpX, kVpY, kVpW, kVpH));
    auto ctrl = world::CameraController::create(cam, lookAt, ellipsoid);

    ctrl->setInputViewportRect(kVpX, kVpY, kVpW, kVpH);
    CHECK(ctrl->inputViewportX() == kVpX);
    CHECK(ctrl->inputViewportY() == kVpY);
    CHECK(ctrl->inputViewportWidth() == kVpW);
    CHECK(ctrl->inputViewportHeight() == kVpH);

    ctrl->setFreeView(22.0, 112.0, 0.0, 25000.0, 180.0, 45.0);
    ctrl->update(nullptr, 1.0 / 60.0);

    // Cursor at exact sub-rect center must ray-intersect the camera focus point directly.
    const int centerX = kVpX + static_cast<int>(kVpW / 2u);
    const int centerY = kVpY + static_cast<int>(kVpH / 2u);
    {
        auto move = vsg::MoveEvent::create();
        move->x = centerX;
        move->y = centerY;
        ctrl->apply(*move);
        const auto hit = ctrl->groundUnderCursor();
        REQUIRE(hit.has_value());
        CHECK(vsg::length(*hit - ctrl->focus()) < 5.0);
    }

    // Cursor off-center inside sub-rect must zoom toward that exact surface target.
    {
        auto move = vsg::MoveEvent::create();
        move->x = kVpX + static_cast<int>(kVpW * 3u / 4u);
        move->y = kVpY + static_cast<int>(kVpH / 4u);
        ctrl->apply(*move);
        const auto target = ctrl->groundUnderCursor();
        REQUIRE(target.has_value());
        const double distBefore = vsg::length(*target - ctrl->focus());
        REQUIRE(distBefore > 1000.0);

        for (int i = 0; i < 10; ++i) {
            auto scroll = vsg::ScrollWheelEvent::create();
            scroll->delta = vsg::vec3(0.0f, 1.0f, 0.0f);
            ctrl->apply(*scroll);
            for (int f = 0; f < 30; ++f) ctrl->update(nullptr, 1.0 / 60.0);
        }
        const double distAfter = vsg::length(*target - ctrl->focus());
        CHECK(distAfter < distBefore * 0.55);
    }

    // Orbit left-drag scales strictly by sub-rect width kVpW (dragging half-width = 1.0 NDC -> ~57.3 deg).
    {
        ctrl->setFreeView(22.0, 112.0, 0.0, 25000.0, 180.0, 45.0);
        ctrl->update(nullptr, 1.0 / 60.0);
        const double azBefore = ctrl->azimuthDeg();
        auto press = vsg::ButtonPressEvent::create();
        press->x = centerX;
        press->y = centerY;
        press->button = 1;
        ctrl->apply(*press);

        auto move = vsg::MoveEvent::create();
        move->x = centerX + static_cast<int>(kVpW / 4u); // +0.5 NDC -> +0.5 rad (~28.65 deg)
        move->y = centerY;
        move->mask = vsg::BUTTON_MASK_1;
        ctrl->apply(*move);
        ctrl->update(nullptr, 1.0 / 60.0);

        auto release = vsg::ButtonReleaseEvent::create();
        release->button = 1;
        ctrl->apply(*release);

        double deltaDeg = ctrl->azimuthDeg() - azBefore;
        while (deltaDeg > 180.0) deltaDeg -= 360.0;
        while (deltaDeg < -180.0) deltaDeg += 360.0;
        CHECK(deltaDeg == Catch::Approx(0.5 * 57.29577951308232).margin(0.5));
    }

    // Right-drag horizontal panning inside sub-rect grabs ground 1:1 relative to (kVpX, kVpY, kVpW, kVpH).
    {
        ctrl->setFreeView(22.0, 112.0, 0.0, 25000.0, 180.0, 45.0);
        ctrl->update(nullptr, 1.0 / 60.0);
        const vsg::dvec3 focusBefore = ctrl->focus();
        const int startX = kVpX + static_cast<int>(kVpW / 2u);
        const int startY = kVpY + static_cast<int>(kVpH / 2u);

        auto press = vsg::ButtonPressEvent::create();
        press->x = startX;
        press->y = startY;
        press->button = 3;
        ctrl->apply(*press);
        REQUIRE(press->handled);

        auto move = vsg::MoveEvent::create();
        move->x = startX + 240;
        move->y = startY;
        move->mask = vsg::BUTTON_MASK_3;
        ctrl->apply(*move);
        ctrl->update(nullptr, 1.0 / 60.0);

        auto release = vsg::ButtonReleaseEvent::create();
        release->button = 3;
        ctrl->apply(*release);

        const double movedM = vsg::length(ctrl->focus() - focusBefore);
        CHECK(movedM > 1000.0);
        CHECK(movedM < 10000.0);
    }

    // Backward-compatible setInputViewport(w, h) resets origin to (0, 0) and maps (w/2, h/2) to focus.
    {
        ctrl->setInputViewport(1920u, 1080u);
        CHECK(ctrl->inputViewportX() == 0);
        CHECK(ctrl->inputViewportY() == 0);
        CHECK(ctrl->inputViewportWidth() == 1920u);
        CHECK(ctrl->inputViewportHeight() == 1080u);

        cam->viewportState->set(0, 0, 1920u, 1080u);
        projection->aspectRatio = 1920.0 / 1080.0;
        ctrl->setFreeView(22.0, 112.0, 0.0, 25000.0, 180.0, 45.0);
        ctrl->update(nullptr, 1.0 / 60.0);

        auto move = vsg::MoveEvent::create();
        move->x = 960;
        move->y = 540;
        ctrl->apply(*move);
        const auto hit = ctrl->groundUnderCursor();
        REQUIRE(hit.has_value());
        CHECK(vsg::length(*hit - ctrl->focus()) < 5.0);
    }
}

TEST_CASE("CameraController frameWholeEarth frames WGS-84 globe from orbit and supports drag and sea-level zoom",
          "[viewer][camera][earth]") {
    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create();
    auto projection = vsg::EllipsoidPerspective::create(lookAt, ellipsoid, 30.0, 1920.0 / 1740.0, 1.0e-8, 9000.0);
    auto cam = vsg::Camera::create(projection, lookAt, vsg::ViewportState::create(1280, 72, 1920u, 1740u));
    auto ctrl = world::CameraController::create(cam, lookAt, ellipsoid);
    ctrl->setInputViewportRect(1280, 72, 1920u, 1740u);

    constexpr double kDefaultLat = 22.0;
    constexpr double kDefaultLon = 112.0;
    constexpr double kDefaultAltM = 26500000.0;
    ctrl->frameWholeEarth();

    CHECK(ctrl->mode() == world::CameraController::Mode::Free);
    CHECK(ctrl->detached());
    CHECK(ctrl->distance() == Catch::Approx(kDefaultAltM).epsilon(1e-6));

    const auto checkFiniteVec = [](const vsg::dvec3& v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    REQUIRE(checkFiniteVec(lookAt->eye));
    REQUIRE(checkFiniteVec(lookAt->center));
    REQUIRE(checkFiniteVec(lookAt->up));

    // Eye sits at ~R_earth + 26.5e6 m directly above (22 N, 112 E), looking dead-center through the WGS-84 globe center,
    // leaving crisp dark-space margin around the full marble + 100 km atmospheric limb inside a 30 deg vertical FOV.
    const vsg::dvec3 surfacePos = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(kDefaultLat, kDefaultLon, 0.0));
    const double expectedOrbitalRadius = vsg::length(surfacePos) + kDefaultAltM;
    CHECK(vsg::length(lookAt->eye) == Catch::Approx(expectedOrbitalRadius).margin(10.0));
    CHECK(vsg::length(lookAt->center - surfacePos) < 1.0);
    const double apparentLimbHalfDeg =
        std::asin((ellipsoid->radiusEquator() + 100000.0) / vsg::length(lookAt->eye)) * (180.0 / 3.14159265358979323846);
    CHECK(apparentLimbHalfDeg < 12.5);

    const vsg::dvec3 lookVec = lookAt->center - lookAt->eye;
    REQUIRE(vsg::length(lookVec) > 1.0e7);
    const vsg::dvec3 lookDir = vsg::normalize(lookVec);
    const vsg::dvec3 toGlobeCenter = vsg::normalize(-lookAt->eye);
    CHECK(vsg::dot(lookDir, toGlobeCenter) > 0.999999);

    // Up vector is unit-length, non-degenerate, and strictly perpendicular to the look direction.
    const double upLen = vsg::length(lookAt->up);
    CHECK(upLen == Catch::Approx(1.0).margin(1e-6));
    CHECK(std::abs(vsg::dot(lookDir, lookAt->up / upLen)) < 1e-6);
    CHECK(vsg::length(vsg::cross(lookDir, lookAt->up / upLen)) == Catch::Approx(1.0).margin(1e-6));

    // Per-frame update keeps orbital pose stable.
    ctrl->update(nullptr, 1.0 / 60.0);
    CHECK(vsg::length(lookAt->eye) == Catch::Approx(expectedOrbitalRadius).margin(10.0));

    // Smooth left-drag rotates the globe across longitude and latitude without NaN or altitude drift.
    const vsg::dvec3 llaBefore = ellipsoid->convertECEFToLatLongAltitude(ctrl->focus());
    auto press = vsg::ButtonPressEvent::create();
    press->x = 2240;
    press->y = 942;
    press->button = 1;
    ctrl->apply(*press);
    for (int i = 1; i <= 10; ++i) {
        auto move = vsg::MoveEvent::create();
        move->x = 2240 + i * 30;
        move->y = 942 - i * 20;
        move->mask = vsg::BUTTON_MASK_1;
        ctrl->apply(*move);
        ctrl->update(nullptr, 1.0 / 60.0);
    }
    auto release = vsg::ButtonReleaseEvent::create();
    release->button = 1;
    ctrl->apply(*release);

    const vsg::dvec3 llaAfterDrag = ellipsoid->convertECEFToLatLongAltitude(ctrl->focus());
    CHECK(std::abs(llaAfterDrag.y - llaBefore.y) > 5.0); // rotated longitude smoothly
    CHECK(std::abs(llaAfterDrag.x - llaBefore.x) > 3.0); // rotated latitude smoothly
    CHECK(std::abs(llaAfterDrag.z) < 5.0);               // focus stays cleanly on sea level
    CHECK(checkFiniteVec(lookAt->eye));
    CHECK(checkFiniteVec(lookAt->up));
    CHECK(vsg::length(vsg::cross(vsg::normalize(lookAt->center - lookAt->eye), vsg::normalize(lookAt->up))) > 0.99);

    // Scroll-wheel zoom reaches all the way down to sea level smoothly.
    for (int notch = 0; notch < 140; ++notch) {
        auto scroll = vsg::ScrollWheelEvent::create();
        scroll->delta = vsg::vec3(0.0f, 1.0f, 0.0f);
        ctrl->apply(*scroll);
    }
    for (int f = 0; f < 300; ++f) ctrl->update(nullptr, 1.0 / 60.0);
    CHECK(ctrl->distance() < 50.0);
    const vsg::dvec3 eyeLla = ellipsoid->convertECEFToLatLongAltitude(lookAt->eye);
    CHECK(eyeLla.z > 0.0);
    CHECK(eyeLla.z < 50.0);
    CHECK(checkFiniteVec(lookAt->eye));
    CHECK(checkFiniteVec(lookAt->center));
    CHECK(checkFiniteVec(lookAt->up));
}

TEST_CASE("TacticalOverlays and FogOfWarView align projections and clip strictly inside Plan-2 sub-rect",
          "[viewer][viewport][overlays]") {
    constexpr std::uint32_t kDispW = 3840u;
    constexpr std::uint32_t kDispH = 2160u;
    constexpr std::uint32_t kVpX = 1280u;
    constexpr std::uint32_t kVpY = 72u;
    constexpr std::uint32_t kVpW = 1920u;
    constexpr std::uint32_t kVpH = 1740u;

    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(static_cast<float>(kDispW), static_cast<float>(kDispH));
    io.DeltaTime = 1.0f / 60.0f;
    unsigned char* pixels = nullptr;
    int texW = 0, texH = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &texW, &texH);

    auto controls = std::make_shared<ui::ViewerControls>();
    controls->plan2DockMode.store(true);
    controls->tacticalOverlayMask.store(ui::kOverlayAll);
    controls->topBarBottomPx.store(static_cast<float>(kVpY));
    controls->leftDockRightPx.store(static_cast<float>(kVpX));
    controls->rightDockLeftPx.store(static_cast<float>(kVpX + kVpW));
    controls->bottomBarTopPx.store(static_cast<float>(kVpY + kVpH));

    auto ellipsoid = vsg::EllipsoidModel::create();
    const vsg::dvec3 jetPos = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(37.65, -122.42, 4800.0));
    const vsg::dvec3 up = vsg::normalize(jetPos);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 north = vsg::normalize(vsg::cross(up, east));
    const vsg::dvec3 down = -up;

    sim::VehicleState st0{};
    st0.positionEcef[0] = jetPos.x; st0.positionEcef[1] = jetPos.y; st0.positionEcef[2] = jetPos.z;
    st0.latitudeRad = 37.65 * 3.14159265358979323846 / 180.0;
    st0.longitudeRad = -122.42 * 3.14159265358979323846 / 180.0;
    st0.altitudeMslM = 4800.0;
    st0.airspeedTrueMs = 250.0;
    st0.rotationBodyToEcef[0] = east.x;  st0.rotationBodyToEcef[1] = -north.x; st0.rotationBodyToEcef[2] = down.x;
    st0.rotationBodyToEcef[3] = east.y;  st0.rotationBodyToEcef[4] = -north.y; st0.rotationBodyToEcef[5] = down.y;
    st0.rotationBodyToEcef[6] = east.z;  st0.rotationBodyToEcef[7] = -north.z; st0.rotationBodyToEcef[8] = down.z;

    const vsg::dvec3 eye = jetPos - east * 6000.0 + up * 4000.0;
    const vsg::dmat4 view = vsg::lookAt(eye, jetPos + east * 15000.0, up);
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(35.0), static_cast<double>(kVpW) / static_cast<double>(kVpH), 1.0, 1e6);

    ipc::TacticalOverlayFrameV1 tact;
    tact.simTime = 5.0;
    ipc::TacticalRadarVolumeWireV1 r{};
    r.vehicleId = 1u; r.slot = 0u;
    r.rangeScaleM = 50000.0f; r.detectionRangeM = 45000.0f; r.burnThroughRangeM = 15000.0f;
    r.jammerRatioDb = 18.0f; r.azimuthHalfWidthRad = 0.45f; r.elevationHalfWidthRad = 0.2f;
    r.flags = ipc::kTactRadarSearching | ipc::kTactRadarJammed;
    tact.radars.push_back(r);

    std::vector<sim::VehicleState> states{st0};
    std::vector<unsigned char> alive{1u};
    std::vector<ui::MonitorGui::VehicleMeta> meta{{"blue-viper-1", "jsbsim:f16c", true, "HSA"}};
    vsg::CommandBuffer* dummy = nullptr;

    // 1. TacticalOverlays clips and offsets all emitted vertices inside [kVpX, kVpY .. kVpX + kVpW, kVpY + kVpH].
    {
        auto overlays = ui::TacticalOverlays::create(controls);
        overlays->update(&tact, Span<const sim::VehicleState>(states), alive, meta, 0,
                         view, proj, eye, kVpW, kVpH, 5.0, kVpX, kVpY);
        ImGui::NewFrame();
        overlays->record(*dummy);
        ImGui::Render();

        const ImDrawList* bg = ImGui::GetBackgroundDrawList();
        REQUIRE(bg->VtxBuffer.Size > 20);
        bool sawClippedCmd = false;
        for (int i = 0; i < bg->CmdBuffer.Size; ++i) {
            const ImDrawCmd& cmd = bg->CmdBuffer[i];
            if (cmd.ElemCount == 0u) continue;
            sawClippedCmd = true;
            CHECK(cmd.ClipRect.x >= static_cast<float>(kVpX) - 0.5f);
            CHECK(cmd.ClipRect.y >= static_cast<float>(kVpY) - 0.5f);
            CHECK(cmd.ClipRect.z <= static_cast<float>(kVpX + kVpW) + 0.5f);
            CHECK(cmd.ClipRect.w <= static_cast<float>(kVpY + kVpH) + 0.5f);
        }
        CHECK(sawClippedCmd);
        for (int i = 0; i < bg->VtxBuffer.Size; ++i) {
            const ImVec2 p = bg->VtxBuffer[i].pos;
            CHECK(p.x >= static_cast<float>(kVpX) - 2.0f);
            CHECK(p.x <= static_cast<float>(kVpX + kVpW) + 2.0f);
            CHECK(p.y >= static_cast<float>(kVpY) - 2.0f);
            CHECK(p.y <= static_cast<float>(kVpY + kVpH) + 2.0f);
        }
    }

    // 2. FogOfWarView AgentFogOfWar mode clips and centers HUD/projections strictly inside sub-rect.
    {
        auto fow = ui::FogOfWarView::create(controls);
        ipc::AvionicsShowcaseFrameV1 av;
        av.simTime = 5.0;
        ipc::AvionicsOpticalContactWireV1 opt{};
        opt.observerSlot = 0u; opt.observerVehicleId = 1u; opt.localContactId = 7u;
        opt.targetDirEcef[0] = east.x; opt.targetDirEcef[1] = east.y; opt.targetDirEcef[2] = east.z;
        av.opticalContacts.push_back(opt);

        controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::AgentFogOfWar));
        fow->update(nullptr, &av, &tact, &states, &alive, &meta, 0, view, proj, kVpW, kVpH, 5.0, kVpX, kVpY);
        ImGui::NewFrame();
        fow->record(*dummy);
        ImGui::Render();

        const ImDrawList* bg = ImGui::GetBackgroundDrawList();
        REQUIRE(bg->VtxBuffer.Size > 20);
        bool sawClippedCmd = false;
        for (int i = 0; i < bg->CmdBuffer.Size; ++i) {
            const ImDrawCmd& cmd = bg->CmdBuffer[i];
            if (cmd.ElemCount == 0u) continue;
            sawClippedCmd = true;
            CHECK(cmd.ClipRect.x >= static_cast<float>(kVpX) - 0.5f);
            CHECK(cmd.ClipRect.y >= static_cast<float>(kVpY) - 0.5f);
            CHECK(cmd.ClipRect.z <= static_cast<float>(kVpX + kVpW) + 0.5f);
            CHECK(cmd.ClipRect.w <= static_cast<float>(kVpY + kVpH) + 0.5f);
        }
        CHECK(sawClippedCmd);

        // 3. FogOfWarView SplitComparison window sits strictly inside [kVpX, kVpY .. kVpX + kVpW, kVpY + kVpH].
        controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::SplitComparison));
        fow->update(nullptr, &av, &tact, &states, &alive, &meta, 0, view, proj, kVpW, kVpH, 5.0, kVpX, kVpY);
        for (int f = 0; f < 2; ++f) {
            ImGui::NewFrame();
            fow->record(*dummy);
            ImGui::Render();
        }
        ImGuiWindow* splitWin = ImGui::FindWindowByName("裁判真值 vs 纯智能体战争迷雾 (truth=0) 同步分屏对比###fow_split");
        REQUIRE(splitWin != nullptr);
        CHECK(splitWin->Pos.x >= static_cast<float>(kVpX));
        CHECK(splitWin->Pos.y >= static_cast<float>(kVpY));
        CHECK(splitWin->Pos.x + splitWin->Size.x <= static_cast<float>(kVpX + kVpW) + 0.5f);
        CHECK(splitWin->Pos.y + splitWin->Size.y <= static_cast<float>(kVpY + kVpH) + 0.5f);
    }

    ImGui::DestroyContext();
}

namespace {

std::string buildLiveCarriersJson(const std::vector<double>& times,
                                  double baseLatRad,
                                  double baseLonRad,
                                  double baseAltM,
                                  double vN,
                                  double vE,
                                  double vD,
                                  bool includeVelNed,
                                  const std::string& carrierName = "CV-16") {
    const double hdgRad = std::atan2(vE, vN);
    const double speedMs = std::hypot(vN, vE);
    const double cLatBase = std::cos(baseLatRad);
    std::ostringstream os;
    os << std::setprecision(15);
    os << "{\"schema\":\"fsim.carriers.v1\",\"frames\":[";
    for (std::size_t idx = 0; idx < times.size(); ++idx) {
        const double t = times[idx];
        const double lat = baseLatRad + (vN * t) / effects::carrier_math::kEarthMeanR;
        const double lon = baseLonRad + (vE * t) / (effects::carrier_math::kEarthMeanR * cLatBase);
        const double alt = baseAltM - vD * t;
        double posEcef[3];
        effects::carrier_math::geodeticToEcef(lat, lon, alt, posEcef);
        double rShipToNed[9], rNedToEcef[9], rShipToEcef[9];
        effects::carrier_math::eulerToRotationShipToNed(0.01, 0.005, hdgRad, rShipToNed);
        effects::carrier_math::nedToEcefMatrix(lat, lon, rNedToEcef);
        effects::carrier_math::mulMat3(rNedToEcef, rShipToNed, rShipToEcef);
        if (idx > 0u) os << ",";
        os << "{\"t\":" << t << ",\"carriers\":[{\"id\":1,\"name\":\"" << carrierName << "\","
           << "\"lat_rad\":" << lat << ",\"lon_rad\":" << lon << ",\"alt_m\":" << alt << ","
           << "\"roll_rad\":0.01,\"pitch_rad\":0.005,\"yaw_rad\":" << hdgRad << ","
           << "\"steady_heading_rad\":" << hdgRad << ",\"speed_ms\":" << speedMs << ","
           << "\"sea_state\":3,\"deck_height_msl_m\":17.5,\"angled_deck_deg\":-7.0,";
        if (includeVelNed) {
            os << "\"vel_ned_ms\":[" << vN << "," << vE << "," << vD << "],";
        }
        os << "\"pos_ecef\":[" << posEcef[0] << "," << posEcef[1] << "," << posEcef[2] << "],"
           << "\"rot_ship_to_ecef\":["
           << rShipToEcef[0] << "," << rShipToEcef[1] << "," << rShipToEcef[2] << ","
           << rShipToEcef[3] << "," << rShipToEcef[4] << "," << rShipToEcef[5] << ","
           << rShipToEcef[6] << "," << rShipToEcef[7] << "," << rShipToEcef[8] << "]}],"
           << "\"overlays\":[{\"carrier_id\":1,\"meatball\":" << (0.1 * t) << ",\"wave_off\":false,\"cut\":false}],"
           << "\"hooks\":[{\"slot\":0,\"deployed\":" << std::min(1.0, 0.25 * t) << "}]}";
    }
    os << "]}";
    return os.str();
}

void writeTextFile(const std::filesystem::path& path, const std::string& content) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    REQUIRE(out.good());
    out << content;
    out.flush();
    REQUIRE(out.good());
}

} // namespace

TEST_CASE("CarrierPlaybackTrack merges live frames monotonically, dead-reckons smoothly, and resets on stream restart",
          "[viewer][carrier][live]") {
    const auto dir = std::filesystem::temp_directory_path() /
                     ("fsim_carrier_live_sync_" + std::to_string(platform::currentProcessId()));
    std::filesystem::create_directories(dir);
    const auto liveJson = dir / "live_carriers.json";

    constexpr double kBaseLat = 21.5 * effects::carrier_math::kDegToRad;
    constexpr double kBaseLon = 115.2 * effects::carrier_math::kDegToRad;
    constexpr double kBaseAlt = 0.15;
    constexpr double kVn = 11.258330249197702; // 13.0 m/s @ 030 deg
    constexpr double kVe = 6.5;
    constexpr double kVd = -0.20;              // gentle +0.20 m/s heave upward
    const double cLat = std::cos(kBaseLat);

    CarrierPlaybackTrack track;
    std::vector<effects::CarrierState> carriers;
    std::vector<effects::CarrierVisualOverlayState> overlays;
    std::vector<CarrierPlaybackTrack::HookSample> hooks;

    // (a) Multi-frame monotonic merge: overlapping rolling polls append strictly newer frames without clearing history.
    writeTextFile(liveJson, buildLiveCarriersJson({0.0, 0.025, 0.050}, kBaseLat, kBaseLon, kBaseAlt, kVn, kVe, kVd, true));
    REQUIRE(track.pollLiveCarriers(liveJson));
    CHECK(track.frameCount() == 3u);

    writeTextFile(liveJson, buildLiveCarriersJson({0.025, 0.050, 0.075, 0.100}, kBaseLat, kBaseLon, kBaseAlt, kVn, kVe, kVd, true));
    REQUIRE(track.pollLiveCarriers(liveJson));
    CHECK(track.frameCount() == 5u);

    // Re-polling identical file keeps frame count unchanged and preserves history.
    REQUIRE(track.pollLiveCarriers(liveJson));
    CHECK(track.frameCount() == 5u);

    // (b) Smooth interpolation inside [0.0, 0.100] and C0/C1-continuous velocity dead-reckoning beyond 0.100 up to 0.50 s.
    auto checkExpectedPose = [&](double queryT, double expectedEffectiveT, double posTolM) {
        track.sample(queryT, carriers, overlays, hooks);
        REQUIRE(carriers.size() == 1u);
        const double expLat = kBaseLat + (kVn * expectedEffectiveT) / effects::carrier_math::kEarthMeanR;
        const double expLon = kBaseLon + (kVe * expectedEffectiveT) / (effects::carrier_math::kEarthMeanR * cLat);
        const double expAlt = kBaseAlt - kVd * expectedEffectiveT;
        double expEcef[3];
        effects::carrier_math::geodeticToEcef(expLat, expLon, expAlt, expEcef);
        const double errM = std::sqrt(
            (carriers[0].positionEcef[0] - expEcef[0]) * (carriers[0].positionEcef[0] - expEcef[0]) +
            (carriers[0].positionEcef[1] - expEcef[1]) * (carriers[0].positionEcef[1] - expEcef[1]) +
            (carriers[0].positionEcef[2] - expEcef[2]) * (carriers[0].positionEcef[2] - expEcef[2]));
        CHECK(errM < posTolM);
        CHECK(carriers[0].altitudeMslM == Catch::Approx(expAlt).margin(1e-4));
        CHECK(carriers[0].velocityNedMs[0] == Catch::Approx(kVn).margin(1e-4));
        CHECK(carriers[0].velocityNedMs[1] == Catch::Approx(kVe).margin(1e-4));
        CHECK(carriers[0].velocityNedMs[2] == Catch::Approx(kVd).margin(1e-4));
    };

    // Midpoint interpolation between 0.050 and 0.075
    checkExpectedPose(0.0625, 0.0625, 0.01);
    REQUIRE(overlays.size() == 1u);
    CHECK(overlays[0].meatballNorm == Catch::Approx(0.00625).margin(1e-5));
    REQUIRE(hooks.size() == 1u);
    CHECK(hooks[0].deployed01 == Catch::Approx(0.25 * 0.0625).margin(1e-5));

    // Boundary continuity across t = 0.100 (interpolation -> dead-reckoning): zero snap, zero freeze.
    track.sample(0.0999, carriers, overlays, hooks);
    REQUIRE(carriers.size() == 1u);
    const double pBefore[3] = {carriers[0].positionEcef[0], carriers[0].positionEcef[1], carriers[0].positionEcef[2]};

    track.sample(0.1000, carriers, overlays, hooks);
    REQUIRE(carriers.size() == 1u);
    const double pAt[3] = {carriers[0].positionEcef[0], carriers[0].positionEcef[1], carriers[0].positionEcef[2]};

    track.sample(0.1001, carriers, overlays, hooks);
    REQUIRE(carriers.size() == 1u);
    const double pAfter[3] = {carriers[0].positionEcef[0], carriers[0].positionEcef[1], carriers[0].positionEcef[2]};

    const double stepBeforeM = std::sqrt((pAt[0] - pBefore[0]) * (pAt[0] - pBefore[0]) +
                                         (pAt[1] - pBefore[1]) * (pAt[1] - pBefore[1]) +
                                         (pAt[2] - pBefore[2]) * (pAt[2] - pBefore[2]));
    const double stepAfterM = std::sqrt((pAfter[0] - pAt[0]) * (pAfter[0] - pAt[0]) +
                                        (pAfter[1] - pAt[1]) * (pAfter[1] - pAt[1]) +
                                        (pAfter[2] - pAt[2]) * (pAfter[2] - pAt[2]));
    const double expectedStepM = std::sqrt(kVn * kVn + kVe * kVe + kVd * kVd) * 0.0001;
    CHECK(stepBeforeM == Catch::Approx(expectedStepM).margin(1e-3));
    CHECK(stepAfterM == Catch::Approx(expectedStepM).margin(1e-3));

    // Dead-reckoning at +0.05 s, +0.25 s, +0.50 s leads stays locked to 13 m/s motion.
    checkExpectedPose(0.150, 0.150, 0.02);
    checkExpectedPose(0.350, 0.350, 0.02);
    checkExpectedPose(0.600, 0.600, 0.02);

    // Bounded live lead: dt > 0.50 s saturates smoothly at 0.50 s without runaway or backward snap.
    checkExpectedPose(1.500, 0.600, 0.02);

    // Finite-difference fallback when vel_ned_ms is omitted in JSON still extrapolates seamlessly.
    {
        CarrierPlaybackTrack noVelTrack;
        const auto noVelJson = dir / "live_carriers_novel.json";
        writeTextFile(noVelJson, buildLiveCarriersJson({0.0, 0.025, 0.050}, kBaseLat, kBaseLon, kBaseAlt, kVn, kVe, kVd, false));
        REQUIRE(noVelTrack.pollLiveCarriers(noVelJson));
        noVelTrack.sample(0.250, carriers, overlays, hooks);
        REQUIRE(carriers.size() == 1u);
        const double expLat = kBaseLat + (kVn * 0.250) / effects::carrier_math::kEarthMeanR;
        const double expLon = kBaseLon + (kVe * 0.250) / (effects::carrier_math::kEarthMeanR * cLat);
        const double expAlt = kBaseAlt - kVd * 0.250;
        double expEcef[3];
        effects::carrier_math::geodeticToEcef(expLat, expLon, expAlt, expEcef);
        const double errM = std::sqrt(
            (carriers[0].positionEcef[0] - expEcef[0]) * (carriers[0].positionEcef[0] - expEcef[0]) +
            (carriers[0].positionEcef[1] - expEcef[1]) * (carriers[0].positionEcef[1] - expEcef[1]) +
            (carriers[0].positionEcef[2] - expEcef[2]) * (carriers[0].positionEcef[2] - expEcef[2]));
        CHECK(errM < 0.02);
        CHECK(carriers[0].altitudeMslM == Catch::Approx(expAlt).margin(1e-4));
    }

    // Rolling window cap trims oldest frames to <= 128 without dropping newest frames.
    std::vector<double> manyTimes;
    manyTimes.reserve(150u);
    for (int k = 1; k <= 150; ++k) manyTimes.push_back(0.100 + 0.025 * static_cast<double>(k));
    writeTextFile(liveJson, buildLiveCarriersJson(manyTimes, kBaseLat, kBaseLon, kBaseAlt, kVn, kVe, kVd, true));
    REQUIRE(track.pollLiveCarriers(liveJson));
    CHECK(track.frameCount() == CarrierPlaybackTrack::kMaxLiveFrames);
    const double lastT = manyTimes.back(); // 3.85 s

    // Small out-of-order jitter (< 0.5 s behind tail) must NOT clear the track.
    writeTextFile(liveJson, buildLiveCarriersJson({lastT - 0.15}, kBaseLat, kBaseLon, kBaseAlt, kVn, kVe, kVd, true));
    REQUIRE(track.pollLiveCarriers(liveJson));
    CHECK(track.frameCount() == CarrierPlaybackTrack::kMaxLiveFrames);

    // (c) Genuine stream restart (incoming.back().simTimeS + 0.5 < frames_.back().simTimeS) resets frames cleanly.
    writeTextFile(liveJson, buildLiveCarriersJson({0.0, 0.025}, kBaseLat, kBaseLon, kBaseAlt, kVn, kVe, kVd, true, "CV-18"));
    REQUIRE(track.pollLiveCarriers(liveJson));
    CHECK(track.frameCount() == 2u);
    track.sample(0.025, carriers, overlays, hooks);
    REQUIRE(carriers.size() == 1u);
    CHECK(carriers[0].name == "CV-18");
    CHECK(carriers[0].simTimeS == Catch::Approx(0.025));

    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST_CASE("Free camera never hijacks or locks onto launched missiles in CameraDirector", "[viewer][camera][free_camera]") {
    // 1. Direct policy check
    std::vector<world::FocusVehicleInfo> rows(2);
    rows[0].alive = true;
    rows[0].isWeapon = false;
    rows[0].name = "blue-raptor-1";
    rows[1].alive = true;
    rows[1].isWeapon = true;
    rows[1].name = "blue-raptor-1-aim120d-1";

    CHECK(world::decideWeaponFocusSwitch(rows, 1u, 0, true, true, 200.0, false) == world::WeaponFocusDecision::Switch);
    CHECK(world::decideWeaponFocusSwitch(rows, 1u, 0, true, true, 200.0, true) == world::WeaponFocusDecision::Ignore);
    CHECK(world::decideWeaponFocusSwitch(rows, 1u, 0, false, true, 200.0, true) == world::WeaponFocusDecision::Ignore);

    // 2. Full CameraDirector Path A (pendingFocus) + Path B (auto spawn detection) while in Free Camera mode
    CameraDirectorConfig cfg{};
    cfg.capacity = 4;
    CameraDirector director(cfg);

    ui::ViewerControls controls;
    controls.cameraMode.store(static_cast<int>(world::CameraController::Mode::Free), std::memory_order_relaxed);
    controls.followLaunchedWeapon.store(true, std::memory_order_relaxed);
    controls.selectedVehicle.store(0, std::memory_order_relaxed);

    std::vector<unsigned char> alive(4, 0u);
    std::vector<VehicleSlotDescriptor> slotDescs(4);
    std::vector<ui::MonitorGui::VehicleMeta> meta(4);
    sim::SnapshotBatch batch{};
    batch.simTime = 1.0;
    batch.states.resize(4);

    auto makeSlot = [](std::uint32_t id, const char* name, const char* type) {
        VehicleSlotDescriptor d{};
        d.id = id;
        d.generation = 1u;
        d.alive = true;
        d.name = name;
        d.type = type;
        return d;
    };

    alive[0] = 1u;
    slotDescs[0] = makeSlot(10u, "blue-raptor-1", "jsbsim:f22a");
    meta[0] = ui::MonitorGui::VehicleMeta{"blue-raptor-1", "jsbsim:f22a"};
    batch.states[0] = makeState(1.0, 6378000.0, 0.0, 8000.0);

    SessionFrame frame{};
    frame.hasBatch = true;
    frame.simTime = 1.0;
    frame.alive = &alive;
    frame.slots = &slotDescs;
    frame.vehicleMeta = &meta;
    frame.rawBatch = &batch;
    frame.drawnStates = batch.states;

    CameraFrameContext ctx{
        frame, controls, world::CameraController::Mode::Free,
        120.0, 120.0, false, vsg::dvec3(6378000.0, 0.0, 8000.0), vsg::dvec3(6378000.0, 0.0, 8000.0),
        [&](std::size_t s) { return s == 1u || s == 2u; },
        [](std::size_t) { return 12.0; }, {}, nullptr, nullptr, nullptr};

    // Prime frame with aircraft only
    (void)director.evaluateFrame(ctx);
    REQUIRE(controls.cameraMode.load() == static_cast<int>(world::CameraController::Mode::Free));

    // Path A: Publisher sends focusViewer request for launched missile in slot 1
    alive[1] = 1u;
    slotDescs[1] = makeSlot(11u, "blue-raptor-1-aim120d-1", "aim-120d");
    meta[1] = ui::MonitorGui::VehicleMeta{"blue-raptor-1-aim120d-1", "aim-120d"};
    batch.states[1] = makeState(1.5, 6378050.0, 0.0, 8000.0, 900.0);
    frame.simTime = 1.5;
    frame.drawnStates = batch.states;
    frame.pendingFocus = app::FocusRequest{1u, 11u};

    auto planA = director.evaluateFrame(ctx);
    CHECK(planA.acknowledgeFocusSeq == 1u);
    CHECK(controls.cameraMode.load() == static_cast<int>(world::CameraController::Mode::Free));
    CHECK(controls.selectedVehicle.load() == 0);

    // Path B: Second missile spawns in slot 2 without pendingFocus
    frame.pendingFocus.reset();
    alive[2] = 1u;
    slotDescs[2] = makeSlot(12u, "blue-raptor-1-aim120d-2", "aim-120d");
    meta[2] = ui::MonitorGui::VehicleMeta{"blue-raptor-1-aim120d-2", "aim-120d"};
    batch.states[2] = makeState(2.0, 6378080.0, 0.0, 8000.0, 920.0);
    frame.simTime = 2.0;
    frame.drawnStates = batch.states;

    (void)director.evaluateFrame(ctx);
    CHECK(controls.cameraMode.load() == static_cast<int>(world::CameraController::Mode::Free));
    CHECK(controls.selectedVehicle.load() == 0);
}

TEST_CASE("CameraController ViewSnapshot and CameraDirector suppressInitialFocus preserve view across restart",
          "[viewer][camera][restart]") {
    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create(vsg::dvec3(6379000.0, 0.0, 0.0), vsg::dvec3(6378137.0, 0.0, 0.0), vsg::dvec3(0.0, 0.0, 1.0));
    auto proj = vsg::Perspective::create(45.0, 16.0 / 9.0, 1.0, 1e8);
    auto camera = vsg::Camera::create(proj, lookAt, vsg::ViewportState::create(VkExtent2D{1920u, 1080u}));
    auto ctrl = world::CameraController::create(camera, lookAt, ellipsoid);

    // Configure an explicit Free camera pose, zoom & angle
    ctrl->setFreeView(22.5, 118.4, 8500.0, 4200.0, 123.0, 27.5);
    const auto snap = ctrl->captureViewSnapshot();
    REQUIRE(snap.valid);
    CHECK(snap.mode == world::CameraController::Mode::Free);

    // Clobber camera to Orbit & close distance (as an unpreserved restart used to do)
    ctrl->setMode(world::CameraController::Mode::Orbit);
    ctrl->setChaseOffset(45.0, 14.0, 148.0);
    ctrl->resetView();
    CHECK(ctrl->mode() == world::CameraController::Mode::Orbit);
    CHECK(ctrl->distance() == Catch::Approx(45.0).margin(1e-3));

    // Restore snapshot -> exact mode, distance, angles, and focus return verbatim
    ctrl->restoreViewSnapshot(snap);
    CHECK(ctrl->mode() == world::CameraController::Mode::Free);
    CHECK(ctrl->distance() == Catch::Approx(4200.0).margin(1e-3));
    CHECK(ctrl->targetDistance() == Catch::Approx(4200.0).margin(1e-3));
    CHECK(ctrl->azimuthDeg() == Catch::Approx(123.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(27.5).margin(1e-3));

    // Verify CameraDirector suppresses initial scenario focus_camera on restart,
    // even when SessionResetReason::WorldAttach fires as the restarted worker attaches!
    CameraDirectorConfig cfg{};
    cfg.capacity = 4;
    CameraDirector director(cfg);
    director.setSuppressInitialFocus(true);
    director.reset(SessionResetReason::WorldAttach);

    ui::ViewerControls controls;
    controls.cameraMode.store(static_cast<int>(world::CameraController::Mode::Free), std::memory_order_relaxed);
    controls.selectedVehicle.store(1, std::memory_order_relaxed);

    auto makeSlot = [](std::uint32_t id, const char* name, const char* type) {
        VehicleSlotDescriptor d{};
        d.id = id;
        d.generation = 1u;
        d.alive = true;
        d.name = name;
        d.type = type;
        return d;
    };

    std::vector<unsigned char> alive = {1u, 1u, 0u, 0u};
    std::vector<VehicleSlotDescriptor> slotDescs(4);
    slotDescs[0] = makeSlot(1u, "blue-lead-1", "jsbsim:f22a");
    slotDescs[1] = makeSlot(2u, "red-lead-1", "jsbsim:j20a");
    std::vector<ui::MonitorGui::VehicleMeta> meta = {{"blue-lead-1", "jsbsim:f22a"}, {"red-lead-1", "jsbsim:j20a"}, {}, {}};
    sim::SnapshotBatch batch{};
    batch.simTime = 0.05;
    batch.states.resize(4);
    batch.states[0] = makeState(0.05, 6378000.0, 0.0, 8000.0);
    batch.states[1] = makeState(0.05, 6378000.0, 5000.0, 8000.0);

    SessionFrame frame{};
    frame.hasBatch = true;
    frame.simTime = 0.05;
    frame.alive = &alive;
    frame.slots = &slotDescs;
    frame.vehicleMeta = &meta;
    frame.rawBatch = &batch;
    frame.drawnStates = batch.states;
    frame.pendingFocus = app::FocusRequest{7u, 1u}; // Script setup() trying to hijack to slot 0

    CameraFrameContext ctx{
        frame, controls, world::CameraController::Mode::Free,
        4200.0, 4200.0, false, snap.focus, snap.focus,
        [](std::size_t) { return false; },
        [](std::size_t) { return 12.0; }, {}, nullptr, nullptr, nullptr};

    const auto plan = director.evaluateFrame(ctx);
    CHECK(plan.acknowledgeFocusSeq == 7u);
    CHECK(controls.selectedVehicle.load() == 1);
    CHECK(controls.cameraMode.load() == static_cast<int>(world::CameraController::Mode::Free));
}

TEST_CASE("ViewerPrefs persists externalEditorPath and externalEditorArgs cleanly", "[viewer][prefs][editor]") {
    const auto dir = std::filesystem::temp_directory_path() /
                     ("fsim_viewer_prefs_editor_" + std::to_string(platform::currentProcessId()));
    std::filesystem::create_directories(dir);
    const auto prefsFile = dir / "viewer_prefs.json";

    ui::ViewerPrefs orig{};
    orig.cameraMode = static_cast<int>(world::CameraController::Mode::Free);
    orig.externalEditorPath = R"(C:\Program Files\Microsoft VS Code\Code.exe)";
    orig.externalEditorArgs = "{dir} -g {file}:{line}";
    REQUIRE(ui::saveViewerPrefs(prefsFile, orig));

    ui::ViewerPrefs loaded{};
    REQUIRE(ui::loadViewerPrefs(prefsFile, loaded));
    CHECK(loaded.cameraMode == orig.cameraMode);
    CHECK(loaded.externalEditorPath == orig.externalEditorPath);
    CHECK(loaded.externalEditorArgs == orig.externalEditorArgs);
    CHECK(loaded == orig);

    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST_CASE("CameraDirector and CameraController jump Free camera focus cleanly on entity and track double-click",
          "[viewer][camera][label_jump]") {
    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create();
    auto cam = vsg::Camera::create();
    cam->viewMatrix = lookAt;
    auto ctrl = world::CameraController::create(cam, lookAt, ellipsoid);
    ctrl->setMode(world::CameraController::Mode::Free);
    ctrl->setFreeView(37.5, -123.0, 9000.0, 35000.0, 180.0, 82.0);
    ctrl->update(nullptr, 0.0);
    REQUIRE(ctrl->mode() == world::CameraController::Mode::Free);
    REQUIRE(ctrl->distance() == Catch::Approx(35000.0).margin(1.0));

    CameraDirectorConfig cfg{};
    cfg.capacity = 4;
    CameraDirector director(cfg);

    ui::ViewerControls controls;
    controls.cameraMode.store(static_cast<int>(world::CameraController::Mode::Free), std::memory_order_relaxed);
    controls.selectedVehicle.store(1, std::memory_order_relaxed);
    controls.selectedCarrierId.store(0u, std::memory_order_relaxed);
    controls.focusJumpRequested.store(true, std::memory_order_relaxed);

    auto makeSlot = [](std::uint32_t id, const char* name, const char* type) {
        VehicleSlotDescriptor d{};
        d.id = id;
        d.generation = 1u;
        d.alive = true;
        d.name = name;
        d.type = type;
        return d;
    };

    const vsg::dvec3 p0 = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(37.50, -123.00, 9000.0));
    const vsg::dvec3 p1 = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(37.62, -122.88, 11500.0));
    std::vector<unsigned char> alive = {1u, 1u, 0u, 0u};
    std::vector<VehicleSlotDescriptor> slotDescs(4);
    slotDescs[0] = makeSlot(1u, "blue-lead-1", "jsbsim:f22a");
    slotDescs[1] = makeSlot(2u, "red-dragon-1", "jsbsim:j20a");
    std::vector<ui::MonitorGui::VehicleMeta> meta = {{"blue-lead-1", "jsbsim:f22a"}, {"red-dragon-1", "jsbsim:j20a"}, {}, {}};
    sim::SnapshotBatch batch{};
    batch.simTime = 1.0;
    batch.states.resize(4);
    batch.states[0] = makeState(1.0, p0.x, p0.y, p0.z);
    batch.states[1] = makeState(1.0, p1.x, p1.y, p1.z);

    SessionFrame frame{};
    frame.hasBatch = true;
    frame.simTime = 1.0;
    frame.alive = &alive;
    frame.slots = &slotDescs;
    frame.vehicleMeta = &meta;
    frame.rawBatch = &batch;
    frame.drawnStates = batch.states;

    CameraFrameContext ctx{
        frame, controls, world::CameraController::Mode::Free,
        ctrl->distance(), ctrl->targetDistance(), ctrl->hasTarget(),
        lookAt->center, ctrl->focus(),
        [](std::size_t) { return false; },
        [](std::size_t) { return 14.0; }, {}, ellipsoid.get(), nullptr, nullptr};

    // 1. Entity jump in Free camera mode: keeps Free mode, jumps focus to p1, and strictly preserves
    //    both the user's viewing distance and viewing direction (azimuth & elevation).
    const auto plan = director.evaluateFrame(ctx);
    CHECK(plan.jumpFreeFocus);
    CHECK(plan.holdAtFocus);
    CHECK(plan.beginVehicleTransition);
    CHECK(vsg::length(plan.holdAtEcef - p1) < 1e-3);
    CHECK(plan.jumpMaxDistanceM == Catch::Approx(0.0));
    CHECK_FALSE(controls.focusJumpRequested.load());

    CameraDirector::applyPlan(plan, *ctrl, 0.5);
    CHECK(ctrl->mode() == world::CameraController::Mode::Free);
    CHECK(vsg::length(ctrl->focus() - p1) < 1e-3);
    CHECK(ctrl->distance() == Catch::Approx(35000.0).margin(1.0));
    CHECK(ctrl->targetDistance() == Catch::Approx(35000.0).margin(1.0));
    CHECK(ctrl->elevationDeg() == Catch::Approx(82.0).margin(0.5));
    CHECK(std::abs(ctrl->azimuthDeg()) == Catch::Approx(180.0).margin(0.5));

    // 2. Arbitrary 3-D sensor track jump in Free mode: moves focus without mutating selectedVehicle,
    //    distance, or camera direction.
    const vsg::dvec3 pTrack = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(37.70, -122.75, 10200.0));
    controls.focusJumpPointEcefX.store(pTrack.x, std::memory_order_relaxed);
    controls.focusJumpPointEcefY.store(pTrack.y, std::memory_order_relaxed);
    controls.focusJumpPointEcefZ.store(pTrack.z, std::memory_order_relaxed);
    controls.focusJumpPointRequested.store(true, std::memory_order_relaxed);

    const auto ptPlan = director.evaluateFrame(ctx);
    CHECK(ptPlan.jumpFreeFocus);
    CHECK(ptPlan.jumpMaxDistanceM == Catch::Approx(0.0));
    CHECK(vsg::length(ptPlan.holdAtEcef - pTrack) < 1e-3);
    CHECK(controls.selectedVehicle.load() == 1);
    CameraDirector::applyPlan(ptPlan, *ctrl, 0.5);
    CHECK(ctrl->mode() == world::CameraController::Mode::Free);
    CHECK(vsg::length(ctrl->focus() - pTrack) < 1e-3);
    CHECK(ctrl->distance() == Catch::Approx(35000.0).margin(1.0));
    CHECK(ctrl->elevationDeg() == Catch::Approx(82.0).margin(0.5));
    CHECK(std::abs(ctrl->azimuthDeg()) == Catch::Approx(180.0).margin(0.5));

    // 3. Publisher focusViewer (non-weapon) while in Free mode must never hijack camera mode,
    //    selectedVehicle, distance, or camera direction.
    frame.pendingFocus = app::FocusRequest{99u, 1u};
    const auto focusPlan = director.evaluateFrame(ctx);
    CHECK(focusPlan.acknowledgeFocusSeq == 99u);
    CHECK(controls.cameraMode.load() == static_cast<int>(world::CameraController::Mode::Free));
    CHECK(controls.selectedVehicle.load() == 1);
    CHECK_FALSE(focusPlan.resetView);
    frame.pendingFocus.reset();

    // 4. When a carrier is selected, CameraDirector leaves focusJumpRequested untouched for main.cpp carrier handling
    controls.selectedCarrierId.store(78u, std::memory_order_relaxed);
    controls.focusJumpRequested.store(true, std::memory_order_relaxed);
    const auto carPlan = director.evaluateFrame(ctx);
    CHECK_FALSE(carPlan.jumpFreeFocus);
    CHECK(controls.focusJumpRequested.load());
}

TEST_CASE("Pass 30 interleaved FusionEntityWireV1 ECEF coordinates and covariance trace align HUD and FogOfWar",
          "[viewer][hud][pass30]") {
    ipc::WorldPublisher::Options popts{};
    popts.name = "pass30_fusion_ecef_test";
    popts.capacity = 4;
    popts.publishIntervalSeconds = 0.0;
    ipc::WorldPublisher pub(popts);
    REQUIRE(pub.active());

    // Ownship near equator/prime meridian (lat=0, lon=0, alt=10 km -> ECEF (6388137, 0, 0)),
    // hostile target 45 km East -> ECEF (6388137, 45000, 0), velocity (-260, -15, 5) m/s.
    // Interleaved layout MUST be [x, vx, y, vy, z, vz] = {6388137, -260, 45000, -15, 0, 5}.
    const double ownX = 6388137.0, ownY = 0.0, ownZ = 0.0;
    const double tgtX = 6388137.0, tgtY = 45000.0, tgtZ = 0.0;

    ipc::FusionRecordV1 frec{};
    frec.vehicleId = 1u;
    frec.generation = 1u;
    frec.timeS = 12.0;
    frec.count = 1u;
    frec.total = 1u;
    auto& fe = frec.entities[0];
    fe.id = 42u;
    fe.state = 1u; // Confirmed
    fe.sourceCount = 1u;
    fe.sourceKinds = 1u;
    fe.identityKnown = 1u;
    fe.standardIdentity = 3u; // Hostile
    fe.lastUpdateS = 12.0;
    fe.validUntilS = 15.0;
    fe.stateEcef[0] = tgtX;
    fe.stateEcef[1] = -260.0; // vx (MUST NOT be misread as ECEF Y!)
    fe.stateEcef[2] = tgtY;
    fe.stateEcef[3] = -15.0;  // vy
    fe.stateEcef[4] = tgtZ;
    fe.stateEcef[5] = 5.0;    // vz
    // Position diagonals at (0,0)=0, (2,2)=14, (4,4)=28 -> 300^2 + 400^2 + 0 = 500^2 -> sigma = 500 m.
    // Put a huge velocity variance in (1,1)=7 to verify velocity variance is NOT mixed into position sigma!
    fe.covarianceEcef[0] = 300.0 * 300.0;
    fe.covarianceEcef[7] = 1.0e9;
    fe.covarianceEcef[14] = 400.0 * 400.0;
    fe.covarianceEcef[28] = 0.0;
    ipc::VehicleRecord vrec{};
    vrec.id = 1u;
    vrec.generation = 1u;
    vrec.alive = 1u;
    std::snprintf(vrec.name, sizeof vrec.name, "blue-raptor-1");
    std::snprintf(vrec.type, sizeof vrec.type, "jsbsim:f22a");
    pub.setVehicle(0u, vrec);
    pub.setFusion(0u, frec);

    sim::VehicleState own = makeState(12.0, ownX, ownY, ownZ, 260.0);
    own.latitudeRad = 0.0;
    own.longitudeRad = 0.0;
    own.altitudeMslM = 10000.0;
    std::vector<sim::VehicleState> states{own};
    std::vector<sim::ControlInputs> inputs(1);
    pub.publish(12.0, Span<const sim::VehicleState>(states), Span<const sim::ControlInputs>(inputs), true);

    ipc::WorldMirror mirror;
    REQUIRE(mirror.open(popts.name));
    REQUIRE(mirror.valid());
    sim::SnapshotBatch mirrorBatch{};
    REQUIRE(mirror.pollSnapshot(mirrorBatch));

    std::vector<unsigned char> alive{1u};
    std::vector<VehicleSlotDescriptor> descs(1);
    descs[0] = VehicleSlotDescriptor{1u, 1u, true, 0u, "blue-raptor-1", "jsbsim:f22a", ""};
    std::vector<ui::MonitorGui::VehicleMeta> meta{{"blue-raptor-1", "jsbsim:f22a", true, ""}};
    sim::SnapshotBatch batch{};
    batch.states = states;

    SessionFrame f;
    f.hasBatch = true;
    f.simTime = 12.0;
    f.renderTime = 12.0;
    f.rawBatch = &batch;
    f.drawnStates = Span<const sim::VehicleState>(batch.states);
    f.alive = &alive;
    f.slots = &descs;
    f.vehicleMeta = &meta;

    const vsg::dvec3 eye(ownX + 200.0, -500.0, 200.0);
    const vsg::dmat4 view = vsg::lookAt(eye, vsg::dvec3(tgtX, tgtY, tgtZ), vsg::dvec3(1.0, 0.0, 0.0));
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(60.0), 16.0 / 9.0, 1.0, 1e7);

    // 1. TacticalHudBuilder must compute rangeKm == 45.0 km (NOT ~9,180 km from interleaved vx misread!)
    TacticalHudBuilder builder;
    const auto labels = builder.buildLabels(f, &mirror, 0, view, proj, 1920, 1080, eye);
    REQUIRE(labels.size() == 2u);
    CHECK(labels[1].glyph == ui::MonitorGui::LabelGlyph::FusedTrack);
    CHECK(labels[1].rangeKm == Catch::Approx(45.0f).margin(0.25f));
    CHECK(labels[1].worldPosEcef[0] == Catch::Approx(tgtX).margin(1.0));
    CHECK(labels[1].worldPosEcef[1] == Catch::Approx(tgtY).margin(1.0));
    CHECK(labels[1].worldPosEcef[2] == Catch::Approx(tgtZ).margin(1.0));

    // 2. FogOfWarView must decode exact worldEcef, relEastM (~45 km), and 500 m position sigma (ignoring cov[7])
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::AgentFogOfWar), std::memory_order_relaxed);
    auto fow = ui::FogOfWarView::create(controls);
    fow->update(&mirror, nullptr, nullptr, &states, &alive, &meta, 0, view, proj, 1920, 1080, 12.0);
    REQUIRE(fow->agentTracks().size() == 1u);
    const auto& tr = fow->agentTracks()[0];
    CHECK(tr.worldEcef[0] == Catch::Approx(tgtX).margin(1.0));
    CHECK(tr.worldEcef[1] == Catch::Approx(tgtY).margin(1.0));
    CHECK(tr.worldEcef[2] == Catch::Approx(tgtZ).margin(1.0));
    CHECK(tr.relEastM == Catch::Approx(45000.0).margin(5.0));
    CHECK(std::abs(tr.relNorthM) < 5.0);
    CHECK(tr.uncertaintyM == Catch::Approx(500.0f).margin(2.0f));
}
