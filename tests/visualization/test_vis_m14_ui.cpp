// VIS-M14 UI, Focused-Vehicle Filtering & Replay Radar Binding unit tests (CPU-only ImGui context):
// - B-43: MonitorGui (Chinese UI) fits cleanly inside 1600x900 @ 150% DPI without clipping or overlapping vehicle list
// - KeyHandler: clean original 4 camera modes via [C] with no extraneous overlay/PiP hotkeys
// - TacticalOverlays: 0 draw vertices when disabled, strictly focused-vehicle filtered when enabled
// - MissionGui: force-binds Radar UI to radar-equipped aircraft in replay mode and hides on missiles / non-radar vehicles

#include "visualization/scene/WeaponFollowPolicy.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/TacticalOverlays.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"

#include <catch2/catch_test_macros.hpp>
#include <vsgImGui/imgui.h>
#include <vsgImGui/imgui_internal.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <vector>

using namespace fsim;

namespace {

void initHeadlessImGui(float width, float height, float dpiScale) {
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(width, height);
    io.DeltaTime = 1.0f / 60.0f;
    io.FontGlobalScale = dpiScale;
    ImGui::GetStyle().ScaleAllSizes(dpiScale);
    unsigned char* pixels = nullptr;
    int w = 0, h = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
}

sim::VehicleState makeJetState(double latDeg, double lonDeg, double altM) {
    auto ellipsoid = vsg::EllipsoidModel::create();
    const vsg::dvec3 jetPos = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(latDeg, lonDeg, altM));
    const vsg::dvec3 up = vsg::normalize(jetPos);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 north = vsg::normalize(vsg::cross(up, east));
    const vsg::dvec3 down = -up;

    sim::VehicleState st{};
    st.positionEcef[0] = jetPos.x; st.positionEcef[1] = jetPos.y; st.positionEcef[2] = jetPos.z;
    st.rotationBodyToEcef[0] = east.x;  st.rotationBodyToEcef[1] = -north.x; st.rotationBodyToEcef[2] = down.x;
    st.rotationBodyToEcef[3] = east.y;  st.rotationBodyToEcef[4] = -north.y; st.rotationBodyToEcef[5] = down.y;
    st.rotationBodyToEcef[6] = east.z;  st.rotationBodyToEcef[7] = -north.z; st.rotationBodyToEcef[8] = down.z;
    st.airspeedTrueMs = 250.0;
    st.altitudeMslM = altM;
    return st;
}

} // namespace

TEST_CASE("VIS-M14 KeyHandler keeps clean 4 camera modes and no extraneous hotkeys", "[vis-m14][ui]") {
    auto controls = std::make_shared<ui::ViewerControls>();
    auto keys = ui::KeyHandler::create(controls);

    CHECK(controls->tacticalOverlayMask.load() == 0u);

    for (const vsg::KeySymbol sym : {vsg::KEY_o, vsg::KEY_i}) {
        vsg::KeyPressEvent ev;
        ev.keyBase = sym;
        keys->apply(ev);
        CHECK_FALSE(ev.handled);
    }
    CHECK(controls->tacticalOverlayMask.load() == 0u);

    controls->cameraMode.store(0);
    for (int expected = 1; expected <= 4; ++expected) {
        vsg::KeyPressEvent ev;
        ev.keyBase = vsg::KEY_c;
        keys->apply(ev);
        CHECK(ev.handled);
        CHECK(controls->cameraMode.load() == (expected % 4));
    }
}

TEST_CASE("VIS-M14 B-43 MonitorGui fits 1600x900 @ 150% DPI without clipping or overlapping vehicle list", "[vis-m14][ui][b43]") {
    initHeadlessImGui(1600.0f, 900.0f, 1.5f);

    auto controls = std::make_shared<ui::ViewerControls>();
    controls->fps.store(160.0);
    controls->frameMs.store(6.2);
    controls->replayStart.store(0.0);
    controls->replayEnd.store(18.0);
    controls->simTime.store(8.5);
    auto gui = ui::MonitorGui::create(controls, "回放: emso_tactical_showcase.fsrec");
    sim::SnapshotBatch batch;
    batch.simTime = 12.5;
    batch.states.resize(2);
    batch.states[0].altitudeMslM = 4500.0;
    batch.states[0].airspeedTrueMs = 240.0;
    batch.states[0].mach = 0.78;
    gui->setBatch(&batch);
    std::vector<ui::MonitorGui::VehicleMeta> vehs(2);
    vehs[0].name = "viper-1"; vehs[0].type = "f16c"; vehs[0].level = "HSA"; vehs[0].alive = true;
    vehs[1].name = "viper-2"; vehs[1].type = "f16c"; vehs[1].level = "HSA"; vehs[1].alive = true;
    gui->setVehicles(vehs);

    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        vsg::CommandBuffer* dummy = nullptr;
        gui->record(*dummy);
        ImGui::Render();
    }

    ImGuiWindow* monitorWin = ImGui::FindWindowByName("飞行监控###flightsim");
    ImGuiWindow* listWin = ImGui::FindWindowByName("载具列表###vehicles");
    ImGuiWindow* replayWin = ImGui::FindWindowByName("回放控制###replay_bar");
    REQUIRE(monitorWin != nullptr);
    REQUIRE(listWin != nullptr);
    REQUIRE(replayWin != nullptr);

    CHECK(monitorWin->Pos.x >= 0.0f);
    CHECK(monitorWin->Pos.y >= 0.0f);
    CHECK(monitorWin->Pos.x + monitorWin->Size.x <= 1600.0f);
    CHECK(monitorWin->Pos.y + monitorWin->Size.y <= listWin->Pos.y + 1.0f);
    CHECK(listWin->Pos.x + listWin->Size.x <= 1600.0f);
    CHECK(listWin->Pos.y + listWin->Size.y <= 900.0f);
    CHECK(replayWin->Pos.x >= listWin->Pos.x + listWin->Size.x - 1.0f);
    CHECK(replayWin->Pos.x + replayWin->Size.x <= 1600.0f);
    CHECK(replayWin->Pos.y + replayWin->Size.y <= 900.0f);
    CHECK(controls->topBarBottomPx.load() > 20.0f);
    CHECK(controls->topBarBottomPx.load() <= 64.0f);
    CHECK(monitorWin->Pos.x == 0.0f);
    CHECK(monitorWin->Pos.y == 0.0f);
    CHECK(monitorWin->Size.x == 1600.0f);
    CHECK(controls->leftDockRightPx.load() > 40.0f);
    CHECK(controls->leftDockTopPx.load() >= controls->topBarBottomPx.load());
    CHECK(controls->bottomBarTopPx.load() > 700.0f);

    // Verify top-right studio window controls (Minimize | Windowed/Fullscreen | Close) respond to clicks.
    const float barMidY = controls->topBarBottomPx.load() * 0.5f;
    const float s = ui::uiScale();
    const float winBtnW = std::round(30.0f * s); // 1600 / 1.5 < 1380 -> compact window-control width
    auto clickAt = [&](float px, float py) {
        auto& io = ImGui::GetIO();
        io.MousePos = ImVec2(px, py);
        io.MouseDown[0] = true;
        ImGui::NewFrame();
        vsg::CommandBuffer* dummy = nullptr;
        gui->record(*dummy);
        ImGui::Render();
        io.MouseDown[0] = false;
        ImGui::NewFrame();
        gui->record(*dummy);
        ImGui::Render();
    };
    clickAt(1600.0f - winBtnW * 2.5f, barMidY);
    CHECK(controls->windowMinimizeRequested.exchange(false));
    clickAt(1600.0f - winBtnW * 1.5f, barMidY);
    CHECK(controls->windowToggleModeRequested.exchange(false));
    clickAt(1600.0f - winBtnW * 0.5f, barMidY);
    CHECK(controls->quit.exchange(false));

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M14 WorkspacePresets map panels cleanly without forcing airborne radar", "[vis-m14][ui][workspace]") {
    using ui::WorkspacePreset;
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Clean, 0u) == 0u);
    CHECK(ui::panelsForWorkspace(WorkspacePreset::AirRadar, 0u) == (ui::kPanelRadar | ui::kPanelSignal | ui::kPanelFleet));
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Emso, 0u) == (ui::kPanelRadar | ui::kPanelSignal | ui::kPanelEw | ui::kPanelFleet));
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Weapon, 0u) == (ui::kPanelRadar | ui::kPanelHsdSms | ui::kPanelAero | ui::kPanelFleet));
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Flight, 0u) == (ui::kPanelAero | ui::kPanelFleet));
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Avionics, 0u) ==
          (ui::kPanelRadar | ui::kPanelSignal | ui::kPanelEw | ui::kPanelHsdSms | ui::kPanelFleet));
    // Custom respects user choices strictly (never forces kPanelRadar) and migrates legacy panel bits cleanly.
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Custom, ui::kPanelEw) == ui::kPanelEw);
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Custom, ui::kPanelWeapon | ui::kPanelComms) == ui::kPanelHsdSms);
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Custom, ui::kPanelSeekerPip) == ui::kPanelRadar);
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Custom, ui::kPanelSarWx) == 0u);
    CHECK(ui::panelsForWorkspace(WorkspacePreset::Custom, 0u) == 0u);
}

TEST_CASE("VIS-M14 TacticalOverlays enforces focused-vehicle filtering and zero cost when OFF", "[vis-m14][ui]") {
    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);

    auto controls = std::make_shared<ui::ViewerControls>();
    auto overlays = ui::TacticalOverlays::create(controls);

    const sim::VehicleState st0 = makeJetState(37.65, -122.42, 4800.0);
    const sim::VehicleState st1 = makeJetState(37.70, -122.35, 5000.0);
    const vsg::dvec3 jetPos(st0.positionEcef[0], st0.positionEcef[1], st0.positionEcef[2]);
    const vsg::dvec3 up = vsg::normalize(jetPos);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));

    const vsg::dvec3 eye = jetPos - east * 6000.0 + up * 4000.0;
    const vsg::dmat4 view = vsg::lookAt(eye, jetPos + east * 15000.0, up);
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(35.0), 16.0 / 9.0, 1.0, 1e6);

    ipc::TacticalOverlayFrameV1 frame;
    frame.simTime = 5.0;
    ipc::TacticalRadarVolumeWireV1 r{};
    r.vehicleId = 1;
    r.slot = 0;
    r.rangeScaleM = 50000.0f;
    r.detectionRangeM = 45000.0f;
    r.burnThroughRangeM = 15000.0f;
    r.jammerRatioDb = 18.0f;
    r.azimuthHalfWidthRad = 0.45f;
    r.elevationHalfWidthRad = 0.2f;
    r.flags = ipc::kTactRadarSearching | ipc::kTactRadarJammed;
    frame.radars.push_back(r);

    std::vector<sim::VehicleState> states{st0, st1};
    std::vector<unsigned char> alive{1, 1};
    std::vector<ui::MonitorGui::VehicleMeta> meta(2);
    meta[0].name = "viper-1"; meta[0].type = "f16c"; meta[0].level = "HSA"; meta[0].alive = true;
    meta[1].name = "viper-1-aim120c"; meta[1].type = "aim120c"; meta[1].level = "WPN"; meta[1].alive = true;
    vsg::CommandBuffer* dummy = nullptr;

    // 1. Overlays OFF -> zero draw vertices & 0.0 ms draw time
    controls->tacticalOverlayMask.store(0u);
    overlays->update(&frame, Span<const sim::VehicleState>(states), alive, meta, 0,
                     view, proj, eye, 1920, 1080, 5.0);
    ImGui::NewFrame();
    overlays->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);
    CHECK(overlays->lastDrawMs() == 0.0);

    // 2. Overlays ON, focused on slot 0 (viper-1) -> emits burn-through callout
    controls->tacticalOverlayMask.store(ui::kOverlayAll);
    overlays->update(&frame, Span<const sim::VehicleState>(states), alive, meta, 0,
                     view, proj, eye, 1920, 1080, 5.0);
    ImGui::NewFrame();
    overlays->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 20);

    // 3. Overlays ON, focused on slot 1 (missile with no radar) -> ZERO vertices from slot 0's radar!
    overlays->update(&frame, Span<const sim::VehicleState>(states), alive, meta, 1,
                     view, proj, eye, 1920, 1080, 5.0);
    ImGui::NewFrame();
    overlays->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);

    // 4. Cross-side Jammer & ESM isolation: Red jammer & Red ESM on slot 1 MUST NOT leak when focused on Blue slot 0!
    ipc::TacticalOverlayFrameV1 crossFrame;
    crossFrame.simTime = 6.0;
    ipc::TacticalJammerLobeWireV1 redJam{};
    redJam.slot = 1;
    redJam.vehicleId = 2;
    redJam.originEcef[0] = st1.positionEcef[0]; redJam.originEcef[1] = st1.positionEcef[1]; redJam.originEcef[2] = st1.positionEcef[2];
    redJam.boresightEcef[0] = static_cast<float>(-east.x); redJam.boresightEcef[1] = static_cast<float>(-east.y); redJam.boresightEcef[2] = static_cast<float>(-east.z);
    redJam.halfAngleRad = 0.35f; redJam.rangeM = 30000.0f; redJam.erpDbw = 51.0f; redJam.frequencyGhz = 9.9f;
    crossFrame.jammers.push_back(redJam);
    ipc::TacticalEsmRayWireV1 redEsm{};
    redEsm.observerSlot = 1;
    redEsm.observerVehicleId = 2;
    redEsm.originEcef[0] = st1.positionEcef[0]; redEsm.originEcef[1] = st1.positionEcef[1]; redEsm.originEcef[2] = st1.positionEcef[2];
    redEsm.rayDirEcef[0] = static_cast<float>(-east.x); redEsm.rayDirEcef[1] = static_cast<float>(-east.y); redEsm.rayDirEcef[2] = static_cast<float>(-east.z);
    redEsm.rayLengthM = 18000.0f;
    crossFrame.esmRays.push_back(redEsm);
    controls->tacticalOverlayMask.store(ui::kOverlayJammer | ui::kOverlayEsm);
    overlays->update(&crossFrame, Span<const sim::VehicleState>(states), alive, meta, 0,
                     view, proj, eye, 1920, 1080, 6.0);
    ImGui::NewFrame();
    overlays->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M14 MissionGui force-binds Radar UI to supported aircraft and hides on missiles", "[vis-m14][ui][radar]") {
    CHECK(ui::MissionGui::supportsAirborneRadar("f16c"));
    CHECK(ui::MissionGui::supportsAirborneRadar("jsbsim:ea18g"));
    CHECK(ui::MissionGui::supportsAirborneRadar("e3"));
    CHECK_FALSE(ui::MissionGui::supportsAirborneRadar("aim120c"));
    CHECK_FALSE(ui::MissionGui::supportsAirborneRadar("uh60"));
    CHECK_FALSE(ui::MissionGui::supportsAirborneRadar("c172"));

    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    auto missionGui = ui::MissionGui::create(controls);

    const sim::VehicleState st0 = makeJetState(37.65, -122.42, 4800.0);
    ipc::TacticalOverlayFrameV1 frame;
    frame.simTime = 6.0;
    ipc::TacticalRadarVolumeWireV1 r{};
    r.vehicleId = 1;
    r.slot = 0;
    r.rangeScaleM = 80000.0f;
    r.detectionRangeM = 65000.0f;
    r.burnThroughRangeM = 12000.0f;
    r.jammerRatioDb = 30.0f;
    r.azimuthHalfWidthRad = 0.52f;
    r.elevationHalfWidthRad = 0.2f;
    r.flags = ipc::kTactRadarSearching | ipc::kTactRadarJammed | ipc::kTactRadarElectronic;
    frame.radars.push_back(r);

    vsg::CommandBuffer* dummy = nullptr;

    // 1. Focused on radar-equipped F-16C in AirRadar preset (replay) -> renders Radar ONLY (never fabricates fake R-D!)
    missionGui->updateReplay(&frame, &st0, 0, "viper-1", "f16c", 6.0);
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        missionGui->record(*dummy);
        ImGui::Render();
    }
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 60);
    ImGuiWindow* radarWin = ImGui::FindWindowByName("机载雷达 - viper-1###radar0");
    REQUIRE(radarWin != nullptr);
    CHECK(radarWin->WasActive);
    CHECK(ImGui::FindWindowByName("原生距离-多普勒 ###rd_panel") == nullptr);
    const float dockLeftStd = controls->rightDockLeftPx.load();
    CHECK(dockLeftStd > 1000.0f);

    // 1b. Panel size & right dock width setting dynamically resizes the right dock!
    controls->panelScale.store(1.18f);
    controls->rightDockWidthPx.store(450.0f);
    ImGui::NewFrame();
    missionGui->record(*dummy);
    ImGui::Render();
    CHECK(controls->rightDockLeftPx.load() < dockLeftStd - 40.0f);
    controls->panelScale.store(1.0f);
    controls->rightDockWidthPx.store(370.0f);

    // 1c. Clean preset hides ALL panels including Airborne Radar (no longer forced!)
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::Clean));
    ImGui::NewFrame();
    missionGui->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);
    CHECK(controls->rightDockLeftPx.load() == 0.0f);

    // 2. Focused on AIM-120C missile in AirRadar preset -> Radar is capability-gated OFF!
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::AirRadar));
    missionGui->updateReplay(&frame, &st0, 4, "viper-1-aim120c-5", "aim120c", 6.0);
    ImGui::NewFrame();
    missionGui->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);
    CHECK(controls->rightDockLeftPx.load() == 0.0f);

    // 3. Focused on UH-60 helicopter in Flight preset -> renders Cockpit PFD/FCS/Propulsion panel, still NO Radar!
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::Flight));
    missionGui->updateReplay(&frame, &st0, 1, "uh60-hover", "uh60", 6.0);
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        missionGui->record(*dummy);
        ImGui::Render();
    }
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 120);
    ImGuiWindow* aeroWin = ImGui::FindWindowByName("飞行仪表与飞控推进###aero_panel");
    ImGuiWindow* radarWinAfter = ImGui::FindWindowByName("机载雷达 - uh60-hover###radar0");
    REQUIRE(aeroWin != nullptr);
    CHECK(aeroWin->WasActive);
    CHECK((radarWinAfter == nullptr || !radarWinAfter->WasActive));

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M14 MonitorGui::projectLabel and off-screen edge indicators stay within viewport bounds", "[vis-m14][ui][edge-labels]") {
    const vsg::dvec3 eye(0.0, 0.0, 0.0);
    const vsg::dmat4 view = vsg::lookAt(eye, vsg::dvec3(0.0, 1.0, 0.0), vsg::dvec3(0.0, 0.0, 1.0));
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(45.0), 16.0 / 9.0, 1.0, 1e6);

    // 1. Directly ahead -> on-screen center
    ui::MonitorGui::Label onScreen;
    ui::MonitorGui::projectLabel(vsg::dvec3(0.0, 10000.0, 0.0), view, proj, 1920u, 1080u, onScreen);
    CHECK_FALSE(onScreen.offscreen);
    CHECK(std::abs(onScreen.x - 960.0f) < 2.0f);
    CHECK(std::abs(onScreen.y - 540.0f) < 2.0f);

    // 2. Far to the right (outside frustum) -> off-screen with dirX > 0
    ui::MonitorGui::Label offRight;
    ui::MonitorGui::projectLabel(vsg::dvec3(20000.0, 5000.0, 0.0), view, proj, 1920u, 1080u, offRight);
    CHECK(offRight.offscreen);
    CHECK(offRight.dirX > 0.85f);
    CHECK(std::abs(offRight.dirX * offRight.dirX + offRight.dirY * offRight.dirY - 1.0f) < 1e-3f);

    // 3. Behind camera and slightly left -> off-screen with dirX < 0
    ui::MonitorGui::Label behindLeft;
    ui::MonitorGui::projectLabel(vsg::dvec3(-5000.0, -10000.0, 0.0), view, proj, 1920u, 1080u, behindLeft);
    CHECK(behindLeft.offscreen);
    CHECK(behindLeft.dirX < -0.5f);

    // 4. Directly behind camera -> never NaN, falls back to valid downward unit direction
    ui::MonitorGui::Label deadBehind;
    ui::MonitorGui::projectLabel(vsg::dvec3(0.0, -10000.0, 0.0), view, proj, 1920u, 1080u, deadBehind);
    CHECK(deadBehind.offscreen);
    CHECK(std::isfinite(deadBehind.dirX));
    CHECK(std::isfinite(deadBehind.dirY));
    CHECK(std::abs(deadBehind.dirX * deadBehind.dirX + deadBehind.dirY * deadBehind.dirY - 1.0f) < 1e-3f);

    // 5. Render off-screen known radar-track & own-ship edge labels via MonitorGui without crashing or zero vertices
    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    CHECK_FALSE(controls->clearCloudsAboveEntities.load());
    controls->clearCloudsAboveEntities.store(true);
    CHECK(controls->clearCloudsAboveEntities.load());

    auto gui = ui::MonitorGui::create(controls, "emso_test");
    std::vector<ui::MonitorGui::Label> lbls;
    offRight.text = "雷达航迹 T#4";
    offRight.iconKind = 4u;
    offRight.rangeKm = 18.4f;
    lbls.push_back(offRight);
    behindLeft.text = "viper-2";
    behindLeft.iconKind = 1u;
    behindLeft.rangeKm = 9.2f;
    lbls.push_back(behindLeft);
    onScreen.text = "viper-1";
    onScreen.selected = true;
    onScreen.iconKind = 1u;
    lbls.push_back(onScreen);
    gui->setLabels(std::move(lbls));

    vsg::CommandBuffer* dummy = nullptr;
    ImGui::NewFrame();
    gui->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 60);

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M14 ViewerPrefs persists, reloads, clamps, and handles corrupt files safely", "[vis-m14][ui][prefs]") {
    const auto tmpPath = std::filesystem::temp_directory_path() / "fsim_vis_m14_viewer_prefs_test.json";
    std::error_code ec;
    std::filesystem::remove(tmpPath, ec);

    // 1. Roundtrip all interactive UI controls
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->cameraMode.store(3);
    controls->tacticalOverlayMask.store(ui::kOverlayRadar | ui::kOverlayWeapons | ui::kOverlayLinks);
    controls->clearCloudsAboveEntities.store(true);
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::Custom));
    controls->customPanelMask.store(ui::kPanelEw | ui::kPanelHsdSms | ui::kPanelFleet);
    controls->panelScale.store(1.18f);
    controls->rightDockWidthPx.store(445.0f);
    controls->solarLocalHours.store(17.25);

    const ui::ViewerPrefs captured = ui::captureViewerPrefs(*controls, 13.5);
    REQUIRE(ui::saveViewerPrefs(tmpPath, captured));

    ui::ViewerPrefs loaded;
    REQUIRE(ui::loadViewerPrefs(tmpPath, loaded));
    CHECK(loaded == captured);
    CHECK(loaded.cameraMode == 3);
    CHECK(loaded.tacticalOverlayMask == (ui::kOverlayRadar | ui::kOverlayWeapons | ui::kOverlayLinks));
    CHECK(loaded.clearCloudsAboveEntities);
    CHECK(loaded.workspacePreset == static_cast<int>(ui::WorkspacePreset::Custom));
    CHECK(loaded.customPanelMask == (ui::kPanelEw | ui::kPanelHsdSms | ui::kPanelFleet));
    CHECK(std::abs(loaded.panelScale - 1.18f) < 1e-3f);
    CHECK(std::abs(loaded.rightDockWidthPx - 445.0f) < 0.5f);
    CHECK(std::abs(loaded.solarLocalHours - 17.25) < 1e-3);

    // 2. Apply back to fresh ViewerControls + preserve fallback solar hour under --sun-utc (-2.0)
    auto fresh = std::make_shared<ui::ViewerControls>();
    ui::applyViewerPrefs(loaded, *fresh);
    CHECK(fresh->clearCloudsAboveEntities.load());
    CHECK(fresh->cameraMode.load() == 3);
    fresh->solarLocalHours.store(-2.0);
    const ui::ViewerPrefs underUtcOverride = ui::captureViewerPrefs(*fresh, 17.25);
    CHECK(std::abs(underUtcOverride.solarLocalHours - 17.25) < 1e-3);

    // 3. Out-of-range values clamp safely & corrupt JSON leaves defaults untouched
    {
        std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
        out << R"({"cameraMode":99,"tacticalOverlayMask":9999,"panelScale":9.0,"rightDockWidthPx":50.0,"solarLocalHours":-5.0})";
    }
    ui::ViewerPrefs clamped;
    REQUIRE(ui::loadViewerPrefs(tmpPath, clamped));
    CHECK(clamped.cameraMode == 3);
    CHECK(clamped.tacticalOverlayMask == (9999u & ui::kOverlayAll));
    CHECK(clamped.panelScale == 1.35f);
    CHECK(clamped.rightDockWidthPx == 280.0f);
    CHECK(clamped.solarLocalHours == -1.0);

    {
        std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
        out << "{ not valid json !!!";
    }
    ui::ViewerPrefs untouched;
    CHECK_FALSE(ui::loadViewerPrefs(tmpPath, untouched));
    CHECK(untouched.cameraMode == 1);

    std::filesystem::remove(tmpPath, ec);
}

TEST_CASE("VIS-M14 MonitorGui::classifyVehicleGlyph distinguishes every fleet category, weapon, and radar track",
          "[vis-m14][ui][icons]") {
    using G = ui::MonitorGui::LabelGlyph;

    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:f16c", "viper-1") == G::Fighter);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:su27s", "flanker-1") == G::Fighter);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:j20a", "dragon-1") == G::Fighter);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:typhoon", "euro-1") == G::Fighter);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:a10c", "hog-1") == G::Attack);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:su25", "rook-1") == G::Attack);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:e3g", "sentry-1") == G::Awacs);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:e7a", "wedgetail-1") == G::Awacs);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:b52h", "buff-1") == G::Bomber);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:h6k", "badger-1") == G::Bomber);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:c130j", "herc-1") == G::Transport);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:c17a", "moose-1") == G::Transport);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:kc135r", "shell-1") == G::Tanker);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:kc46a", "pegasus-1") == G::Tanker);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:u2s", "dragonlady-1") == G::Recon);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:rq4b", "globalhawk-1") == G::Recon);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:rc135w", "rivet-1") == G::Recon);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:ea18g", "growler-1") == G::ElectronicWarfare);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:ec130h", "compass-1") == G::ElectronicWarfare);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:uh60", "hawk-1") == G::Helicopter);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:uh1h", "huey-1") == G::Helicopter);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:iris", "quad-1") == G::Multirotor);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:cf2", "nano-1") == G::Multirotor);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:skua", "uav-1") == G::Uav);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:c172", "cessna-1") == G::LightGa);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:aim120c", "viper-1:aim-120c#1") == G::Missile);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:r27et", "su27s:r-27et#1") == G::Missile);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:pl15", "j20:pl-15#1") == G::Missile);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:cj10a", "h6k:cj-10a#1") == G::Missile);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:meteor", "typhoon:meteor#1") == G::Missile);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:mk82", "bomb-1") == G::BombStore);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:f22tank600gal", "drop-1") == G::BombStore);
    CHECK(ui::MonitorGui::classifyVehicleGlyph("jsbsim:a10tank600gal", "drop-2") == G::BombStore);

    // Render all 19 distinct glyphs via MonitorGui (on-screen + off-screen + vehicle list) cleanly
    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::AirRadar));
    auto gui = ui::MonitorGui::create(controls, "icons_test");

    std::vector<ui::MonitorGui::Label> lbls;
    for (int i = 0; i <= static_cast<int>(G::FusedTrack); ++i) {
        ui::MonitorGui::Label l;
        l.x = 120.0f + static_cast<float>(i % 5) * 300.0f;
        l.y = 140.0f + static_cast<float>(i / 5) * 90.0f;
        l.text = "glyph-" + std::to_string(i);
        l.iconKind = (i >= static_cast<int>(G::RadarTrack)) ? 4u : (i >= static_cast<int>(G::Missile) ? 3u : 1u);
        l.glyph = static_cast<G>(i);
        l.selected = (i == static_cast<int>(G::Fighter));
        lbls.push_back(std::move(l));
    }
    ui::MonitorGui::Label offEdge;
    offEdge.offscreen = true;
    offEdge.dirX = 0.8f;
    offEdge.dirY = -0.6f;
    offEdge.rangeKm = 24.5f;
    offEdge.iconKind = 1u;
    offEdge.glyph = G::Awacs;
    offEdge.text = "E-7A";
    lbls.push_back(std::move(offEdge));
    gui->setLabels(std::move(lbls));

    sim::SnapshotBatch batch;
    batch.states.resize(4);
    std::vector<ui::MonitorGui::VehicleMeta> meta(4);
    meta[0] = {"viper-1", "jsbsim:f16c", true, "HSA"};
    meta[1] = {"sentry-1", "jsbsim:e3g", true, "HSA"};
    meta[2] = {"buff-1", "jsbsim:b52h", true, "HSA"};
    meta[3] = {"viper-1:aim-120c#1", "jsbsim:aim120c", true, "PN"};
    gui->setBatch(&batch);
    gui->setVehicles(std::move(meta));

    vsg::CommandBuffer* dummy = nullptr;
    ImGui::NewFrame();
    gui->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 600);
    ImGui::DestroyContext();
}

TEST_CASE("VIS-M14 TacticalOverlays renders missile-view 3-D seeker zone annotations cleanly",
          "[vis-m14][ui][missile-zones]") {
    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->tacticalOverlayMask.store(ui::kOverlayAll);

    auto overlays = ui::TacticalOverlays::create(controls);
    std::vector<sim::VehicleState> states(2);
    // Slot 0 = launcher F-16C, Slot 1 = live AIM-120C ahead
    states[0].positionEcef[0] = 6380000.0;
    states[0].rotationBodyToEcef[0] = 0.0;
    states[0].rotationBodyToEcef[4] = 1.0;
    states[0].rotationBodyToEcef[8] = 1.0;
    states[1].positionEcef[0] = 6380000.0;
    states[1].positionEcef[1] = 4000.0;
    states[1].rotationBodyToEcef[0] = 0.0;
    states[1].rotationBodyToEcef[1] = -1.0;
    states[1].rotationBodyToEcef[3] = 1.0;
    states[1].rotationBodyToEcef[4] = 0.0;
    states[1].rotationBodyToEcef[8] = 1.0;

    std::vector<unsigned char> alive = {1u, 1u};
    std::vector<ui::MonitorGui::VehicleMeta> meta(2);
    meta[0] = {"viper-1", "jsbsim:f16c", true, "HSA"};
    meta[1] = {"viper-1:aim-120c#1", "jsbsim:aim120c", true, "PN"};

    ipc::TacticalOverlayFrameV1 frame;
    frame.simTime = 12.0;
    ipc::TacticalRadarVolumeWireV1 seeker{};
    seeker.slot = 1u;
    seeker.vehicleId = 2u;
    seeker.payloadIndex = 3u; // Homing
    seeker.mode = 1u;         // ActiveRadar
    seeker.azimuthHalfWidthRad = 1.047f;
    seeker.elevationHalfWidthRad = 0.12f;
    seeker.rangeScaleM = 17000.0f;
    seeker.detectionRangeM = 17000.0f;
    seeker.burnThroughRangeM = 17000.0f;
    seeker.flags = ipc::kTactRadarSearching | ipc::kTactRadarSeeker | ipc::kTactRadarSttLock |
                   ipc::kTactRadarIlluminating | ipc::kTactRadarHasTarget;
    seeker.targetEcef[0] = 6380000.0;
    seeker.targetEcef[1] = 9000.0;
    seeker.targetRangeM = 5000.0f;
    frame.radars.push_back(seeker);

    ipc::TacticalLinkPulseWireV1 lk{};
    lk.fromSlot = 0u;
    lk.toSlot = 1u;
    lk.fromVehicleId = 1u;
    lk.toVehicleId = 2u;
    lk.fromEcef[0] = 6380000.0;
    lk.toEcef[0] = 6380000.0;
    lk.toEcef[1] = 4000.0;
    lk.ageS = 0.5f;
    lk.durationS = 1.5f;
    lk.kind = static_cast<std::uint8_t>(ipc::TacticalLinkKindV1::Link16Dms);
    frame.links.push_back(lk);

    const vsg::dvec3 eye(6380000.0, 3850.0, 60.0);
    const vsg::dvec3 center(6380000.0, 6500.0, 0.0);
    const vsg::dmat4 view = vsg::lookAt(eye, center, vsg::dvec3(1.0, 0.0, 0.0));
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(50.0), 16.0 / 9.0, 1.0, 1e6);

    overlays->update(&frame, Span<const sim::VehicleState>(states), alive, meta, 1,
                     view, proj, eye, 1920u, 1080u, 12.0);
    vsg::CommandBuffer* dummy = nullptr;
    ImGui::NewFrame();
    overlays->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 60);

    // Passive IR seeker (targetRangeM == 0 -> bearing-only strobe in MissionGui + passive angle label in TacticalOverlays)
    ipc::TacticalOverlayFrameV1 irFrame;
    irFrame.simTime = 12.2;
    ipc::TacticalRadarVolumeWireV1 irSeeker = seeker;
    irSeeker.mode = 3u; // IR passive
    irSeeker.targetRangeM = 0.0f;
    irFrame.radars.push_back(irSeeker);

    auto mission = ui::MissionGui::create(controls);
    mission->updateReplay(&irFrame, &states[1], 1, "su27s_r-27et-r27et-3", "r27et", 12.2);
    overlays->update(&irFrame, Span<const sim::VehicleState>(states), alive, meta, 1,
                     view, proj, eye, 1920u, 1080u, 12.2);
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        overlays->record(*dummy);
        mission->record(*dummy);
        ImGui::Render();
    }
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 120);
    ImGuiWindow* seekerWin = ImGui::FindWindowByName("导弹导引头 - su27s_r-27et-r27et-3###radar0");
    REQUIRE(seekerWin != nullptr);
    CHECK(seekerWin->WasActive);
    ImGui::DestroyContext();
}

TEST_CASE("VIS-M14 WeaponFollowPolicy matches hyphen and colon launched weapons and respects toggle",
          "[vis-m14][ui][weapon-follow]") {
    using world::FocusVehicleInfo;
    using world::WeaponFocusDecision;
    using world::decideWeaponFocusSwitch;

    std::vector<FocusVehicleInfo> v(4);
    v[0] = {true, false, "su27s_r-27et", vsg::dvec3(6380000.0, 0.0, 0.0), true};
    v[1] = {true, false, "viper-1", vsg::dvec3(6380000.0, 40000.0, 0.0), true};
    v[2] = {true, true, "su27s_r-27et-r27et-3", vsg::dvec3(6380000.0, 20.0, 0.0), true};
    v[3] = {true, true, "viper-1:aim-120c#1", vsg::dvec3(6380000.0, 40020.0, 0.0), true};

    // Following carrier switches to its hyphen- or colon-named launched missile
    CHECK(decideWeaponFocusSwitch(v, 2, 0, true, true) == WeaponFocusDecision::Switch);
    CHECK(decideWeaponFocusSwitch(v, 3, 1, true, true) == WeaponFocusDecision::Switch);
    // Does not steal camera when following a different aircraft
    CHECK(decideWeaponFocusSwitch(v, 2, 1, true, true) == WeaponFocusDecision::Ignore);
    CHECK(decideWeaponFocusSwitch(v, 3, 0, true, true) == WeaponFocusDecision::Ignore);
    // Respects user disable toggle
    CHECK(decideWeaponFocusSwitch(v, 2, 0, true, false) == WeaponFocusDecision::Ignore);
    // Custom-named weapon falls back to proximity to launching aircraft
    v[2].name = "custom-ir-missile";
    CHECK(decideWeaponFocusSwitch(v, 2, 0, true, true) == WeaponFocusDecision::Switch);
    CHECK(decideWeaponFocusSwitch(v, 2, 1, true, true) == WeaponFocusDecision::Ignore);
    // Defers when custom-named weapon lacks initial position
    v[2].hasPos = false;
    CHECK(decideWeaponFocusSwitch(v, 2, 0, true, true) == WeaponFocusDecision::Defer);
}
