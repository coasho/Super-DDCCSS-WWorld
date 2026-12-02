// VIS-M15 UI, Zero-Truth-Leakage Fog-of-War, Fighter Avionics MFD Suite,
// Replay Signal-Level R-D / 360° Polar RWR, and Debrief Timeline Unit Tests.

#include "visualization/ui/AvionicsMfdGui.h"
#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/FogOfWarView.h"
#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vsgImGui/imgui.h>
#include <vsgImGui/imgui_internal.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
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

sim::VehicleState makeJet(double latDeg, double lonDeg, double altM, double hdgDeg = 90.0) {
    auto ellipsoid = vsg::EllipsoidModel::create();
    const vsg::dvec3 pos = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(latDeg, lonDeg, altM));
    const vsg::dvec3 up = vsg::normalize(pos);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 north = vsg::normalize(vsg::cross(up, east));
    const vsg::dvec3 down = -up;

    sim::VehicleState st{};
    st.positionEcef[0] = pos.x; st.positionEcef[1] = pos.y; st.positionEcef[2] = pos.z;
    st.latitudeRad = latDeg * 3.14159265358979323846 / 180.0;
    st.longitudeRad = lonDeg * 3.14159265358979323846 / 180.0;
    st.altitudeMslM = altM;
    st.airspeedTrueMs = 250.0;
    st.eulerRad[2] = hdgDeg * 3.14159265358979323846 / 180.0;
    st.rotationBodyToEcef[0] = east.x;  st.rotationBodyToEcef[1] = -north.x; st.rotationBodyToEcef[2] = down.x;
    st.rotationBodyToEcef[3] = east.y;  st.rotationBodyToEcef[4] = -north.y; st.rotationBodyToEcef[5] = down.y;
    st.rotationBodyToEcef[6] = east.z;  st.rotationBodyToEcef[7] = -north.z; st.rotationBodyToEcef[8] = down.z;
    return st;
}

} // namespace

TEST_CASE("VIS-M15 computeAgentVisibleSlots and FogOfWarView guarantee zero truth leakage", "[vis-m15][ui][fog-of-war]") {
    std::vector<sim::VehicleState> states{
        makeJet(37.65, -122.42, 5000.0, 90.0),  // slot 0: blue-viper-1 (selected)
        makeJet(37.66, -122.43, 5100.0, 90.0),  // slot 1: blue-viper-2 (Link-16 wingman)
        makeJet(37.65, -122.20, 5200.0, 270.0), // slot 2: red-stealth-1 (enemy truth!)
        makeJet(37.65, -122.28, 5150.0, 270.0), // slot 3: red-stealth-1-r77-1 (enemy missile!)
    };
    std::vector<unsigned char> alive{1u, 1u, 1u, 1u};
    std::vector<ui::MonitorGui::VehicleMeta> meta{
        {"blue-viper-1", "jsbsim:f16c", true, "HSA"},
        {"blue-viper-2", "jsbsim:f35a", true, "HSA"},
        {"red-stealth-1", "jsbsim:su57", true, "HSA"},
        {"red-stealth-1-r77-1", "jsbsim:r77", true, "PN"},
    };

    ipc::TacticalOverlayFrameV1 tact;
    tact.simTime = 10.0;
    // Link 16 connects blue-viper-1 (0) <-> blue-viper-2 (1) ONLY
    ipc::TacticalLinkPulseWireV1 lk{};
    lk.fromSlot = 0u; lk.toSlot = 1u; lk.fromVehicleId = 1u; lk.toVehicleId = 2u;
    lk.kind = static_cast<std::uint8_t>(ipc::TacticalLinkKindV1::Link16Dms);
    tact.links.push_back(lk);
    // Even if a bogus cross-side link packet existed to red slot 2, side enforcement MUST reject it!
    ipc::TacticalLinkPulseWireV1 badLk{};
    badLk.fromSlot = 0u; badLk.toSlot = 2u; badLk.fromVehicleId = 1u; badLk.toVehicleId = 3u;
    badLk.kind = static_cast<std::uint8_t>(ipc::TacticalLinkKindV1::Link16Dms);
    tact.links.push_back(badLk);

    // STRICT ZERO-TRUTH-LEAKAGE CHECK
    const auto visible = ui::computeAgentVisibleSlots(4u, 0, alive, meta, &tact);
    REQUIRE(visible.size() == 4u);
    CHECK(visible[0] == 1u); // own-ship visible
    CHECK(visible[1] == 1u); // same-side modeled Link-16 peer visible
    CHECK(visible[2] == 0u); // enemy stealth aircraft STRICTLY hidden!
    CHECK(visible[3] == 0u); // enemy missile STRICTLY hidden!

    // Render FogOfWarView across all 3 modes
    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    auto fow = ui::FogOfWarView::create(controls);

    const vsg::dvec3 p0(states[0].positionEcef[0], states[0].positionEcef[1], states[0].positionEcef[2]);
    const vsg::dvec3 up = vsg::normalize(p0);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 eye = p0 - east * 2500.0 + up * 1200.0;
    const vsg::dmat4 view = vsg::lookAt(eye, p0 + east * 8000.0, up);
    const vsg::dmat4 proj = vsg::perspective(vsg::radians(40.0), 16.0 / 9.0, 1.0, 1e6);

    ipc::AvionicsShowcaseFrameV1 av;
    av.simTime = 10.0;
    ipc::AvionicsOpticalContactWireV1 opt{};
    opt.observerSlot = 0u; opt.observerVehicleId = 1u; opt.localContactId = 7u;
    opt.targetDirEcef[0] = east.x; opt.targetDirEcef[1] = east.y; opt.targetDirEcef[2] = east.z;
    opt.skinTempK = 325.0f; opt.radiantIntensityWSr = 750.0f; opt.fovHalfRad = 0.10f;
    av.opticalContacts.push_back(opt);
    ipc::AvionicsSmsCgWireV1 sms{};
    sms.slot = 0u; sms.vehicleId = 1u; sms.c2PendingCount = 1u; sms.flags = ipc::kAvSmsC2Pending;
    std::snprintf(sms.c2Banner, sizeof sms.c2Banner, "ROLE_QB consent pending");
    av.smsCg.push_back(sms);

    vsg::CommandBuffer* dummy = nullptr;

    // Mode 0 (RefereeTruth) -> 0 ImGui vertices (zero cost)
    controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::RefereeTruth));
    fow->update(nullptr, &av, &tact, &states, &alive, &meta, 0, view, proj, 1920u, 1080u, 10.0);
    ImGui::NewFrame();
    fow->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);

    // Mode 1 (AgentFogOfWar) -> emits Agent ribbon + C2 banner + bearing ray, zero truth entities
    controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::AgentFogOfWar));
    fow->update(nullptr, &av, &tact, &states, &alive, &meta, 0, view, proj, 1920u, 1080u, 10.0);
    CHECK(fow->truthEntities().empty());
    CHECK(fow->agentRays().size() == 1u);
    ImGui::NewFrame();
    fow->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 60);

    // Mode 2 (SplitComparison) -> synchronized side-by-side Referee Truth (4) vs Agent (0 unperceived enemy tracks!)
    controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::SplitComparison));
    fow->update(nullptr, &av, &tact, &states, &alive, &meta, 0, view, proj, 1920u, 1080u, 10.0);
    CHECK(fow->truthEntities().size() == 4u);
    CHECK(fow->agentTracks().empty()); // No sensor detection yet -> Agent pane shows ZERO enemy tracks!
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        fow->record(*dummy);
        ImGui::Render();
    }
    ImGuiWindow* splitWin = ImGui::FindWindowByName("裁判真值 vs 纯智能体战争迷雾 (truth=0) 同步分屏对比###fow_split");
    REQUIRE(splitWin != nullptr);
    CHECK(splitWin->WasActive);
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 150);

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M15 MissionGui renders Replay signal-level R-D, EA jammer strobes & 360 Polar RWR", "[vis-m15][ui][mfd]") {
    initHeadlessImGui(2560.0f, 1440.0f, 1.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::Emso));
    auto mission = ui::MissionGui::create(controls);

    const auto own = makeJet(37.65, -122.42, 5000.0, 90.0);
    ipc::TacticalOverlayFrameV1 tact;
    tact.simTime = 12.0;
    ipc::TacticalRadarVolumeWireV1 r{};
    r.slot = 0u; r.vehicleId = 1u; r.rangeScaleM = 80000.0f; r.detectionRangeM = 60000.0f;
    r.burnThroughRangeM = 18000.0f; r.jammerRatioDb = 22.0f; r.azimuthHalfWidthRad = 0.6f; r.elevationHalfWidthRad = 0.2f;
    r.flags = ipc::kTactRadarSearching | ipc::kTactRadarJammed | ipc::kTactRadarElectronic;
    tact.radars.push_back(r);

    ipc::TacticalEsmRayWireV1 esm{};
    esm.observerSlot = 0u; esm.observerVehicleId = 1u; esm.emitterMode = 2u; // Illuminator / Lock!
    esm.rayDirEcef[0] = 0.7f; esm.rayDirEcef[1] = 0.7f; esm.receivedDbm = -42.0f;
    esm.flags = ipc::kTactEsmWarning;
    tact.esmRays.push_back(esm);

    ipc::AvionicsShowcaseFrameV1 av;
    av.simTime = 12.0;
    ipc::AvionicsRadarContextWireV1 ctx{};
    ctx.slot = 0u; ctx.vehicleId = 1u; ctx.flags = ipc::kAvRadarHasNotch | ipc::kAvRadarJammed | ipc::kAvRadarSignalLvl;
    ctx.jamStrobeCount = 2u;
    ctx.jamStrobeAzRad[0] = 0.18f; ctx.jamStrobeWidthRad[0] = 0.05f; ctx.jamStrobeStrengthDb[0] = 28.0f;
    ctx.jamStrobeAzRad[1] = -0.25f; ctx.jamStrobeWidthRad[1] = 0.06f; ctx.jamStrobeStrengthDb[1] = 22.0f;
    ctx.notchHalfWidthMs = 30.0f; ctx.confirmedTrackCount = 2u; ctx.tentativeTrackCount = 1u;
    av.radarContexts.push_back(ctx);

    ipc::AvionicsRangeDopplerWireV1 rd{};
    rd.slot = 0u; rd.vehicleId = 1u; rd.rows = 128u; rd.columns = 64u;
    rd.rowM = 300.0f; rd.prfHz = 12000.0f; rd.ambiguousRangeM = 12500.0f; rd.ambiguousRateMs = 180.0f;
    rd.notchMs = 25.0f; rd.altitudeM = 5000.0f; rd.peakCount = 1u; rd.peakRow[0] = 32u; rd.peakCol[0] = 30u;
    rd.db[32u * 64u + 30u] = 150u;
    std::snprintf(rd.designation, sizeof rd.designation, "AN/APG-68");
    av.rdMaps.push_back(rd);

    mission->updateReplay(&tact, &own, 0, "blue-viper-1", "f16c", 12.0, &av);
    vsg::CommandBuffer* dummy = nullptr;
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        mission->record(*dummy);
        ImGui::Render();
    }

    ImGuiWindow* radarWin = ImGui::FindWindowByName("机载雷达 - blue-viper-1###radar0");
    ImGuiWindow* rdWin = ImGui::FindWindowByName("原生距离-多普勒 AN/APG-68###rd_panel");
    ImGuiWindow* ewWin = ImGui::FindWindowByName("360° RWR 威胁环与电子战###ew_panel");
    REQUIRE(radarWin != nullptr);
    REQUIRE(rdWin != nullptr);
    REQUIRE(ewWin != nullptr);
    CHECK(radarWin->WasActive);
    CHECK(rdWin->WasActive);
    CHECK(ewWin->WasActive);
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 300);

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M15 AvionicsMfdGui renders unified HSD/DLZ/SMS/CG & MissionGui renders integrated Missile Seeker with zero cost when off", "[vis-m15][ui][mfd]") {
    initHeadlessImGui(3840.0f, 2160.0f, 1.5f);
    auto controls = std::make_shared<ui::ViewerControls>();
    auto mfd = ui::AvionicsMfdGui::create(controls);
    auto mission = ui::MissionGui::create(controls);

    std::vector<sim::VehicleState> states{makeJet(37.65, -122.42, 5200.0, 90.0)};
    std::vector<unsigned char> alive{1u};
    std::vector<ui::MonitorGui::VehicleMeta> meta{{"blue-viper-1", "jsbsim:f16c", true, "HSA"}};

    ipc::AvionicsShowcaseFrameV1 av;
    av.simTime = 14.0;
    ipc::AvionicsOpticalContactWireV1 opt{};
    opt.observerSlot = 0u; opt.observerVehicleId = 1u; opt.localContactId = 1u;
    opt.flags = ipc::kAvOptLrfActive | ipc::kAvOptTracking | ipc::kAvOptPlume;
    opt.targetDirEcef[0] = 0.6; opt.targetDirEcef[1] = 0.8;
    opt.lrfRangeM = 14200.0f; opt.lrfClosureMs = 420.0f; opt.skinTempK = 345.0f; opt.radiantIntensityWSr = 2100.0f;
    opt.fovHalfRad = 0.12f;
    std::snprintf(opt.designation, sizeof opt.designation, "AN/AAQ-40");
    av.opticalContacts.push_back(opt);

    ipc::AvionicsSmsCgWireV1 sms{};
    sms.slot = 0u; sms.vehicleId = 1u; sms.gunRoundsRemaining = 420u; sms.gunRoundsCapacity = 511u;
    sms.massKg = 11900.0f; sms.fuelKg = 2600.0f; sms.playtimeMinutes = 35.0f;
    sms.cgBodyM[0] = -0.14f; sms.emptyCgBodyM[0] = -0.32f; sms.aamReadyCount = 4u;
    sms.flags = ipc::kAvSmsHasCg | ipc::kAvSmsHasGun | ipc::kAvSmsC2Pending;
    std::snprintf(sms.c2Banner, sizeof sms.c2Banner, "ROLE_QB: Weapons Free");
    av.smsCg.push_back(sms);

    ipc::TacticalOverlayFrameV1 tact;
    tact.simTime = 14.0;
    ipc::TacticalWeaponCueWireV1 wpn{};
    wpn.slot = 0u; wpn.vehicleId = 1u; wpn.rMinM = 1200.0f; wpn.rNeM = 18000.0f; wpn.rMaxM = 48000.0f; wpn.rAeroM = 62000.0f;
    wpn.flags = ipc::kTactWeaponHasDlz | ipc::kTactWeaponInNez;
    std::snprintf(wpn.storeName, sizeof wpn.storeName, "AIM-120C");
    tact.weapons.push_back(wpn);

    ipc::TacticalRadarVolumeWireV1 sk{};
    sk.slot = 0u; sk.vehicleId = 1u; sk.mode = 1u; sk.azimuthHalfWidthRad = 1.0f; sk.elevationHalfWidthRad = 0.25f;
    sk.flags = ipc::kTactRadarSeeker | ipc::kTactRadarSttLock | ipc::kTactRadarHasTarget;
    sk.targetRangeM = 6200.0f;
    tact.radars.push_back(sk);

    mfd->update(nullptr, &av, &tact, nullptr, &states[0], &states, &alive, &meta, 0, "blue-viper-1", "f16c", 14.0);
    vsg::CommandBuffer* dummy = nullptr;

    // 1. Clean preset -> 0 ImGui vertices!
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::Clean));
    ImGui::NewFrame();
    mfd->record(*dummy);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount == 0);

    // 2. Enable unified HSD/Fire-Control/SMS panel (no hollow EOIR/SAR/PiP windows!)
    controls->workspacePreset.store(static_cast<int>(ui::WorkspacePreset::Custom));
    controls->customPanelMask.store(ui::kPanelHsdSms);
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        mfd->record(*dummy);
        ImGui::Render();
    }
    CHECK(ImGui::FindWindowByName("HSD 战术态势与火控挂载###hsd_sms_mfd") != nullptr);
    CHECK(ImGui::FindWindowByName("EO/IR 热成像吊舱 AN/AAQ-40###eoir_mfd") == nullptr);
    CHECK(ImGui::FindWindowByName("SAR / 气象 / 地形雷达 MFD###sar_wx_mfd") == nullptr);
    CHECK(ImGui::FindWindowByName("导弹导引头实时画面 PiP###seeker_pip_mfd") == nullptr);
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 200);

    // 3. Focused missile renders integrated Seeker Head directly inside kPanelRadar
    controls->customPanelMask.store(ui::kPanelRadar);
    mission->updateReplay(&tact, &states[0], 0, "viper-aim120c-1", "aim120c", 14.0, &av);
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        mission->record(*dummy);
        ImGui::Render();
    }
    ImGuiWindow* seekerWin = ImGui::FindWindowByName("导弹导引头 - viper-aim120c-1###radar0");
    REQUIRE(seekerWin != nullptr);
    CHECK(seekerWin->WasActive);
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 120);

    ImGui::DestroyContext();
}

TEST_CASE("VIS-M15 KeyHandler [F], ViewerPrefs persistence & DebriefTimeline extraction / slow-motion", "[vis-m15][ui][debrief]") {
    // 1. [F] Fog-of-War cycle while keeping [O]/[I] untouched
    auto controls = std::make_shared<ui::ViewerControls>();
    auto keys = ui::KeyHandler::create(controls);
    CHECK(controls->fogOfWarMode.load() == 0);
    for (int exp : {1, 2, 0}) {
        vsg::KeyPressEvent ev;
        ev.keyBase = vsg::KEY_f;
        keys->apply(ev);
        CHECK(ev.handled);
        CHECK(controls->fogOfWarMode.load() == exp);
    }

    // 2. ViewerPrefs VIS-M15 round-trip + clamping
    const auto pPath = std::filesystem::temp_directory_path() / "fsim_vis_m15_prefs_test.json";
    std::error_code ec;
    std::filesystem::remove(pPath, ec);
    controls->fogOfWarMode.store(2);
    controls->eoirBlackHot.store(true);
    controls->engineeringOverlayMask.store(ui::kEngRcsLoaded | ui::kEngRcsClean | ui::kEngXRay);
    controls->renderResolution.store(static_cast<int>(ui::RenderResolutionPreset::Res2K));
    const ui::ViewerPrefs cap = ui::captureViewerPrefs(*controls);
    REQUIRE(ui::saveViewerPrefs(pPath, cap));
    ui::ViewerPrefs loaded;
    REQUIRE(ui::loadViewerPrefs(pPath, loaded));
    CHECK(loaded.fogOfWarMode == 2);
    CHECK(loaded.eoirBlackHot);
    CHECK(loaded.engineeringOverlayMask == (ui::kEngRcsLoaded | ui::kEngRcsClean | ui::kEngXRay));
    CHECK(loaded.renderResolution == static_cast<int>(ui::RenderResolutionPreset::Res2K));
    std::filesystem::remove(pPath, ec);

    // 2b. Dynamic 1K / 2K / 4K render extent resolution & aspect preservation
    std::uint32_t rw = 0, rh = 0;
    ui::resolveRenderExtent(static_cast<int>(ui::RenderResolutionPreset::Res1K), 3840u, 2160u, rw, rh);
    CHECK(rw == 1920u);
    CHECK(rh == 1080u);
    ui::resolveRenderExtent(static_cast<int>(ui::RenderResolutionPreset::Res2K), 3840u, 2160u, rw, rh);
    CHECK(rw == 2560u);
    CHECK(rh == 1440u);
    ui::resolveRenderExtent(static_cast<int>(ui::RenderResolutionPreset::Res4K), 3840u, 2160u, rw, rh);
    CHECK(rw == 3840u);
    CHECK(rh == 2160u);
    // Clamps cleanly to physical monitor cap on 1440p displays
    ui::resolveRenderExtent(static_cast<int>(ui::RenderResolutionPreset::Res4K), 2560u, 1440u, rw, rh);
    CHECK(rw == 2560u);
    CHECK(rh == 1440u);
    // Ultrawide 21:9 aspect preserved & even pixel dimensions
    ui::resolveRenderExtent(static_cast<int>(ui::RenderResolutionPreset::Res1K), 5120u, 2160u, rw, rh);
    CHECK(rw == 2560u);
    CHECK(rh == 1080u);
    CHECK((rw % 2u) == 0u);
    CHECK((rh % 2u) == 0u);

    // 3. Replay-only slow-motion speed bounds
    CHECK(ui::clampReplaySpeed(0.01f) == Catch::Approx(0.05f));
    CHECK(ui::clampReplaySpeed(0.10f) == Catch::Approx(0.10f));
    CHECK(ui::clampReplaySpeed(5.0f) == Catch::Approx(2.0f));
    CHECK(ui::clampReplaySpeed(std::numeric_limits<float>::quiet_NaN()) == Catch::Approx(1.0f));

    // 4. MonitorGui renders Debrief Timeline pins & Replay speed button cleanly
    initHeadlessImGui(1920.0f, 1080.0f, 1.0f);
    controls->replayStart.store(0.0);
    controls->replayEnd.store(20.0);
    controls->simTime.store(6.5);
    controls->replaySpeed.store(0.10f);
    controls->engineeringOverlayMask.store(ui::kEngRcsLoaded);
    auto gui = ui::MonitorGui::create(controls, "回放: vis_m15_showcase.fsrec");
    gui->setEngineeringSummary("RCS(10GHz) 机头: 洁净 -20.0 / 挂载 -4.0 dBsm · 挂架增量 +12.0 dB");
    gui->setDebriefEvents({
        {2.0, 0u, ui::DebriefEventKind::Detect, "blue-viper-1 雷达建立航迹"},
        {4.5, 0u, ui::DebriefEventKind::Lock, "blue-viper-1 雷达锁定"},
        {6.2, 4u, ui::DebriefEventKind::Launch, "aim-120c 发射"},
        {13.4, 2u, ui::DebriefEventKind::Detonation, "末段杀伤 (脱靶 3.2m)"},
    });
    vsg::CommandBuffer* dummy = nullptr;
    for (int f = 0; f < 2; ++f) {
        ImGui::NewFrame();
        gui->record(*dummy);
        ImGui::Render();
    }
    ImGuiWindow* replayWin = ImGui::FindWindowByName("回放控制###replay_bar");
    REQUIRE(replayWin != nullptr);
    CHECK(replayWin->WasActive);
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 120);
    ImGui::DestroyContext();
}
