// Req #4 Tacview-Style Observation Mode & AI-Era Scenario Hub Unit Tests (CPU-only, no Vulkan device required).

#include "visualization/scene/Atmosphere.h"
#include "visualization/scene/AviationPbr.h"
#include "visualization/scene/CameraController.h"
#include "visualization/scene/CarrierVisuals.h"
#include "visualization/scene/Clouds.h"
#include "visualization/scene/RunwayVisuals.h"
#include "visualization/scene/Scattering.h"
#include "visualization/scene/Sky.h"
#include "visualization/scene/SkyDome.h"
#include "visualization/scene/VehicleVisuals.h"
#include "visualization/ui/AvionicsMfdGui.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/ScenarioHubGui.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"
#include "visualization/vfx/effects/Exhaust.h"
#include "visualization/vfx/effects/GpuParticles.h"
#include "visualization/vfx/effects/TacviewRibbon.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vsgImGui/imgui.h>
#include <vsgImGui/imgui_internal.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <string>
#include <vector>

using namespace fsim;

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

sim::VehicleState makeBankedJet(const vsg::EllipsoidModel& ell,
                                double latDeg, double lonDeg, double altM,
                                double bankDeg, double mach, double loadG, double simTime) {
    sim::VehicleState s{};
    s.simTime = simTime;
    s.latitudeRad = latDeg * kDegToRad;
    s.longitudeRad = lonDeg * kDegToRad;
    s.altitudeMslM = altM;
    s.altitudeAglM = altM;
    s.mach = mach;
    s.airspeedTrueMs = mach * 310.0;
    s.loadFactor = loadG;
    s.eulerRad[0] = bankDeg * kDegToRad;
    s.eulerRad[2] = 90.0 * kDegToRad;

    const vsg::dvec3 p = ell.convertLatLongAltitudeToECEF(vsg::dvec3(latDeg, lonDeg, altM));
    s.positionEcef[0] = p.x;
    s.positionEcef[1] = p.y;
    s.positionEcef[2] = p.z;

    const vsg::dvec3 up = vsg::normalize(p);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 north = vsg::normalize(vsg::cross(up, east));

    // Flying east: body X = east, level body Y = -north, level body Z = -up.
    // Bank right by bankDeg around body X: right' = cos(phi)*(-north) + sin(phi)*(-up).
    const double cb = std::cos(bankDeg * kDegToRad);
    const double sb = std::sin(bankDeg * kDegToRad);
    const vsg::dvec3 fwd = east;
    const vsg::dvec3 right = (-north) * cb + (-up) * sb;
    const vsg::dvec3 down = vsg::cross(fwd, right);

    s.rotationBodyToEcef[0] = fwd.x; s.rotationBodyToEcef[1] = right.x; s.rotationBodyToEcef[2] = down.x;
    s.rotationBodyToEcef[3] = fwd.y; s.rotationBodyToEcef[4] = right.y; s.rotationBodyToEcef[5] = down.y;
    s.rotationBodyToEcef[6] = fwd.z; s.rotationBodyToEcef[7] = right.z; s.rotationBodyToEcef[8] = down.z;
    s.velocityBodyMs[0] = s.airspeedTrueMs;
    return s;
}

void initHeadlessImGui(float w, float h) {
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(w, h);
    io.DeltaTime = 1.0f / 60.0f;
    unsigned char* pixels = nullptr;
    int tw = 0, th = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &tw, &th);
}

} // namespace

TEST_CASE("TacviewRibbon builds 3-D roll-banked ribbons, altitude curtains, drop-lines and adaptive grid", "[tacview][render]") {
    auto ell = vsg::EllipsoidModel::create();
    auto options = vsg::Options::create();
    world::TacviewRibbon ribbon(2, 256, 0.20, options);

    ribbon.setSlotSide(0, world::TacviewSide::Blue);
    ribbon.setSlotSide(1, world::TacviewSide::Red);
    ribbon.setSlotWingspan(0, 14.0);
    ribbon.setSlotWingspan(1, 16.0);

    // 1. Starts hidden (0 ms GPU cost), yet records lightweight flight history in background.
    REQUIRE_FALSE(ribbon.visible());
    const vsg::dvec3 eye = ell->convertLatLongAltitudeToECEF(vsg::dvec3(37.55, -122.60, 12000.0));
    const vsg::dvec3 focus = ell->convertLatLongAltitudeToECEF(vsg::dvec3(37.62, -122.55, 6000.0));

    std::vector<sim::VehicleState> states(2);
    for (int step = 0; step < 12; ++step) {
        const double t = step * 0.25;
        states[0] = makeBankedJet(*ell, 37.62, -122.60 + step * 0.002, 6000.0 + step * 30.0, 45.0, 0.92, 4.2, t);
        states[1] = makeBankedJet(*ell, 37.64, -122.40 - step * 0.002, 7000.0, 0.0, 1.45, 1.2, t);
        ribbon.update(states, t, eye, focus, 0.0, ell.get());
    }
    CHECK(ribbon.sampleCount(0) >= 10u);
    CHECK(ribbon.ribbonVertexCount(0) == 0u);
    CHECK(ribbon.curtainVertexCount(0) == 0u);
    CHECK(ribbon.gridLineVertexCount() == 0u);

    // 2. Switching to visible immediately materializes the full roll-banked ribbon, altitude curtain, drop-lines & grid!
    ribbon.setVisible(true);
    states[0] = makeBankedJet(*ell, 37.62, -122.60 + 12 * 0.002, 6360.0, 45.0, 0.95, 4.5, 3.0);
    states[1] = makeBankedJet(*ell, 37.64, -122.40 - 12 * 0.002, 7000.0, 0.0, 1.50, 1.1, 3.0);
    ribbon.update(states, 3.0, eye, focus, 0.0, ell.get());

    REQUIRE(ribbon.ribbonVertexCount(0) >= 60u);
    REQUIRE(ribbon.spineVertexCount(0) >= 10u);
    REQUIRE(ribbon.curtainVertexCount(0) >= 60u);
    REQUIRE(ribbon.dropLineVertexCount(0) >= 6u);
    REQUIRE(ribbon.gridLineVertexCount() > 100u);
    CHECK(ribbon.activeGridSpacingM() >= 1000.0);

    // 3. Verify 45-deg banked ribbon tilts vertically along localUp, whereas 0-deg level ribbon stays horizontal!
    const auto r0Verts = ribbon.ribbonVertices(0);
    const auto r1Verts = ribbon.ribbonVertices(1);
    REQUIRE(r0Verts);
    REQUIRE(r1Verts);
    const vsg::dvec3 up0 = vsg::normalize(ribbon.origin(0));
    const vsg::dvec3 up1 = vsg::normalize(ribbon.origin(1));
    const vsg::dvec3 wingVecBanked(r0Verts->at(1).x - r0Verts->at(0).x,
                                   r0Verts->at(1).y - r0Verts->at(0).y,
                                   r0Verts->at(1).z - r0Verts->at(0).z);
    const vsg::dvec3 wingVecLevel(r1Verts->at(1).x - r1Verts->at(0).x,
                                  r1Verts->at(1).y - r1Verts->at(0).y,
                                  r1Verts->at(1).z - r1Verts->at(0).z);
    const double bankedSin = std::abs(vsg::dot(vsg::normalize(wingVecBanked), up0));
    const double levelSin = std::abs(vsg::dot(vsg::normalize(wingVecLevel), up1));
    CHECK(bankedSin == Catch::Approx(std::sin(45.0 * kDegToRad)).margin(0.05));
    CHECK(levelSin < 0.05);

    // 4. Verify vertical altitude drop-line extends from flight altitude down ~6000 m to ground datum.
    const auto dropVerts = ribbon.dropLineVertices(0);
    REQUIRE(dropVerts);
    const vsg::dvec3 dropSeg(dropVerts->at(0).x - dropVerts->at(1).x,
                             dropVerts->at(0).y - dropVerts->at(1).y,
                             dropVerts->at(0).z - dropVerts->at(1).z);
    CHECK(vsg::length(dropSeg) == Catch::Approx(6000.0).margin(200.0));

    // 5. Verify all 4 color modes produce distinct high-contrast palettes.
    const auto cBlue = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::Faction, world::TacviewSide::Blue, 0.8f, 5000.f, 1.f, false);
    const auto cRed = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::Faction, world::TacviewSide::Red, 0.8f, 5000.f, 1.f, false);
    CHECK(cBlue.b > cBlue.r + 0.4f);
    CHECK(cRed.r > cRed.b + 0.4f);

    const auto cSub = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::Mach, world::TacviewSide::Blue, 0.35f, 5000.f, 1.f, false);
    const auto cSup = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::Mach, world::TacviewSide::Blue, 2.20f, 5000.f, 1.f, false);
    CHECK(cSub.b > cSub.r + 0.3f);
    CHECK(cSup.r > cSup.b + 0.4f);

    const auto cLow = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::Altitude, world::TacviewSide::Blue, 0.8f, 200.f, 1.f, false);
    const auto cHigh = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::Altitude, world::TacviewSide::Blue, 0.8f, 19500.f, 1.f, false);
    CHECK(cLow.g > cLow.r + 0.3f);
    CHECK(cHigh.b > cHigh.g + 0.3f);

    const auto c1G = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::LoadG, world::TacviewSide::Blue, 0.8f, 5000.f, 1.0f, false);
    const auto c9G = world::TacviewRibbon::evaluateColor(world::TacviewColorMode::LoadG, world::TacviewSide::Blue, 0.8f, 5000.f, 9.0f, false);
    CHECK(c1G.b > c1G.r + 0.3f);
    CHECK(c9G.r > c9G.b + 0.5f);

    // 6. clear() resets sample rings cleanly.
    ribbon.clear();
    CHECK(ribbon.sampleCount(0) == 0u);
    CHECK(ribbon.ribbonVertexCount(0) == 0u);
}

TEST_CASE("Tacview ViewMode toggles, hotkey [V], ViewerPrefs round-trip and MonitorGui headless render", "[tacview][ui]") {
    auto controls = std::make_shared<ui::ViewerControls>();

    // Default state is strictly Realistic (clouds & smoke ON, ribbons OFF -> 100% legacy behavior).
    const auto defEff = ui::resolveEffectiveViewState(*controls);
    CHECK_FALSE(defEff.isTacview);
    CHECK_FALSE(defEff.stripClouds);
    CHECK_FALSE(defEff.stripSmoke);
    CHECK_FALSE(defEff.showRibbons);
    CHECK_FALSE(defEff.showGrid);
    CHECK_FALSE(defEff.showBvrGlyphs);

    // Pressing [V] switches cleanly into Tacview mode (clouds & smoke stripped, ribbons/curtains/grid/BVR glyphs ON).
    auto keys = ui::KeyHandler::create(controls);
    vsg::KeyPressEvent ev;
    ev.keyBase = vsg::KEY_v;
    keys->apply(ev);
    CHECK(ev.handled);
    const auto tacEff = ui::resolveEffectiveViewState(*controls);
    CHECK(tacEff.isTacview);
    CHECK(tacEff.stripClouds);
    CHECK(tacEff.stripSmoke);
    CHECK(tacEff.showRibbons);
    CHECK(tacEff.showCurtain);
    CHECK(tacEff.showGrid);
    CHECK(tacEff.showBvrGlyphs);

    // Pressing [Esc] toggles Aerospace Command Center; [Shift+Esc] requests viewer quit.
    CHECK_FALSE(controls->scenarioHubOpen.load(std::memory_order_relaxed));
    CHECK_FALSE(controls->quit.load(std::memory_order_relaxed));
    {
        vsg::KeyPressEvent escOpen;
        escOpen.keyBase = vsg::KEY_Escape;
        keys->apply(escOpen);
        CHECK(escOpen.handled);
        CHECK(controls->scenarioHubOpen.load(std::memory_order_relaxed));
        CHECK_FALSE(controls->quit.load(std::memory_order_relaxed));

        vsg::KeyPressEvent escClose;
        escClose.keyBase = vsg::KEY_Escape;
        keys->apply(escClose);
        CHECK(escClose.handled);
        CHECK_FALSE(controls->scenarioHubOpen.load(std::memory_order_relaxed));
        CHECK_FALSE(controls->quit.load(std::memory_order_relaxed));

        vsg::KeyPressEvent shiftEscQuit;
        shiftEscQuit.keyBase = vsg::KEY_Escape;
        shiftEscQuit.keyModifier = vsg::MODKEY_Shift;
        keys->apply(shiftEscQuit);
        CHECK(shiftEscQuit.handled);
        CHECK(controls->quit.load(std::memory_order_relaxed));
        controls->quit.store(false, std::memory_order_relaxed);
    }

    // ViewerPrefs round-trips Tacview settings cleanly to/from JSON.
    controls->ribbonColorMode.store(static_cast<int>(ui::RibbonColorMode::LoadG), std::memory_order_relaxed);
    controls->ribbonLengthSeconds.store(90.0f, std::memory_order_relaxed);
    const ui::ViewerPrefs captured = ui::captureViewerPrefs(*controls);
    const auto tmpFile = std::filesystem::temp_directory_path() / "fsim_test_tacview_prefs.json";
    REQUIRE(ui::saveViewerPrefs(tmpFile, captured));
    ui::ViewerPrefs loaded;
    REQUIRE(ui::loadViewerPrefs(tmpFile, loaded));
    std::error_code ec;
    std::filesystem::remove(tmpFile, ec);
    CHECK(loaded == captured);
    CHECK(loaded.viewMode == static_cast<int>(ui::ViewMode::Tacview));
    CHECK(loaded.ribbonColorMode == static_cast<int>(ui::RibbonColorMode::LoadG));
    CHECK(loaded.ribbonLengthSeconds == Catch::Approx(90.0f));

    // Render MonitorGui headlessly in Tacview mode with BVR silhouettes & velocity vectors.
    initHeadlessImGui(1920.0f, 1080.0f);
    auto gui = ui::MonitorGui::create(controls, "f16c");
    ui::MonitorGui::Label lbl;
    lbl.x = 640.0f;
    lbl.y = 420.0f;
    lbl.text = "blue-viper-1 · M0.92 · 9.0km · 4.2G";
    lbl.selected = true;
    lbl.iconKind = 1u;
    lbl.glyph = ui::MonitorGui::LabelGlyph::Fighter;
    lbl.tacviewGlyph = true;
    lbl.hasVelocityVec = true;
    lbl.velTipX = 710.0f;
    lbl.velTipY = 395.0f;
    gui->setLabels({lbl});

    ImGui::NewFrame();
    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    gui->record(*dummyCb);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 0);
    ImGui::DestroyContext();
}

TEST_CASE("ScenarioHubGui discovers all 9 flagship fsim.scenario.v1 specs and renders studio drawer", "[scenario_hub][ui]") {
#ifdef FSIM_TEST_SCENARIOS_DIR
    const std::filesystem::path scenariosDir(FSIM_TEST_SCENARIOS_DIR);
#else
    const std::filesystem::path scenariosDir("scenarios");
#endif
    const auto cards = ui::ScenarioHubGui::scanScenarios(scenariosDir);
    REQUIRE(cards.size() == 9u);

    std::set<std::string> ids;
    for (const auto& c : cards) {
        ids.insert(c.id);
        CHECK_FALSE(c.titleZh.empty());
        CHECK_FALSE(c.subtitle.empty());
        CHECK_FALSE(c.summaryZh.empty());
        CHECK_FALSE(c.category.empty());
        CHECK_FALSE(c.locationLabel.empty());
        CHECK(c.aircraftCount >= 2u);
        CHECK(c.mapEntities.size() >= c.aircraftCount);
        CHECK((c.recommendedViewMode == "tacview" || c.recommendedViewMode == "realistic"));
    }
    CHECK(ids.count("bvr_1v1_fox3") == 1u);
    CHECK(ids.count("bvr_4v4_awacs_ew") == 1u);
    CHECK(ids.count("carrier_case1_ops") == 1u);
    CHECK(ids.count("tanker_refuel_wing") == 1u);
    CHECK(ids.count("dogfight_wvr_2v2") == 1u);
    CHECK(ids.count("rcs_engineering_proving_ground") == 1u);
    CHECK(ids.count("plan_carrier_strike_group") == 1u);
    CHECK(ids.count("fujian_cv18_emals_ops") == 1u);
    CHECK(ids.count("usn_nimitz_ford_duel_ops") == 1u);

    // Malformed / wrong-schema JSON must be rejected explicitly.
    const auto badFile = std::filesystem::temp_directory_path() / "fsim_bad_scenario.json";
    {
        std::ofstream out(badFile);
        out << R"({"schema":"wrong.v0","id":"bad"})";
    }
    ui::ScenarioCard badCard;
    std::string err;
    CHECK_FALSE(ui::ScenarioHubGui::parseScenarioCard(badFile, badCard, &err));
    CHECK_FALSE(err.empty());
    std::error_code ec;
    std::filesystem::remove(badFile, ec);

    // Headless ImGui render of ScenarioHubGui drawer when toggled open (including all 4 tabs + product fonts at 4K DPI).
    ImGui::CreateContext();
    {
        auto& io = ImGui::GetIO();
        io.IniFilename = nullptr;
        io.DisplaySize = ImVec2(3840.0f, 2160.0f);
        io.DeltaTime = 1.0f / 60.0f;

        // Match main.cpp exact font stack: default 21px * 1.5 HUD font + 5-tier installProductFonts!
        const std::filesystem::path msyhPath("C:/Windows/Fonts/msyh.ttc");
        if (std::filesystem::is_regular_file(msyhPath)) {
            static ImVector<ImWchar> testGlyphRanges;
            testGlyphRanges.clear();
            ImFontGlyphRangesBuilder b;
            b.AddRanges(io.Fonts->GetGlyphRangesDefault());
            b.AddRanges(io.Fonts->GetGlyphRangesChineseSimplifiedCommon());
            b.AddText(ui::ScenarioHubGui::productGlyphSeedText());
            b.BuildRanges(&testGlyphRanges);
            ImFontConfig cfg;
            cfg.OversampleH = 2;
            cfg.OversampleV = 1;
            cfg.PixelSnapH = true;
            REQUIRE(io.Fonts->AddFontFromFileTTF(msyhPath.string().c_str(), std::round(21.0f * 1.5f), &cfg, testGlyphRanges.Data) != nullptr);
            const auto pf = ui::ScenarioHubGui::installProductFonts(io, msyhPath, 1.5f);
            CHECK(pf.loaded);
            CHECK(pf.title != nullptr);
            CHECK(pf.header != nullptr);
            CHECK(pf.cardTitle != nullptr);
            CHECK(pf.body != nullptr);
            CHECK(pf.micro != nullptr);
        }
        unsigned char* pixels = nullptr;
        int tw = 0, th = 0;
        io.Fonts->GetTexDataAsRGBA32(&pixels, &tw, &th);
        REQUIRE(pixels != nullptr);
        CHECK(tw > 0);
        CHECK(th > 0);
        CHECK(tw <= 8192);
        CHECK(th <= 8192);
    }

    auto controls = std::make_shared<ui::ViewerControls>();
    auto hub = ui::ScenarioHubGui::create(controls);
    hub->setOpen(true);
    CHECK(hub->isOpen());
    hub->setScenarios(cards);
    CHECK(hub->selectScenarioById("plan_carrier_strike_group"));
    hub->setReplays(ui::ScenarioHubGui::scanReplays(scenariosDir.parent_path() / "recordings"));
    hub->setLiveSessions({ui::LiveSessionInfo{"arena-train-01", 4242ull, 8u, "实时共享内存训练世界", false}});

    auto gui = ui::MonitorGui::create(controls, "回放: plan_carriers_cv16_cv17_cv18.fsrec");
    const auto planChapters = ui::DebriefTimeline::defaultChaptersForReplay("recordings/plan_carriers_cv16_cv17_cv18.fsrec");
    REQUIRE(planChapters.size() == 6u);
    gui->setReplayChapters(planChapters);
    controls->replayStart.store(0.0, std::memory_order_relaxed);
    controls->replayEnd.store(38.0, std::memory_order_relaxed);
    controls->simTime.store(4.1, std::memory_order_relaxed);
    controls->weatherPreset.store(static_cast<int>(ui::WeatherPreset::Few), std::memory_order_relaxed);

    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    for (int tab = 0; tab < 4; ++tab) {
        hub->setActiveTab(static_cast<ui::HubTab>(tab));
        ImGui::NewFrame();
        gui->record(*dummyCb);
        hub->record(*dummyCb);
        ImGui::Render();
        CHECK(ImGui::GetDrawData()->TotalVtxCount > 100);
    }
    // Closing the Command Center exposes the bottom Replay Bar with Chapter Jump Chips cleanly.
    hub->setOpen(false);
    CHECK_FALSE(hub->isOpen());
    ImGui::NewFrame();
    gui->record(*dummyCb);
    hub->record(*dummyCb);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 100);
    ImGui::DestroyContext();
}

TEST_CASE("CarrierVisuals builds Hangar-grade CVN-78 PBR hull, upward-normal arresting wires and Kelvin wake", "[tacview][carrier][render]") {
    const effects::CarrierGeometry geom{};

    std::vector<vsg::vec3> pos, norm;
    std::vector<vsg::vec4> mat, col;
    const auto stats = world::CarrierVisuals::buildDetailedCarrierMesh(geom, pos, norm, mat, col);
    REQUIRE(pos.size() > 1500u);
    REQUIRE(stats.hullVertices + stats.markingVertices == pos.size());
    REQUIRE(norm.size() == pos.size());
    REQUIRE(mat.size() == pos.size());
    REQUIRE(col.size() == pos.size());

    const float deckZ = -static_cast<float>(geom.deckHeightMslM);
    float minZ = 1e9f;
    float maxZ = -1e9f;
    std::size_t upwardDeckNormals = 0;
    for (std::size_t i = 0; i < pos.size(); ++i) {
        REQUIRE(std::isfinite(pos[i].x));
        REQUIRE(std::isfinite(pos[i].y));
        REQUIRE(std::isfinite(pos[i].z));
        const float nLen = vsg::length(norm[i]);
        CHECK(nLen == Catch::Approx(1.0f).margin(0.05f));
        minZ = std::min(minZ, pos[i].z);
        maxZ = std::max(maxZ, pos[i].z);
        // Ship frame uses -z = UP: flight deck sits at z = -deckHeightMslM with normal.z < -0.9
        if (std::abs(pos[i].z - deckZ) < 0.35f && norm[i].z < -0.9f) ++upwardDeckNormals;
    }
    CHECK(minZ < deckZ - 18.0f); // Island + mast rise >18 m above flight deck
    CHECK(maxZ > 4.0f);          // Underwater hull extends below waterline (z=0)
    CHECK(upwardDeckNormals > 60u);

    // Dynamic ocean-surface Kelvin V-wake & propeller wash skirt
    std::vector<vsg::vec3> wPos;
    std::vector<vsg::vec2> wCoords;
    const auto wakeVerts = world::CarrierVisuals::buildWakeSkirtMesh(geom, wPos, wCoords);
    REQUIRE(wakeVerts >= 120u);
    REQUIRE(wPos.size() == wakeVerts);
    REQUIRE(wCoords.size() == wakeVerts);
    float wakeMinX = 1e9f, wakeMaxY = 0.0f;
    for (const auto& p : wPos) {
        wakeMinX = std::min(wakeMinX, p.x);
        wakeMaxY = std::max(wakeMaxY, std::abs(p.y));
    }
    CHECK(wakeMinX < -450.0f); // Expanding wake reaches >450 m astern
    CHECK(wakeMaxY > 140.0f);  // 19.5-deg Kelvin arms spread wide

    // Verify arresting wire dynamic V-stretch when trapped
    std::vector<vsg::vec3> wireV(world::CarrierVisuals::kWireVertexCount);
    std::vector<vsg::vec4> wireC(world::CarrierVisuals::kWireVertexCount);
    effects::CarrierVisualOverlayState ov{};
    ov.carrierId = 1u;
    ov.wireEngaged[2] = true; // 3-wire trap
    ov.wireHookShipLocal[2] = {-42.0, -8.0, -geom.deckHeightMslM - 0.5};
    ov.wireTensionN[2] = 650000.0;
    world::CarrierVisuals::fillDynamicWireVertices(geom, ov, wireV.data(), wireC.data(), wireV.size());
    bool foundHookApex = false;
    for (const auto& p : wireV) {
        if (std::abs(p.x - (-42.0f)) < 1.0f && std::abs(p.y - (-8.0f)) < 1.0f) foundHookApex = true;
    }
    CHECK(foundHookApex);

    // End-to-end CarrierVisuals construction, sun update and frame update (CPU-only)
    auto options = vsg::Options::create();
    world::CarrierVisuals visuals(options);
    REQUIRE(visuals.node());

    effects::CarrierState cs{};
    cs.id = 1u;
    cs.name = "CVN-78";
    cs.latitudeRad = 36.8 * kDegToRad;
    cs.longitudeRad = -75.5 * kDegToRad;
    cs.steadyHeadingRad = 0.5;
    cs.yawRad = 0.5;
    cs.steadySpeedMs = 13.0;
    cs.seaState = 3;
    visuals.setSunDirection(vsg::dvec3(0.5, 0.5, 0.7));
    visuals.update({cs}, {ov}, 12.5, 1.0f);
    CHECK(visuals.activeCarrierCount() == 1u);
}

TEST_CASE("True 3-D Tacview shader palettes, adaptive screen-space auto-scaling and static-exhaust suppression", "[tacview][render]") {
    // 1. Tacview 3-D entity shader compiles cleanly and produces distinct force-colored palettes
    world::TacviewEntityShaderLibrary lib;
    REQUIRE(lib.valid());

    vsg::vec4 blueB, blueR, redB, redR, wpnB, wpnR, selB, selR;
    world::tacviewColorsForForce(world::TacviewForce::Blue, false, blueB, blueR);
    world::tacviewColorsForForce(world::TacviewForce::Red, false, redB, redR);
    world::tacviewColorsForForce(world::TacviewForce::Weapon, false, wpnB, wpnR);
    world::tacviewColorsForForce(world::TacviewForce::Blue, true, selB, selR);

    CHECK(blueB.z > blueB.x + 0.5f); // Sapphire Blue
    CHECK(redB.x > redB.z + 0.5f);   // Crimson Red
    CHECK(wpnB.x > 0.8f);            // Solar Amber-Gold weapon
    CHECK(wpnB.y > 0.4f);
    CHECK(selB.z > selB.x + 0.5f);   // Selected retains Blue team body identity
    CHECK(selR.x > 1.5f);            // Selected Imperial Gold Fresnel rim glow
    CHECK(selR.y > 1.2f);

    // 2. Adaptive 3-D mesh scaling math: strictly 1:1 close up, smooth growth across BVR, clamped <= 420x (aircraft) / 580x (missiles)
    const double fovY = 45.0 * kDegToRad;
    CHECK(world::VehicleVisuals::computeTacviewScale(50.0, fovY, 2160.0, 9.5, false) == Catch::Approx(1.0));
    CHECK(world::VehicleVisuals::computeTacviewScale(240.0, fovY, 2160.0, 9.5, false) == Catch::Approx(1.0));
    const double s360 = world::VehicleVisuals::computeTacviewScale(360.0, fovY, 2160.0, 9.5, false);
    const double s5km = world::VehicleVisuals::computeTacviewScale(5000.0, fovY, 2160.0, 9.5, false);
    const double s25km = world::VehicleVisuals::computeTacviewScale(25000.0, fovY, 2160.0, 9.5, false);
    const double s200km = world::VehicleVisuals::computeTacviewScale(200000.0, fovY, 2160.0, 9.5, false);
    CHECK(s360 >= 1.0);
    CHECK(s5km > 8.0);
    CHECK(s25km > s5km * 3.0);
    CHECK(s25km <= 420.0);
    CHECK(s200km == Catch::Approx(420.0));

    // Missile target size stays proportionally smaller than a fighter at the same range
    const double msl5km = world::VehicleVisuals::computeTacviewScale(5000.0, fovY, 2160.0, 1.85, true);
    CHECK(msl5km * 1.85 < s5km * 9.5);

    // 3. Force classification covers callsigns, types and weapons
    CHECK(world::VehicleVisuals::classifyTacviewForce("blue-raptor-1", "", "jsbsim:f22a") == world::TacviewForce::Blue);
    CHECK(world::VehicleVisuals::classifyTacviewForce("red-dragon-2", "", "jsbsim:j20a") == world::TacviewForce::Red);
    CHECK(world::VehicleVisuals::classifyTacviewForce("viper-msl-1", "missile", "jsbsim:aim120c") == world::TacviewForce::Weapon);
    CHECK(world::VehicleVisuals::classifyTacviewForce("civilian-1", "", "jsbsim:c172") == world::TacviewForce::Neutral);

    // 4. Live VehicleVisuals switching: 1.0x in Realistic, auto-scaled 3-D mesh in Tacview
    auto ell = vsg::EllipsoidModel::create();
    auto options = vsg::Options::create();
    world::VehicleVisuals::Settings vs{};
    vs.exhaust = false;
    world::VehicleVisuals visuals(2, vs, options);
    visuals.setSlotForce(0, world::TacviewForce::Blue);
    visuals.setSlotForce(1, world::TacviewForce::Red);

    std::vector<sim::VehicleState> states(2);
    states[0] = makeBankedJet(*ell, 37.60, -122.50, 9000.0, 30.0, 1.05, 2.0, 1.0);
    states[1] = makeBankedJet(*ell, 37.60, -122.20, 9500.0, -25.0, 1.15, 1.5, 1.0);

    // Realistic mode: strictly 1:1 scale
    visuals.update(states);
    CHECK(visuals.slotVisualScale(0) == Catch::Approx(1.0));
    CHECK(visuals.slotVisualScale(1) == Catch::Approx(1.0));
    const auto mReal = visuals.modelTransform(0);
    CHECK(vsg::length(vsg::dvec3(mReal[0][0], mReal[0][1], mReal[0][2])) == Catch::Approx(1.0).margin(1e-4));

    // Tacview mode from 20 km camera eye: scales smoothly > 20x
    world::VehicleVisuals::TacviewCamera cam;
    cam.eyeEcef = ell->convertLatLongAltitudeToECEF(vsg::dvec3(37.42, -122.50, 12000.0));
    cam.fovYRad = fovY;
    cam.viewportHeightPx = 2160.0;
    cam.valid = true;
    visuals.setTacviewMode(true, cam);
    visuals.setSelected(0);
    visuals.update(states);
    CHECK(visuals.tacviewMode());
    CHECK(visuals.slotVisualScale(0) > 20.0);
    CHECK(visuals.slotVisualScale(0) <= 120.0);
    const auto mTac = visuals.modelTransform(0);
    CHECK(vsg::length(vsg::dvec3(mTac[0][0], mTac[0][1], mTac[0][2])) ==
          Catch::Approx(visuals.slotVisualScale(0)).margin(1e-3));

    // Switching back to Realistic resets visual scale cleanly to 1.0
    visuals.setTacviewMode(false);
    CHECK(visuals.slotVisualScale(0) == Catch::Approx(1.0));
    visuals.update(states);
    const auto mBack = visuals.modelTransform(0);
    CHECK(vsg::length(vsg::dvec3(mBack[0][0], mBack[0][1], mBack[0][2])) == Catch::Approx(1.0).margin(1e-4));
}

TEST_CASE("Tacview HUD de-overlap and ScenarioHub UTF-8 truncation render cleanly under clustered 4K BVR load", "[tacview][ui]") {
    initHeadlessImGui(3840.0f, 2160.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->viewMode.store(static_cast<int>(ui::ViewMode::Tacview), std::memory_order_relaxed);
    controls->topBarBottomPx.store(64.0f, std::memory_order_relaxed);
    controls->rightDockLeftPx.store(3100.0f, std::memory_order_relaxed);

    auto gui = ui::MonitorGui::create(controls, "f22a");
    std::vector<ui::MonitorGui::Label> labels;
    for (int i = 0; i < 6; ++i) {
        ui::MonitorGui::Label l;
        l.x = 1820.0f + static_cast<float>(i % 3) * 28.0f;
        l.y = 900.0f + static_cast<float>(i / 3) * 24.0f;
        l.text = (i < 3 ? "blue-raptor-" : "red-dragon-") + std::to_string(i + 1) +
                 (i < 3 ? " · F-22A | M1.03 · 9.5km · 1.0G" : " · J-20A | M1.12 · 9.8km · 2.4G");
        l.selected = (i == 0);
        l.iconKind = (i < 3) ? 1u : 2u;
        l.glyph = ui::MonitorGui::LabelGlyph::Fighter;
        l.tacviewGlyph = true;
        l.hasVelocityVec = true;
        l.velTipX = l.x + 68.0f;
        l.velTipY = l.y - 24.0f;
        labels.push_back(std::move(l));
    }
    gui->setLabels(std::move(labels));

    // Also render ScenarioHubGui with long multi-byte Chinese summaries forcing truncation
    controls->scenarioHubOpen.store(true, std::memory_order_relaxed);
    auto hub = ui::ScenarioHubGui::create(controls);
    ui::ScenarioCard longCard;
    longCard.id = "utf8_trunc_test";
    longCard.titleZh = "超视距中距协同空战演练";
    longCard.categoryZh = "超视距空战";
    longCard.summaryZh = "蓝方四机编队在预警机协同引导下开展超视距中距导弹交战并检验电子对抗与数据链融合能力演示长文本截断测试";
    longCard.recommendedViewMode = "tacview";
    longCard.aircraftCount = 8;
    longCard.blueCount = 4;
    longCard.redCount = 4;
    longCard.rosterPreview = "F-22A x4, J-20A x4";
    hub->setScenarios({longCard});

    ImGui::NewFrame();
    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    gui->record(*dummyCb);
    hub->record(*dummyCb);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 0);
    ImGui::DestroyContext();
}

TEST_CASE("CarrierVisuals dispatches all 6 US & Chinese carrier classes with factual geometry, ski-jump ramps and aircraft shadow casters",
          "[tacview][carrier][render]") {
    using VC = world::CarrierVisualClass;

    // 1. Verify factual identity resolution across all active USN & PLAN classes + arbitrary 2-digit hull numbers
    const auto cvn68 = world::CarrierVisuals::resolveCarrierIdentity("CVN-68");
    CHECK(cvn68.visualClass == VC::NimitzCvn68);
    CHECK(cvn68.hullNumber == "68");
    CHECK(cvn68.lengthM == Catch::Approx(332.8).margin(0.2));
    CHECK(cvn68.catapultCount == 4u);
    CHECK(cvn68.wireCount == 4u);
    CHECK(cvn68.elevatorCount == 4u);
    CHECK_FALSE(cvn68.isStobar);
    CHECK_FALSE(cvn68.isPlan);

    const auto cvn71 = world::CarrierVisuals::resolveCarrierIdentity("USS Theodore Roosevelt (CVN-71)");
    CHECK(cvn71.visualClass == VC::NimitzCvn68);
    CHECK(cvn71.hullNumber == "71");

    const auto cvn76 = world::CarrierVisuals::resolveCarrierIdentity("CVN-76");
    CHECK(cvn76.visualClass == VC::NimitzReaganCvn76);
    CHECK(cvn76.hullNumber == "76");
    CHECK(cvn76.catapultCount == 4u);
    CHECK(cvn76.wireCount == 3u);
    CHECK(cvn76.elevatorCount == 4u);

    const auto cvn77 = world::CarrierVisuals::resolveCarrierIdentity("CVN-77");
    CHECK(cvn77.visualClass == VC::NimitzReaganCvn76);
    CHECK(cvn77.hullNumber == "77");
    CHECK(cvn77.wireCount == 3u);

    const auto cvn78 = world::CarrierVisuals::resolveCarrierIdentity("CVN-78");
    CHECK(cvn78.visualClass == VC::FordCvn78);
    CHECK(cvn78.hullNumber == "78");
    CHECK(cvn78.lengthM == Catch::Approx(337.0).margin(0.2));
    CHECK(cvn78.catapultCount == 4u);
    CHECK(cvn78.wireCount == 3u);
    CHECK(cvn78.elevatorCount == 3u);
    CHECK(cvn78.isEmals);

    const auto cvn79 = world::CarrierVisuals::resolveCarrierIdentity("CVN-79");
    CHECK(cvn79.visualClass == VC::FordCvn78);
    CHECK(cvn79.hullNumber == "79");

    const auto cv16 = world::CarrierVisuals::resolveCarrierIdentity("CV-16 Liaoning");
    CHECK(cv16.visualClass == VC::Type001LiaoningCv16);
    CHECK(cv16.hullNumber == "16");
    CHECK(cv16.lengthM == Catch::Approx(304.5).margin(0.2));
    CHECK(cv16.skiJumpExitDeg == Catch::Approx(14.0).margin(0.1));
    CHECK(cv16.catapultCount == 0u);
    CHECK(cv16.stobarSpotCount == 3u);
    CHECK(cv16.wireCount == 4u);
    CHECK(cv16.elevatorCount == 2u);
    CHECK(cv16.isPlan);
    CHECK(cv16.isStobar);

    const auto cv17 = world::CarrierVisuals::resolveCarrierIdentity("Shandong");
    CHECK(cv17.visualClass == VC::Type002ShandongCv17);
    CHECK(cv17.hullNumber == "17");
    CHECK(cv17.lengthM == Catch::Approx(308.0).margin(0.5));
    CHECK(cv17.skiJumpExitDeg == Catch::Approx(12.0).margin(0.1));
    CHECK(cv17.catapultCount == 0u);
    CHECK(cv17.stobarSpotCount == 3u);
    CHECK(cv17.wireCount == 4u);
    CHECK(cv17.elevatorCount == 2u);
    CHECK(cv17.isPlan);
    CHECK(cv17.isStobar);

    const auto cv18 = world::CarrierVisuals::resolveCarrierIdentity("CV-18 Fujian");
    CHECK(cv18.visualClass == VC::Type003FujianCv18);
    CHECK(cv18.hullNumber == "18");
    CHECK(cv18.lengthM == Catch::Approx(316.0).margin(0.2));
    CHECK(cv18.catapultCount == 3u); // EXACTLY 3 EMALS catapults (2 bow + 1 angled waist)
    CHECK(cv18.wireCount == 4u);
    CHECK(cv18.elevatorCount == 2u);
    CHECK(cv18.isPlan);
    CHECK_FALSE(cv18.isStobar);
    CHECK(cv18.isEmals);

    // 2. Verify smooth curved ski-jump ramp elevation (ship +z down -> higher bow = more negative Z)
    const double cv16MidZ = world::CarrierVisuals::deckSurfaceZLocal(cv16, 0.0, 0.0);
    const double cv16BowZ = world::CarrierVisuals::deckSurfaceZLocal(cv16, 0.5 * cv16.lengthM - 1.0, 0.0);
    const double cv17MidZ = world::CarrierVisuals::deckSurfaceZLocal(cv17, 0.0, 0.0);
    const double cv17BowZ = world::CarrierVisuals::deckSurfaceZLocal(cv17, 0.5 * cv17.lengthM - 1.0, 0.0);
    const double cv18MidZ = world::CarrierVisuals::deckSurfaceZLocal(cv18, 0.0, 0.0);
    const double cv18BowZ = world::CarrierVisuals::deckSurfaceZLocal(cv18, 0.5 * cv18.lengthM - 1.0, 0.0);
    const double cv16Rise = cv16MidZ - cv16BowZ;
    const double cv17Rise = cv17MidZ - cv17BowZ;
    CHECK(cv16Rise > 5.0);                // 14.0 deg curved STOBAR ramp rises cleanly above flat deck
    CHECK(cv17Rise > 4.0);                // 12.0 deg curved STOBAR ramp rises cleanly above flat deck
    CHECK(cv16Rise > cv17Rise + 0.5);     // 14 deg Liaoning ramp rises higher than 12 deg Shandong ramp
    CHECK(std::abs(cv18MidZ - cv18BowZ) < 1e-4); // Fujian is strictly flat CATOBAR

    // 2b. Verify 0.000 mm parity between CarrierVisuals::deckSurfaceZLocal and physics CarrierGeometry::deckSurfaceHeightLocalM
    const auto sim16 = effects::makeCarrierGeometry(effects::CarrierClass::Type001LiaoningCv16);
    const auto sim17 = effects::makeCarrierGeometry(effects::CarrierClass::Type002ShandongCv17);
    const auto sim18 = effects::makeCarrierGeometry(effects::CarrierClass::Type003FujianCv18);
    for (int s = 0; s <= 10; ++s) {
        const double f = static_cast<double>(s) / 10.0;
        const double x16 = sim16.skiJumpStartXM + f * sim16.skiJumpLengthM;
        const double x17 = sim17.skiJumpStartXM + f * sim17.skiJumpLengthM;
        CHECK(world::CarrierVisuals::deckSurfaceZLocal(cv16, x16, 0.0) ==
              Catch::Approx(-sim16.deckSurfaceHeightLocalM(x16, 0.0)).margin(1e-6));
        CHECK(world::CarrierVisuals::deckSurfaceZLocal(cv17, x17, 0.0) ==
              Catch::Approx(-sim17.deckSurfaceHeightLocalM(x17, 0.0)).margin(1e-6));
    }
    CHECK(world::CarrierVisuals::deckSurfaceZLocal(cv18, 0.0, 0.0) ==
          Catch::Approx(-sim18.deckSurfaceHeightLocalM(0.0, 0.0)).margin(1e-6));

    // 3. Build every class static PBR mesh and validate finite vertices & unit normals
    const effects::CarrierGeometry geom{};
    const std::vector<world::CarrierVisuals::ResolvedCarrierIdentity> allClasses{cvn68, cvn76, cvn78, cv16, cv17, cv18};
    float usnMaxHullLuma = 0.0f;
    float planMinHullLuma = 1.0f;
    for (const auto& id : allClasses) {
        std::vector<vsg::vec3> pos, norm;
        std::vector<vsg::vec4> mat, col;
        const auto stats = world::CarrierVisuals::buildDetailedCarrierMeshForClass(id, geom, pos, norm, mat, col, true);
        REQUIRE(pos.size() > 1600u);
        REQUIRE(stats.hullVertices + stats.markingVertices == pos.size());
        REQUIRE(norm.size() == pos.size());
        REQUIRE(mat.size() == pos.size());
        REQUIRE(col.size() == pos.size());
        // Carrier local mesh is NED (+X bow, +Y starboard, +Z DOWN; flight deck at zDeck = -id.deckHeightMslM)
        // Material vec4 layout is (matId, metallic, roughness, ao).
        const float zDeck = -static_cast<float>(id.deckHeightMslM);
        float hullLumaSum = 0.0f;
        std::size_t hullLumaCount = 0u;
        std::size_t yellowCraneVerts = 0u;
        float maxBowXUnderwater = -1e9f;
        bool dbrAftFace = false, dbrStbdFwdFace = false, dbrPortFwdFace = false;
        for (std::size_t i = 0; i < pos.size(); ++i) {
            REQUIRE(std::isfinite(pos[i].x));
            REQUIRE(std::isfinite(pos[i].y));
            REQUIRE(std::isfinite(pos[i].z));
            CHECK(vsg::length(norm[i]) == Catch::Approx(1.0f).margin(0.05f));
            // Hull side steel (matId == 1, below flight deck and above waterline, excluding white hull stencils)
            if (std::abs(mat[i].x - 1.0f) < 0.2f && pos[i].z > zDeck + 1.0f && pos[i].z < -1.0f && col[i].r < 0.72f) {
                hullLumaSum += (col[i].r + col[i].g + col[i].b) / 3.0f;
                ++hullLumaCount;
            }
            // Bright yellow Tilly crane parked starboard beside island (y near 26.8 m, aft of bow ski-jump)
            if (pos[i].z < zDeck - 0.8f && pos[i].x < 40.0f && std::abs(pos[i].y - 26.8f) < 5.5f &&
                col[i].r > 0.85f && col[i].g > 0.65f && col[i].b < 0.22f) {
                ++yellowCraneVerts;
            }
            // Underwater bow region (below sea level z > 1.5f)
            if (pos[i].z > 1.5f) {
                maxBowXUnderwater = std::max(maxBowXUnderwater, pos[i].x);
            }
            // CVN-78 Dual Band Radar (DBR) 3-face / 6-panel 120-deg AESA arrays (matId == 5 = kMatSpyRadar)
            if (id.visualClass == VC::FordCvn78 && pos[i].z < zDeck - 18.0f &&
                std::abs(mat[i].x - 5.0f) < 0.2f) {
                if (norm[i].x < -0.55f) dbrAftFace = true;
                if (norm[i].x > 0.25f && norm[i].y > 0.55f) dbrStbdFwdFace = true;
                if (norm[i].x > 0.25f && norm[i].y < -0.55f) dbrPortFwdFace = true;
            }
        }
        REQUIRE(hullLumaCount > 10u);
        const float avgHullLuma = hullLumaSum / static_cast<float>(hullLumaCount);
        if (id.isPlan) {
            planMinHullLuma = std::min(planMinHullLuma, avgHullLuma);
            CHECK(yellowCraneVerts == 0u);
        } else {
            usnMaxHullLuma = std::max(usnMaxHullLuma, avgHullLuma);
            CHECK(yellowCraneVerts > 20u);
        }
        if (id.visualClass == VC::NimitzCvn68) {
            CHECK(maxBowXUnderwater < static_cast<float>(0.5 * id.lengthM) + 2.5f);
        } else if (id.visualClass == VC::NimitzReaganCvn76 ||
                   id.visualClass == VC::FordCvn78) {
            CHECK(maxBowXUnderwater > static_cast<float>(0.5 * id.lengthM) + 3.0f);
        }
        if (id.visualClass == VC::FordCvn78) {
            CHECK(dbrAftFace);
            CHECK(dbrStbdFwdFace);
            CHECK(dbrPortFwdFace);
        }
    }
    CHECK(planMinHullLuma > usnMaxHullLuma + 0.05f);

    // 4. End-to-end multi-class dispatch, dynamic hull switching, and analytical aircraft shadow casters
    auto options = vsg::Options::create();
    world::CarrierVisuals visuals(options);
    REQUIRE(visuals.node());

    auto makeCarrier = [&](std::uint32_t cid, const char* cname, double lonOffsetDeg) {
        effects::CarrierState s{};
        s.id = cid;
        s.name = cname;
        s.latitudeRad = 22.0 * kDegToRad;
        s.longitudeRad = (118.0 + lonOffsetDeg) * kDegToRad;
        s.steadyHeadingRad = 0.25;
        s.yawRad = 0.25;
        s.steadySpeedMs = 12.5;
        s.seaState = 3;
        return s;
    };

    const std::vector<effects::CarrierState> fleet{
        makeCarrier(1u, "CV-16 Liaoning", 0.0),
        makeCarrier(2u, "CV-17 Shandong", 0.04),
        makeCarrier(3u, "CV-18 Fujian", 0.08),
        makeCarrier(4u, "CVN-76", 0.12),
    };

    auto ell = vsg::EllipsoidModel::create();
    const vsg::dvec3 deckPos = ell->convertLatLongAltitudeToECEF(vsg::dvec3(22.0, 118.0, 26.0));
    world::CarrierVisuals::AircraftShadowCaster jetCaster{};
    jetCaster.positionEcef = deckPos;
    jetCaster.wingspanM = 14.7f;
    jetCaster.lengthM = 21.9f;
    visuals.setSunDirection(vsg::dvec3(0.45, 0.55, 0.70));
    visuals.setAircraftShadowCasters({jetCaster});
    visuals.update(fleet, {}, 10.0, 1.0f);

    REQUIRE(visuals.activeCarrierCount() == 4u);
    CHECK(visuals.activeSlotClass(0) == VC::Type001LiaoningCv16);
    CHECK(visuals.activeSlotHullNumber(0) == "16");
    CHECK(visuals.activeSlotClass(1) == VC::Type002ShandongCv17);
    CHECK(visuals.activeSlotHullNumber(1) == "17");
    CHECK(visuals.activeSlotClass(2) == VC::Type003FujianCv18);
    CHECK(visuals.activeSlotHullNumber(2) == "18");
    CHECK(visuals.activeSlotClass(3) == VC::NimitzReaganCvn76);
    CHECK(visuals.activeSlotHullNumber(3) == "76");

    // Verify embedded Carrier PBR + Wake + Overlay Vulkan graphics pipelines compiled cleanly (no fallback!)
    struct PipelineCounter : public vsg::ConstVisitor {
        std::size_t count = 0;
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::StateGroup& sg) override {
            for (const auto& cmd : sg.stateCommands) {
                if (cmd.cast<vsg::BindGraphicsPipeline>()) ++count;
            }
            sg.traverse(*this);
        }
    } pipeCounter;
    visuals.node()->accept(pipeCounter);
    CHECK(pipeCounter.count >= 12u); // 4 carrier slots x (PBR + Wake + Overlay pipelines)
}

TEST_CASE("AviationPbr meter-scale skin, 4-cascade SoftShadows, enhanced RunwayVisuals and true-scale CameraController compile cleanly",
          "[tacview][pbr][render]") {
    // 1. AviationPbr patches BOTH vertex & fragment PBR stages and compiles with zero GLSL errors across variants
    auto options = vsg::Options::create();
    auto pbr = vsg::createPhysicsBasedRenderingShaderSet(options);
    REQUIRE(pbr != nullptr);
    world::addAviationPbrEnvironment(*pbr);

    vsg::ref_ptr<vsg::ShaderStage> vertStage;
    vsg::ref_ptr<vsg::ShaderStage> fragStage;
    for (const auto& s : pbr->stages) {
        if (s && s->stage == VK_SHADER_STAGE_VERTEX_BIT) vertStage = s;
        if (s && s->stage == VK_SHADER_STAGE_FRAGMENT_BIT) fragStage = s;
    }
    REQUIRE(vertStage != nullptr);
    REQUIRE(fragStage != nullptr);
    CHECK(vertStage->module->source.find("v_fsimModelPos") != std::string::npos);
    CHECK(vertStage->module->source.find("v_fsimModelNrm") != std::string::npos);
    CHECK(fragStage->module->source.find("VSG_SHADOWS_SOFT") != std::string::npos);
    CHECK(fragStage->module->source.find("fsimEvalAerospaceSkin") != std::string::npos);
    CHECK(fragStage->module->source.find("fsimEvalAerospacePanels") == std::string::npos);

    auto compiler = vsg::ShaderCompiler::create();
    REQUIRE(compiler != nullptr);
    REQUIRE(compiler->supported());
    const std::vector<std::set<std::string>> defineSets{
        {}, // Untextured canopy / titanium nozzle / wheel well
        {"VSG_TEXTURECOORD_0", "VSG_DIFFUSE_MAP", "VSG_NORMAL_MAP", "VSG_METALLROUGHNESS_MAP", "VSG_LIGHTMAP_MAP"},
        {"VSG_TEXTURECOORD_1", "VSG_DIFFUSE_MAP", "VSG_EMISSIVE_MAP", "VSG_TWO_SIDED_LIGHTING", "VSG_ALPHA_TEST"},
    };
    for (const auto& defs : defineSets) {
        auto hints = vsg::ShaderCompileSettings::create();
        hints->defines = defs;
        auto vClone = vsg::ShaderStage::create(vertStage->stage, vertStage->entryPointName, vertStage->module->source, hints);
        auto fClone = vsg::ShaderStage::create(fragStage->stage, fragStage->entryPointName, fragStage->module->source, hints);
        vsg::ShaderStages stages{vClone, fClone};
        CHECK(compiler->compile(stages));
    }

    // 2. Sky creates 4-cascade SoftShadows directional sunlight
    auto sunGroup = world::createSunLight(172, 20.0).cast<vsg::Group>();
    REQUIRE(sunGroup != nullptr);
    bool checkedSoftSun = false;
    for (const auto& ch : sunGroup->children) {
        if (auto sun = ch.cast<vsg::DirectionalLight>(); sun && sun->name == "sun") {
            auto soft = sun->shadowSettings.cast<vsg::SoftShadows>();
            REQUIRE(soft != nullptr);
            CHECK(soft->shadowMapCount == 4u);
            CHECK(soft->penumbraRadius > 0.01f);
            checkedSoftSun = true;
        }
    }
    CHECK(checkedSoftSun);

    // 3. RunwayVisuals compiles enhanced 4.5 m concrete slab & heavy TDZ rubber shader cleanly
#ifdef FSIM_TEST_AIRCRAFT_DIR
    const std::filesystem::path shaderDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "clouds" / "shaders";
#else
    const std::filesystem::path shaderDir = std::filesystem::path("assets") / "clouds" / "shaders";
#endif
    auto ell = vsg::EllipsoidModel::create();
    world::RunwayVisuals runway(options, shaderDir, ell);
    CHECK(runway.valid());

    // 4. CameraController scales close zoom clamp cleanly for large aircraft without breaking small-target or default bounds
    auto lookAt = vsg::LookAt::create();
    auto cam = vsg::Camera::create(vsg::Perspective::create(45.0, 16.0 / 9.0, 1.0, 1e6), lookAt,
                                   vsg::ViewportState::create(VkExtent2D{1920, 1080}));
    auto ctrl = world::CameraController::create(cam, lookAt, ell);
    ctrl->setMode(world::CameraController::Mode::Chase);
    sim::VehicleState jet = makeBankedJet(*ell, 37.62, -122.38, 3000.0, 0.0, 0.75, 1.0, 1.0);
    ctrl->setTargetRadius(0.0);
    ctrl->setChaseOffset(20.0, 10.0, 180.0);
    ctrl->update(&jet, 1.0);
    ctrl->zoom(0.01);
    ctrl->update(&jet, 5.0);
    CHECK(ctrl->distance() == Catch::Approx(6.0).margin(0.05));

    ctrl->setTargetRadius(1.0);
    ctrl->zoom(0.01);
    ctrl->update(&jet, 5.0);
    CHECK(ctrl->distance() == Catch::Approx(1.5).margin(0.05));

    ctrl->setTargetRadius(22.0); // 41 m KC-135R tanker bounding radius
    ctrl->update(&jet, 5.0);
    CHECK(ctrl->distance() >= 27.5);

    ctrl->setTargetRadius(28.0); // 48 m B-52H bomber bounding radius
    ctrl->update(&jet, 5.0);
    CHECK(ctrl->distance() >= 35.0);
}

TEST_CASE("Plan-2 workbench computes exact center viewport sub-rect, docks MFDs cleanly and emits multi-file actions",
          "[scenario_hub][ui][plan2]") {
    initHeadlessImGui(1920.0f, 1080.0f);

    auto controls = std::make_shared<ui::ViewerControls>();
    controls->plan2DockMode.store(true, std::memory_order_relaxed);
    controls->activeWorkspaceTab.store(0, std::memory_order_relaxed);

    auto hub = ui::ScenarioHubGui::create(controls);
    auto monitor = ui::MonitorGui::create(controls, "f16c");
    auto mission = ui::MissionGui::create(controls);
    auto mfd = ui::AvionicsMfdGui::create(controls);

    // Populate a multi-file project with a nested child replay.
    ui::LiveScenarioItem proj;
    proj.id = "plan_carrier_group";
    proj.title = "中国海军三航母编队起降";
    proj.description = "辽宁舰、山东舰、福建舰联合起降演练";
    proj.entryFile = "main.py";
    proj.activeFile = "main.py";
    proj.scriptPath = "scenarios/plan_carrier_group/main.py";
    proj.pythonCode = "SCENARIO_META = {\"title\": \"三航母\"}\ndef setup(sim):\n    pass\n";
    proj.projectFiles = {"main.py", "carriers/fleet.py", "params.json"};
    proj.fileContents["main.py"] = proj.pythonCode;
    proj.sourceLabel = "MCP";
    proj.isRunningLive = true;
    proj.derivedRuns.push_back(ui::ChildReplayRun{"run_20261205_s2026", "scenarios/plan_carrier_group/runs/run_20261205_s2026.fsrec",
                                                  "2026-12-05", 2026ull, 12.0});
    hub->setScenarios({proj});
    hub->setMcpEndpoint("http://127.0.0.1:19540/mcp", true);

    ui::VehicleRosterRow r0;
    r0.slot = 0;
    r0.callsign = "j15-lead-1";
    r0.aircraftType = "J-15";
    r0.faction = "red";
    r0.altitudeMslM = 1200.0;
    r0.airspeedMs = 215.0;
    r0.headingDeg = 355.0;
    r0.statusText = "爬升";
    r0.alive = true;
    hub->setActiveVehicleRoster({r0}, 0);
    hub->setLiveTelemetry(14.5, 160.0, "j15-lead-1", false, "", 2026ull, false);

    auto ell = vsg::EllipsoidModel::create();
    const sim::VehicleState ownState = makeBankedJet(*ell, 22.0, 118.0, 1200.0, 10.0, 0.72, 1.2, 14.5);
    std::vector<sim::VehicleState> states{ownState};
    std::vector<unsigned char> alive{1u};
    std::vector<ui::MonitorGui::VehicleMeta> meta{{"j15-lead-1", "jsbsim:j15", true, "HSA"}};
    sim::SnapshotBatch batch;
    batch.simTime = 14.5;
    batch.states = states;
    monitor->setBatch(&batch);
    monitor->setVehicles(meta);
    mission->updateReplay(nullptr, &ownState, 0, "j15-lead-1", "j15", 14.5, nullptr);
    mfd->update(nullptr, nullptr, nullptr, nullptr, &ownState, &states, &alive, &meta, 0, "j15-lead-1", "j15", 14.5);

    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    auto pumpFrame = [&]() {
        ImGui::NewFrame();
        monitor->record(*dummyCb);
        hub->record(*dummyCb);
        mission->record(*dummyCb);
        mfd->record(*dummyCb);
        ImGui::Render();
    };

    // 1. On [场景列表] tab (activeWorkspaceTab == 0): center viewport sub-rect is zeroed and MFD/legacy Monitor windows stay hidden.
    pumpFrame();
    CHECK(controls->viewportLeftPx.load() == 0.0f);
    CHECK(controls->viewportTopPx.load() == 0.0f);
    CHECK(controls->viewportRightPx.load() == 0.0f);
    CHECK(controls->viewportBottomPx.load() == 0.0f);
    CHECK(controls->rightDockTopSlotBottomPx.load() == 0.0f);
    CHECK(ImGui::FindWindowByName("飞行监控###flightsim") == nullptr);
    CHECK(ImGui::FindWindowByName("载具列表###vehicles") == nullptr);
    CHECK(ImGui::FindWindowByName("HSD 战术态势与火控挂载###hsd_sms_mfd") == nullptr);
    CHECK(ImGui::FindWindowByName("360° RWR 威胁环与电子战###ew_panel") == nullptr);

    // 2. Open project workspace tab: exact center 3-D viewport sub-rect & right dock slots are computed and MFDs dock inside them.
    hub->openScenarioWorkspaceTab("plan_carrier_group", true, true);
    CHECK(controls->activeWorkspaceTab.load() == 1);
    CHECK(hub->activeWorkspaceScenarioId() == "plan_carrier_group");
    CHECK(hub->activeOpenFilePath() == "main.py");

    pumpFrame();
    pumpFrame();
    const float vpLFull = controls->viewportLeftPx.load();
    const float vpTFull = controls->viewportTopPx.load();
    const float vpRFull = controls->viewportRightPx.load();
    const float vpBFull = controls->viewportBottomPx.load();
    const float splitY = controls->rightDockTopSlotBottomPx.load();

    CHECK(vpTFull >= 30.0f);
    CHECK(vpLFull > 300.0f);
    CHECK(vpRFull < 1920.0f - 200.0f);
    CHECK(vpRFull > vpLFull + 200.0f);
    CHECK(vpBFull < 1080.0f - 100.0f);
    CHECK(vpBFull > vpTFull + 200.0f);
    CHECK(splitY > vpTFull + 200.0f);
    CHECK(splitY < 1080.0f - 200.0f);

    // Verify modular Right Dock + outer left width splitter dock strictly inside the right rail!
    hub->setRightDockProviders(mfd.get(), mission.get());
    pumpFrame();
    ImGuiWindow* rightDockWin = ImGui::FindWindowByName("##plan2_right_dock");
    ImGuiWindow* rightSplitWin = ImGui::FindWindowByName("##plan2_right_splitter");
    REQUIRE(rightDockWin != nullptr);
    REQUIRE(rightSplitWin != nullptr);
    CHECK(rightDockWin->WasActive);
    CHECK(rightSplitWin->WasActive);
    CHECK(rightSplitWin->Pos.x >= vpRFull - 1.0f);
    CHECK(rightDockWin->Pos.x >= vpRFull);
    CHECK(rightDockWin->Pos.y >= vpTFull);
    CHECK(rightDockWin->Pos.y + rightDockWin->Size.y <= 1080.0f + 1.5f);
    CHECK(ImGui::FindWindowByName("##plan2_bottom_tray") != nullptr);

    // Verify modular Right Dock supports customizable tabs & all 12 real-telemetry widgets cleanly.
    auto customLayout = hub->rightDockLayout();
    CHECK(customLayout.tabs.size() == 4u);
    customLayout.tabs.push_back(ui::RightDockTabConfig{
        "综合验证",
        {
            {ui::RightWidgetId::CarrierDeck, 240.0f},
            {ui::RightWidgetId::AerialRefuel, 210.0f},
            {ui::RightWidgetId::EnvTerrain, 195.0f},
            {ui::RightWidgetId::WeaponsSms, 230.0f},
            {ui::RightWidgetId::DatalinkC2, 200.0f},
        }});
    customLayout.activeTab = static_cast<int>(customLayout.tabs.size()) - 1;
    hub->setRightDockLayout(customLayout);
    pumpFrame();
    CHECK(hub->rightDockLayout().tabs.size() == 5u);
    CHECK(hub->rightDockLayout().activeTab == 4);

    // MonitorGui 3-D entity callout labels clip strictly inside [vpL, vpT, vpR, vpB] in Plan-2 mode and hide on Scenario List.
    ui::MonitorGui::Label lbl;
    lbl.x = (vpLFull + vpRFull) * 0.5f;
    lbl.y = (vpTFull + vpBFull) * 0.5f;
    lbl.text = "j15-lead-1 · M0.72";
    lbl.selected = true;
    lbl.iconKind = 2u;
    monitor->setLabels({lbl});
    pumpFrame();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 100);

    // 3. Dock collapse/expand dynamically expands center 3-D viewport sub-rect cleanly (zero left activity bar!).
    controls->leftActivityTab.store(0, std::memory_order_relaxed);
    controls->rightDockOpen.store(false, std::memory_order_relaxed);
    controls->bottomTrayOpen.store(false, std::memory_order_relaxed);
    pumpFrame();
    CHECK(ImGui::FindWindowByName("##plan2_activity_bar") == nullptr);
    CHECK(controls->viewportLeftPx.load() == Catch::Approx(0.0f));
    CHECK(controls->viewportLeftPx.load() < vpLFull);
    CHECK(controls->viewportRightPx.load() == Catch::Approx(1920.0f));
    CHECK(controls->viewportBottomPx.load() == Catch::Approx(1080.0f));
    CHECK(controls->rightDockTopSlotBottomPx.load() == 0.0f);

    // 4. Multi-file click -> emits SelectProjectFile for uncached file; setProjectFileContent populates editor; Save+Reload emits SaveProjectFile + RunLiveScenario.
    controls->leftActivityTab.store(1, std::memory_order_relaxed);
    controls->rightDockOpen.store(true, std::memory_order_relaxed);
    controls->bottomTrayOpen.store(true, std::memory_order_relaxed);
    controls->emptyEarthActive.store(true, std::memory_order_relaxed);
    hub->setLiveTelemetry(5.2, 160.0, "j15-lead-1", true, "run_20261205_s2026", 2026ull, false);
    controls->replayStart.store(0.0, std::memory_order_relaxed);
    controls->replayEnd.store(12.0, std::memory_order_relaxed);
    pumpFrame();

    // Drain any prior actions cleanly.
    ui::WorkbenchAction drained{};
    while (hub->takeWorkbenchAction(drained)) {}

    // Click "carriers/fleet.py" inside the left file tree (y is below header + main.py + folder header).
    auto clickAt = [&](float px, float py) {
        auto& io = ImGui::GetIO();
        io.MousePos = ImVec2(px, py);
        io.MouseDown[0] = true;
        pumpFrame();
        io.MouseDown[0] = false;
        pumpFrame();
    };

    // Click uncached file "params.json" (2nd root row in left tree; scan row Y so test is independent of active font metrics).
    bool gotSelectFile = false;
    const float treeTopY = controls->topBarBottomPx.load() + 34.0f;
    for (float dy = 24.0f; dy <= 110.0f && !gotSelectFile; dy += 4.0f) {
        clickAt(60.0f, treeTopY + dy);
        while (hub->takeWorkbenchAction(drained)) {
            if (drained.kind == ui::WorkbenchAction::Kind::SelectProjectFile &&
                drained.relFilePath == "params.json") {
                gotSelectFile = true;
                break;
            }
        }
    }
    REQUIRE(gotSelectFile);
    CHECK(drained.kind == ui::WorkbenchAction::Kind::SelectProjectFile);
    CHECK(drained.scenarioId == "plan_carrier_group");
    CHECK(drained.relFilePath == "params.json");
    CHECK(hub->activeOpenFilePath() == "params.json");

    // Host responds with setProjectFileContent -> editor buffer immediately syncs!
    hub->setProjectFileContent("plan_carrier_group", "params.json", "{\"dt\": 0.01}\n");
    CHECK(hub->currentEditorCode() == "{\"dt\": 0.01}\n");

    // Click [保存重载] button in the editor tab bar (top-right of left code dock) to verify SaveProjectFile + RunLiveScenario emission.
    const float codeDockRight = controls->viewportLeftPx.load() - 5.0f;
    clickAt(codeDockRight - 36.0f, controls->topBarBottomPx.load() + 16.0f);
    std::vector<ui::WorkbenchAction::Kind> kinds;
    while (hub->takeWorkbenchAction(drained)) {
        kinds.push_back(drained.kind);
        if (drained.kind == ui::WorkbenchAction::Kind::SaveProjectFile) {
            CHECK(drained.scenarioId == "plan_carrier_group");
            CHECK(drained.relFilePath == "params.json");
        }
    }
    REQUIRE(kinds.size() == 2u);
    CHECK(kinds[0] == ui::WorkbenchAction::Kind::SaveProjectFile);
    CHECK(kinds[1] == ui::WorkbenchAction::Kind::RunLiveScenario);

    // Click [外部打开] button in the file-tree header bar (left of [+]) to verify OpenProjectExternalDir emission.
    const float treeWNow = std::round(std::min(204.0f, codeDockRight * 0.40f));
    clickAt(treeWNow - 52.0f, controls->topBarBottomPx.load() + 16.0f);
    REQUIRE(hub->takeWorkbenchAction(drained));
    CHECK(drained.kind == ui::WorkbenchAction::Kind::OpenProjectExternalDir);
    CHECK(drained.scenarioId == "plan_carrier_group");

    // Click pinned [场景列表] tab in top bar -> returns to tab 0 and emits SwitchWorkspaceTab.
    clickAt(64.0f, 22.0f);
    CHECK(controls->activeWorkspaceTab.load() == 0);
    REQUIRE(hub->takeWorkbenchAction(drained));
    CHECK(drained.kind == ui::WorkbenchAction::Kind::SwitchWorkspaceTab);
    CHECK(drained.scenarioId.empty());
    pumpFrame();
    CHECK(controls->viewportLeftPx.load() == 0.0f);
    CHECK(controls->viewportRightPx.load() == 0.0f);

    // Verify setProjectFileContent updates cached project files cleanly.
    hub->setProjectFileContent("plan_carrier_group", "carriers/fleet.py", "def build_fleet(sim):\n    pass\n");
    CHECK(hub->liveScenarios().front().fileContents.at("carriers/fleet.py").find("build_fleet") != std::string::npos);

    // Switching back to legacy mode zeroes all Plan-2 sub-rect atomics cleanly.
    controls->plan2DockMode.store(false, std::memory_order_relaxed);
    controls->scenarioHubOpen.store(false, std::memory_order_relaxed);
    pumpFrame();
    CHECK(controls->viewportLeftPx.load() == 0.0f);
    CHECK(controls->viewportTopPx.load() == 0.0f);
    CHECK(controls->viewportRightPx.load() == 0.0f);
    CHECK(controls->viewportBottomPx.load() == 0.0f);

    ImGui::DestroyContext();
}

TEST_CASE("Plan-2 UI craft: srgbMix tokens, 4K font tiers, 2-col thumbnail grid, Python/JSON syntax editor and docked MFD gauges",
          "[scenario_hub][ui][plan2]") {
    ImGui::CreateContext();
    {
        auto& io = ImGui::GetIO();
        io.IniFilename = nullptr;
        io.DisplaySize = ImVec2(3840.0f, 2160.0f);
        io.DeltaTime = 1.0f / 60.0f;

        // 1. Verify opaque srgbMix pre-compositing (non-linear target path returns exact sRGB bytes with alpha=255).
        ImGui::GetStyle().Colors[ImGuiCol_WindowBg] = ImVec4(0.06f, 0.06f, 0.06f, 1.0f);
        const ImU32 mid = ui::srgbMix(10, 20, 30, 110, 120, 130, 0.5f);
        const ImVec4 midV4 = ImGui::ColorConvertU32ToFloat4(mid);
        CHECK(std::lround(midV4.x * 255.0f) == 60);
        CHECK(std::lround(midV4.y * 255.0f) == 70);
        CHECK(std::lround(midV4.z * 255.0f) == 80);
        CHECK(std::lround(midV4.w * 255.0f) == 255);
        CHECK(ImGui::ColorConvertU32ToFloat4(ui::palette::p2TopBar()).w == Catch::Approx(1.0f));
        CHECK(ImGui::ColorConvertU32ToFloat4(ui::palette::p2PrimaryCta()).w == Catch::Approx(1.0f));

        // 2. Verify updated 4K typography scale tiers & 2.2f upper DPI clamp.
        const std::filesystem::path msyhPath("C:/Windows/Fonts/msyh.ttc");
        if (std::filesystem::is_regular_file(msyhPath)) {
            const auto pf18 = ui::ScenarioHubGui::installProductFonts(io, msyhPath, 1.8f);
            CHECK(pf18.loaded);
            CHECK(pf18.dpiScale == Catch::Approx(1.8f));
            REQUIRE(pf18.title != nullptr);
            REQUIRE(pf18.header != nullptr);
            REQUIRE(pf18.cardTitle != nullptr);
            REQUIRE(pf18.body != nullptr);
            REQUIRE(pf18.micro != nullptr);
            REQUIRE(pf18.code != nullptr);
            CHECK(pf18.title->LegacySize == Catch::Approx(std::round(21.0f * 1.8f)));
            CHECK(pf18.header->LegacySize == Catch::Approx(std::round(21.0f * 1.8f)));
            CHECK(pf18.cardTitle->LegacySize == Catch::Approx(std::round(21.0f * 1.8f)));
            CHECK(pf18.body->LegacySize == Catch::Approx(std::round(21.0f * 1.8f)));
            CHECK(pf18.micro->LegacySize == Catch::Approx(std::round(21.0f * 1.8f)));
            CHECK(pf18.code->LegacySize == Catch::Approx(std::round(21.0f * 1.8f)));

            // Verify upper clamp raised to 2.2f cleanly on a fresh atlas.
            io.Fonts->Clear();
            const auto pfClamp = ui::ScenarioHubGui::installProductFonts(io, msyhPath, 2.8f);
            CHECK(pfClamp.dpiScale == Catch::Approx(2.2f));
            CHECK(pfClamp.body->LegacySize == Catch::Approx(std::round(21.0f * 2.2f)));

            // Reinstall crisp 1.8f fonts for 4K smoke rendering below.
            io.Fonts->Clear();
            ui::ScenarioHubGui::installProductFonts(io, msyhPath, 1.8f);
        }
        unsigned char* pixels = nullptr;
        int tw = 0, th = 0;
        io.Fonts->GetTexDataAsRGBA32(&pixels, &tw, &th);
        REQUIRE(pixels != nullptr);
    }

    auto controls = std::make_shared<ui::ViewerControls>();
    controls->plan2DockMode.store(true, std::memory_order_relaxed);
    controls->activeWorkspaceTab.store(0, std::memory_order_relaxed);

    auto hub = ui::ScenarioHubGui::create(controls);
    auto mission = ui::MissionGui::create(controls);
    auto mfd = ui::AvionicsMfdGui::create(controls);

    // Populate all 5 tactical thumbnail archetypes + rich Python & JSON multi-file content.
    const std::string richPython =
        "\"\"\"三航母联合作战\n"
        "多行文档字符串测试\"\"\"\n"
        "import math\n"
        "from fsim.live_scenario import World\n\n"
        "SCENARIO_META = {\n"
        "    \"id\": \"plan_carrier_group\",\n"
        "    \"title\": \"中国海军三航母编队起降\",\n"
        "    \"sea_state\": 3,\n"
        "    \"active\": True,\n"
        "    \"extra\": None,\n"
        "}\n\n"
        "def setup(sim):\n"
        "    # 中文注释：配置舰载机起降与海况参数\n"
        "    tag = f\"cv-{18:#x}\"\n"
        "    sim.add_aircraft(callsign=\"j15-lead-1\", speed_ms=215.5, alt_m=1.2e3, notes=\"very_long_horizontal_scroll_payload_0123456789_abcdefghijklmnopqrstuvwxyz_0123456789\")\n"
        "    return tag\n";
    const std::string richJson =
        "{\n"
        "  \"dt\": 0.01,\n"
        "  \"sea_state\": 3,\n"
        "  \"offset\": -12.5,\n"
        "  \"enabled\": true,\n"
        "  \"archived\": false,\n"
        "  \"override\": null,\n"
        "  \"label\": \"福建舰 EMALS\"\n"
        "}\n";

    std::vector<ui::LiveScenarioItem> items;
    auto makeItem = [&](const char* id, const char* title, const char* desc, const char* src, bool live) {
        ui::LiveScenarioItem it;
        it.id = id;
        it.title = title;
        it.description = desc;
        it.tags = {"4K", "实时推演"};
        it.entryFile = "main.py";
        it.activeFile = "main.py";
        it.scriptPath = std::string("scenarios/") + id + "/main.py";
        it.pythonCode = richPython;
        it.projectFiles = {"main.py", "params.json", "agents/wing.py"};
        it.fileContents["main.py"] = richPython;
        it.fileContents["params.json"] = richJson;
        it.fileContents["agents/wing.py"] = "def update(sim):\n    pass\n";
        it.sourceLabel = src;
        it.isRunningLive = live;
        it.derivedRuns.push_back(ui::ChildReplayRun{"run_001", "scenarios/x/runs/run_001.fsrec", "2026-12-05", 42ull, 18.5});
        return it;
    };
    items.push_back(makeItem("plan_carrier_group", "中国海军三航母编队起降", "辽宁舰、山东舰、福建舰三舰联合起降演练与电磁弹射", "MCP", true));
    items.push_back(makeItem("honest_aerial_refuel", "硬管/软管远距空中加油", "加油机与受油机编队会合及对接输油物理验证", "", false));
    items.push_back(makeItem("bvr_4v4_awacs_ew", "预警机协同超视距空战", "4v4 超视距体系空战与电子对抗数据链协同", "", false));
    items.push_back(makeItem("ksfo_runway_crosswind", "跑道侧风着陆擦烟验证", "强侧风条件下的接地摩擦烟与起落架载荷测试", "", false));
    items.push_back(makeItem("empty_earth_scene", "空白地球场景", "零实体 WGS-84 全球视图与自由轨道相机", "", false));
    hub->setScenarios(items);

    ui::VehicleRosterRow vr{};
    vr.slot = 0;
    vr.callsign = "j15-lead-1";
    vr.aircraftType = "J-15";
    vr.faction = "blue";
    vr.altitudeMslM = 1520.0;
    vr.airspeedMs = 232.0;
    vr.headingDeg = 85.0;
    vr.statusText = "巡航";
    vr.alive = true;
    hub->setActiveVehicleRoster({vr}, 0);
    hub->setLiveTelemetry(24.0, 120.0, "j15-lead-1", false, "", 42ull, false);

    // Seed own-ship state with twin engines + fuel + SMS gun & stores to exercise docked HSD & PFD gauges.
    auto ell = vsg::EllipsoidModel::create();
    sim::VehicleState own = makeBankedJet(*ell, 22.0, 118.0, 1520.0, 8.0, 0.78, 1.3, 24.0);
    own.engineCount = 2;
    own.engineN2[0] = 88.0; own.engineN2[1] = 86.0;
    own.afterburner[0] = 0.25; own.afterburner[1] = 0.20;
    own.thrustN[0] = 75000.0; own.thrustN[1] = 75000.0;
    own.fuelKg = 3083.0;
    std::vector<sim::VehicleState> states{own};
    std::vector<unsigned char> alive{1u};
    std::vector<ui::MonitorGui::VehicleMeta> meta{{"j15-lead-1", "jsbsim:j15", true, "HSA"}};

    ipc::AvionicsShowcaseFrameV1 av{};
    av.simTime = 24.0;
    ipc::AvionicsSmsCgWireV1 sms{};
    sms.slot = 0u; sms.vehicleId = 1u;
    sms.aamReadyCount = 4u; sms.agmReadyCount = 2u; sms.bombReadyCount = 0u; sms.tankCount = 1u;
    sms.bayOpenMask = 1u;
    sms.gunRoundsRemaining = 500u; sms.gunRoundsCapacity = 500u;
    sms.massKg = 18200.0f; sms.fuelKg = 3083.0f; sms.playtimeMinutes = 42.0f;
    sms.cgBodyM[0] = -0.10f; sms.emptyCgBodyM[0] = -0.25f;
    sms.flags = ipc::kAvSmsHasGun | ipc::kAvSmsHasCg;
    av.smsCg.push_back(sms);

    mission->updateReplay(nullptr, &own, 0, "j15-lead-1", "j15", 24.0, &av);
    mfd->update(nullptr, &av, nullptr, nullptr, &own, &states, &alive, &meta, 0, "j15-lead-1", "j15", 24.0);

    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    auto pump = [&]() {
        ImGui::NewFrame();
        hub->record(*dummyCb);
        mission->record(*dummyCb);
        mfd->record(*dummyCb);
        ImGui::Render();
        CHECK(ImGui::GetDrawData()->TotalVtxCount > 200);
    };

    // 3. Render responsive 2-column Scenario List at 4K (3840x2160) & 1-column at compact 1100x720.
    pump();
    ImGui::GetIO().DisplaySize = ImVec2(1100.0f, 720.0f);
    pump();
    ImGui::GetIO().DisplaySize = ImVec2(3840.0f, 2160.0f);

    // 4. Open workspace tab with Python syntax editor + docked HSD (top) + docked PFD (bottom).
    controls->rightTopPanelTab.store(0, std::memory_order_relaxed);
    controls->rightBotPanelTab.store(1, std::memory_order_relaxed);
    hub->openScenarioWorkspaceTab("plan_carrier_group", true, true);
    pump();

    // 5. Switch active editor file to JSON to exercise JSON key/value/number/boolean syntax highlighting.
    ui::LiveScenarioItem jsonItem = items.front();
    jsonItem.id = "json_syntax_check";
    jsonItem.entryFile = "params.json";
    jsonItem.activeFile = "params.json";
    jsonItem.pythonCode = richJson;
    jsonItem.fileContents["params.json"] = richJson;
    items.push_back(jsonItem);
    hub->setScenarios(items);
    hub->openScenarioWorkspaceTab("json_syntax_check", true, true);
    CHECK(hub->activeOpenFilePath() == "params.json");
    pump();

    // 6. Exercise narrow right dock width (forces PFD thrust/fuel vertical stacking path without overlap/crash).
    ImGui::GetIO().DisplaySize = ImVec2(1280.0f, 720.0f);
    pump();

    ImGui::DestroyContext();
}

TEST_CASE("Plan-2 Wave-8 overhaul: zero activity bar, default full-3D, full top-bar control restoration, and 16:9 gallery thumbnails",
          "[scenario_hub][ui][plan2]") {
    ImGui::CreateContext();
    {
        auto& io = ImGui::GetIO();
        io.IniFilename = nullptr;
        io.DisplaySize = ImVec2(1920.0f, 1080.0f);
        io.DeltaTime = 1.0f / 60.0f;
        unsigned char* pixels = nullptr;
        int tw = 0, th = 0;
        io.Fonts->GetTexDataAsRGBA32(&pixels, &tw, &th);
        REQUIRE(pixels != nullptr);
    }

    // 1. Default ViewerControls has leftActivityTab == 0 (code dock closed, full unobstructed 3-D by default).
    auto controls = std::make_shared<ui::ViewerControls>();
    CHECK(controls->leftActivityTab.load() == 0);
    controls->plan2DockMode.store(true, std::memory_order_relaxed);
    controls->activeWorkspaceTab.store(0, std::memory_order_relaxed);
    controls->fps.store(144.0, std::memory_order_relaxed);
    controls->activeRenderWidth.store(3840, std::memory_order_relaxed);
    controls->activeRenderHeight.store(2160, std::memory_order_relaxed);

    auto hub = ui::ScenarioHubGui::create(controls);
    auto makeScn = [](const char* id, const char* title, bool running) {
        ui::LiveScenarioItem it;
        it.id = id;
        it.title = title;
        it.description = "高保真物理仿真想定与多域联合作战验证";
        it.tags = {"航母", "空战"};
        it.entryFile = "main.py";
        it.activeFile = "main.py";
        it.scriptPath = std::string("scenarios/") + id + "/main.py";
        it.pythonCode = "def setup(sim):\n    pass\n";
        it.projectFiles = {"main.py", "params.json"};
        it.fileContents["main.py"] = it.pythonCode;
        it.fileContents["params.json"] = "{\"dt\": 0.01}\n";
        it.isRunningLive = running;
        it.localSolarHour = 14.0;
        it.seaState = 3;
        return it;
    };
    hub->setScenarios({
        makeScn("plan_carrier_group", "中国海军三航母编队起降", true),
        makeScn("honest_aerial_refuel", "硬管/软管空中加油", false),
        makeScn("bvr_4v4_awacs_ew", "预警机协同超视距空战", false),
        makeScn("ksfo_runway_crosswind", "跑道侧风着陆验证", false),
    });

    ui::VehicleRosterRow row{};
    row.slot = 0;
    row.callsign = "j15-lead-1";
    row.aircraftType = "J-15";
    row.faction = "blue";
    row.altitudeMslM = 1850.0;
    row.airspeedMs = 245.0;
    row.headingDeg = 92.0;
    row.statusText = "巡航";
    row.alive = true;
    hub->setActiveVehicleRoster({row}, 0);
    hub->setLiveTelemetry(18.4, 144.0, "j15-lead-1", false, "", 42ull, false);

    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    auto pump = [&](const char* openPopupId = nullptr) {
        ImGui::NewFrame();
        if (openPopupId != nullptr) {
            if (ImGui::FindWindowByName("##plan2_topbar") != nullptr) {
                ImGui::Begin("##plan2_topbar");
                ImGui::OpenPopup(openPopupId);
                ImGui::End();
            }
        }
        hub->record(*dummyCb);
        ImGui::Render();
    };

    // 2. Test setScenarioThumbnails API safely with both non-zero fake textures and zero fallback across 3-col & 2-col widths.
    constexpr std::uintptr_t kThumbCarrier = 0x10101u;
    constexpr std::uintptr_t kThumbEarth   = 0x20202u;
    hub->setScenarioThumbnails({{"plan_carrier_group", kThumbCarrier}}, kThumbEarth);

    auto hasTextureIdInDrawData = [](std::uintptr_t expectedTex) {
        ImDrawData* dd = ImGui::GetDrawData();
        if (!dd) return false;
        for (int n = 0; n < dd->CmdLists.Size; ++n) {
            const ImDrawList* cmdList = dd->CmdLists[n];
            for (int c = 0; c < cmdList->CmdBuffer.Size; ++c) {
                const auto& cmd = cmdList->CmdBuffer[c];
                if (cmd.ElemCount > 0u && cmd.TexRef._TexData == nullptr &&
                    cmd.TexRef._TexID == static_cast<ImTextureID>(expectedTex)) {
                    return true;
                }
            }
        }
        return false;
    };

    // Text-only left scenario list + right Hero Inspector renders ONLY the selected scenario's cover thumbnail.
    pump();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 200);
    CHECK(hasTextureIdInDrawData(kThumbCarrier));
    CHECK_FALSE(hasTextureIdInDrawData(kThumbEarth));

    // Selecting an unregistered scenario switches the right Hero Inspector cleanly to the fallback earth thumbnail.
    hub->selectScenarioById("honest_aerial_refuel");
    pump();
    CHECK(hasTextureIdInDrawData(kThumbEarth));
    hub->selectScenarioById("plan_carrier_group");
    pump();
    CHECK(hasTextureIdInDrawData(kThumbCarrier));

    // 2-column narrow gallery (< 1280px) and 3-column 4K gallery both render cleanly.
    ImGui::GetIO().DisplaySize = ImVec2(1180.0f, 760.0f);
    pump();
    CHECK(hasTextureIdInDrawData(kThumbCarrier));
    ImGui::GetIO().DisplaySize = ImVec2(3840.0f, 2160.0f);
    pump();
    CHECK(hasTextureIdInDrawData(kThumbCarrier));

    // Zero thumbnails fallback renders refined atmospheric gradients cleanly without crashing.
    hub->setScenarioThumbnails({}, 0u);
    ImGui::GetIO().DisplaySize = ImVec2(1920.0f, 1080.0f);
    pump();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 200);
    CHECK_FALSE(hasTextureIdInDrawData(kThumbCarrier));

    // 3. Opening workspace with default showCodeDock=false keeps code dock closed (leftActivityTab==0, actW==0, vpLeft==0).
    hub->openScenarioWorkspaceTab("plan_carrier_group");
    CHECK(controls->activeWorkspaceTab.load() == 1);
    CHECK(controls->leftActivityTab.load() == 0);
    pump();
    CHECK(ImGui::FindWindowByName("##plan2_activity_bar") == nullptr);
    CHECK(ImGui::FindWindowByName("##plan2_left_dock") == nullptr);
    CHECK(controls->viewportLeftPx.load() == Catch::Approx(0.0f));

    // Legacy leftActivityTab == 2 (removed 载具大纲) is normalized back to 0 cleanly.
    controls->leftActivityTab.store(2, std::memory_order_relaxed);
    pump();
    CHECK(controls->leftActivityTab.load() == 0);
    CHECK(controls->viewportLeftPx.load() == Catch::Approx(0.0f));
    CHECK(ImGui::FindWindowByName("##plan2_left_dock") == nullptr);

    // Collapsed bottom tray still renders the bottom-left 3-D telemetry pill cleanly.
    controls->bottomTrayOpen.store(false, std::memory_order_relaxed);
    pump();
    {
        ImGuiWindow* btWin = ImGui::FindWindowByName("##plan2_bottom_tray");
        CHECK((btWin == nullptr || !btWin->Active));
    }
    CHECK(controls->viewportBottomPx.load() == Catch::Approx(1080.0f));
    controls->bottomTrayOpen.store(true, std::memory_order_relaxed);
    pump();
    {
        ImGuiWindow* btWin = ImGui::FindWindowByName("##plan2_bottom_tray");
        REQUIRE(btWin != nullptr);
        CHECK(btWin->Active);
    }

    // 4. Verify top-bar right-side dock toggle [航电], [底栏], [代码] via real mouse clicks!
    auto clickPt = [&](float px, float py) {
        auto& io = ImGui::GetIO();
        io.MousePos = ImVec2(px, py);
        io.MouseDown[0] = false;
        pump();
        io.MouseDown[0] = true;
        pump();
        io.MouseDown[0] = false;
        pump();
    };
    const float topMidY = controls->topBarBottomPx.load() * 0.5f;
    // Scan right-side dock toggle zone left of OS + system group ([离线地图][日志][更新]) to verify [航电], [底栏], [代码].
    bool toggledRight = false;
    bool toggledBottom = false;
    bool toggledCode = false;
    for (float scanX = 1920.0f - 108.0f - 16.0f; scanX >= 1920.0f - 580.0f; scanX -= 12.0f) {
        const bool beforeR = controls->rightDockOpen.load();
        const bool beforeB = controls->bottomTrayOpen.load();
        const int beforeC = controls->leftActivityTab.load();
        clickPt(scanX, topMidY);
        if (controls->rightDockOpen.load() != beforeR) {
            toggledRight = true;
            controls->rightDockOpen.store(true, std::memory_order_relaxed);
            pump();
        }
        if (controls->bottomTrayOpen.load() != beforeB) {
            toggledBottom = true;
            controls->bottomTrayOpen.store(true, std::memory_order_relaxed);
            pump();
        }
        if (controls->leftActivityTab.load() != beforeC) {
            toggledCode = true;
            controls->leftActivityTab.store(0, std::memory_order_relaxed);
            pump();
        }
        if (toggledRight && toggledBottom && toggledCode) break;
    }
    CHECK(toggledRight);
    CHECK(toggledBottom);
    CHECK(toggledCode);

    // Verify all 7 restored top-bar popups open, render non-empty geometry, and mutate ViewerControls cleanly!
    auto openPopupSettled = [&](const char* popupId) -> ImGuiWindow* {
        pump(popupId);
        pump(); // 2nd frame settles ImGui auto-resize bounds so WasActive & Size are live
        ImGuiContext& g = *GImGui;
        REQUIRE(g.OpenPopupStack.Size > 0);
        ImGuiWindow* popWin = g.OpenPopupStack.back().Window;
        REQUIRE(popWin != nullptr);
        CHECK(popWin->WasActive);
        CHECK(popWin->Size.x > 80.0f);
        CHECK(popWin->Size.y > 40.0f);
        return popWin;
    };
    auto clickInPopup = [&](ImGuiWindow* popWin, float relX, float relY) {
        auto& io = ImGui::GetIO();
        io.MousePos = ImVec2(popWin->Pos.x + relX, popWin->Pos.y + relY);
        io.MouseDown[0] = false;
        pump();
        io.MouseDown[0] = true;
        pump();
        io.MouseDown[0] = false;
        pump();
    };
    auto scanPopupUntil = [&](const char* popupId, float relX, auto&& predicate) -> bool {
        ImGuiWindow* popWin = openPopupSettled(popupId);
        const float maxY = popWin->Size.y - 8.0f;
        for (float ry = 22.0f; ry <= maxY; ry += 10.0f) {
            if (GImGui->OpenPopupStack.Size == 0) popWin = openPopupSettled(popupId);
            clickInPopup(popWin, relX, ry);
            if (predicate()) return true;
        }
        return predicate();
    };

    // 4a. Speed popup -> select bottom selectable (8.0x)
    {
        ImGuiWindow* popWin = openPopupSettled("##p2_speed_popup");
        clickInPopup(popWin, popWin->Size.x * 0.5f, popWin->Size.y - 18.0f);
        CHECK(controls->replaySpeed.load() == Catch::Approx(8.0f));
    }

    // 4b. Tacview options popup -> opens cleanly and toggles a Tacview layer checkbox
    controls->viewMode.store(static_cast<int>(ui::ViewMode::Tacview), std::memory_order_relaxed);
    {
        const std::uint32_t beforeTacMask = controls->tacviewFlags.load();
        CHECK(scanPopupUntil("##p2_tacview_popup", 32.0f, [&]() {
            return controls->tacviewFlags.load() != beforeTacMask;
        }));
    }

    // 4c. Camera popup -> trigger [重置视角 (R)] and switch cameraMode to Orbit (1)
    controls->cameraMode.store(0, std::memory_order_relaxed);
    controls->cameraReset.store(false, std::memory_order_relaxed);
    {
        ImGuiWindow* popWin = openPopupSettled("##p2_cam_popup");
        clickInPopup(popWin, popWin->Size.x * 0.5f, popWin->Size.y - 20.0f);
        CHECK(controls->cameraReset.load() == true);
    }
    CHECK(scanPopupUntil("##p2_cam_popup", 48.0f, [&]() {
        return controls->cameraMode.load() == 1;
    }));

    // 4d. 3-D Layers popup -> [全开] enables all 6 tactical layers, VIS-M15 checkbox toggles engineering layer, and [全关] clears both!
    controls->tacticalOverlayMask.store(0u, std::memory_order_relaxed);
    controls->engineeringOverlayMask.store(0u, std::memory_order_relaxed);
    {
        CHECK(scanPopupUntil("##p2_layers_popup", 32.0f, [&]() {
            return (controls->tacticalOverlayMask.load() & ui::kOverlayAll) == ui::kOverlayAll;
        }));
        CHECK(scanPopupUntil("##p2_layers_popup", 36.0f, [&]() {
            return (controls->engineeringOverlayMask.load() & ui::kEngRcsLoaded) != 0u;
        }));
        CHECK(scanPopupUntil("##p2_layers_popup", 104.0f, [&]() {
            return controls->tacticalOverlayMask.load() == 0u && controls->engineeringOverlayMask.load() == 0u;
        }));
    }

    // 4e. Fog of War popup -> switches to AgentFogOfWar
    controls->fogOfWarMode.store(static_cast<int>(ui::FogOfWarMode::RefereeTruth), std::memory_order_relaxed);
    CHECK(scanPopupUntil("##p2_fow_popup", 48.0f, [&]() {
        return controls->fogOfWarMode.load() == static_cast<int>(ui::FogOfWarMode::AgentFogOfWar);
    }));

    // 4f. Environment popup -> solar preset + weather + sea state slider mutate controls cleanly
    controls->solarLocalHours.store(-1.0, std::memory_order_relaxed);
    controls->weatherPreset.store(-1, std::memory_order_relaxed);
    controls->weatherChanged.store(false, std::memory_order_relaxed);
    controls->seaState.store(3, std::memory_order_relaxed);
    controls->seaStateChanged.store(false, std::memory_order_relaxed);
    {
        CHECK(scanPopupUntil("##p2_env_popup", 32.0f, [&]() {
            return std::abs(controls->solarLocalHours.load() - 6.0) < 0.05;
        }));
        CHECK(scanPopupUntil("##p2_env_popup", 90.0f, [&]() {
            return controls->weatherChanged.load();
        }));
        ImGuiWindow* popWin = openPopupSettled("##p2_env_popup");
        clickInPopup(popWin, 28.0f, popWin->Size.y - 20.0f);
        CHECK(controls->seaStateChanged.load() == true);
    }

    // 4g. Settings popup -> switches renderResolution (1K) and panelScale (宽松 118%) cleanly
    controls->renderResolution.store(static_cast<int>(ui::RenderResolutionPreset::Res4K), std::memory_order_relaxed);
    controls->panelScale.store(1.0f, std::memory_order_relaxed);
    {
        CHECK(scanPopupUntil("##p2_settings_popup", 44.0f, [&]() {
            return controls->renderResolution.load() == static_cast<int>(ui::RenderResolutionPreset::Res1K);
        }));
        CHECK((scanPopupUntil("##p2_settings_popup", 160.0f, [&]() {
                   return std::abs(controls->panelScale.load() - 1.18f) < 0.02f;
               }) ||
               scanPopupUntil("##p2_settings_popup", 230.0f, [&]() {
                   return std::abs(controls->panelScale.load() - 1.18f) < 0.02f;
               })));
    }

    ImGui::DestroyContext();
}

TEST_CASE("Double-clicking 3-D entity labels locks camera or jumps Free camera cleanly without UI bleed-through",
          "[tacview][ui][label_jump]") {
    initHeadlessImGui(1920.0f, 1080.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->plan2DockMode.store(true, std::memory_order_relaxed);
    controls->activeWorkspaceTab.store(1, std::memory_order_relaxed);
    controls->viewportLeftPx.store(0.0f, std::memory_order_relaxed);
    controls->viewportTopPx.store(44.0f, std::memory_order_relaxed);
    controls->viewportRightPx.store(1540.0f, std::memory_order_relaxed);
    controls->viewportBottomPx.store(860.0f, std::memory_order_relaxed);
    controls->viewMode.store(static_cast<int>(ui::ViewMode::Tacview), std::memory_order_relaxed);
    controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Orbit), std::memory_order_relaxed);
    controls->selectedVehicle.store(0, std::memory_order_relaxed);
    controls->selectedCarrierId.store(0u, std::memory_order_relaxed);

    auto gui = ui::MonitorGui::create(controls, "f22a");
    auto makeLabels = [&](int selSlot) {
        std::vector<ui::MonitorGui::Label> labels;
        ui::MonitorGui::Label l0;
        l0.x = 400.0f; l0.y = 400.0f;
        l0.text = "raptor-1 F-22A M1.0 10.0k";
        l0.selected = (selSlot == 0);
        l0.iconKind = 1u;
        l0.glyph = ui::MonitorGui::LabelGlyph::Fighter;
        l0.tacviewGlyph = true;
        l0.vehicleSlot = 0;
        l0.hasWorldPos = true;
        l0.worldPosEcef[0] = 6380000.0;
        labels.push_back(l0);

        ui::MonitorGui::Label l2;
        l2.x = 760.0f; l2.y = 440.0f;
        l2.text = "dragon-1 J-20A M1.2 11.5k";
        l2.selected = (selSlot == 2);
        l2.iconKind = 2u;
        l2.glyph = ui::MonitorGui::LabelGlyph::Fighter;
        l2.tacviewGlyph = true;
        l2.vehicleSlot = 2;
        l2.hasWorldPos = true;
        l2.worldPosEcef[0] = 6385000.0; l2.worldPosEcef[1] = 12000.0; l2.worldPosEcef[2] = 9500.0;
        labels.push_back(l2);

        ui::MonitorGui::Label track;
        track.x = 1040.0f; track.y = 520.0f;
        track.text = "雷达航迹 T#9";
        track.iconKind = 4u;
        track.glyph = ui::MonitorGui::LabelGlyph::RadarTrack;
        track.tacviewGlyph = false;
        track.vehicleSlot = -1;
        track.hasWorldPos = true;
        track.worldPosEcef[0] = 6391000.0; track.worldPosEcef[1] = -8000.0; track.worldPosEcef[2] = 11000.0;
        labels.push_back(track);
        return labels;
    };

    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    ImGuiIO& io = ImGui::GetIO();
    auto stepGui = [&](ImVec2 pos, bool down, float dt = 0.016f) {
        io.DeltaTime = dt;
        io.MousePos = pos;
        io.MouseDown[0] = down;
        ImGui::NewFrame();
        gui->record(*dummyCb);
        ImGui::Render();
    };
    auto doubleClickAt = [&](ImVec2 pos) {
        stepGui(pos, false, 0.50f); // settle past previous click chain so each double-click starts fresh
        stepGui(pos, true, 0.016f);
        stepGui(pos, false, 0.016f);
        stepGui(pos, true, 0.05f);
        stepGui(pos, false, 0.016f);
    };

    // 1. Orbit mode: double-clicking unselected entity label locks onto slot 2
    gui->setLabels(makeLabels(0));
    doubleClickAt(ImVec2(760.0f + 56.0f, 440.0f - 28.0f));
    CHECK(controls->selectedVehicle.load() == 2);
    CHECK(controls->selectedCarrierId.load() == 0u);
    CHECK(controls->cameraMode.load() == static_cast<int>(world::CameraController::Mode::Orbit));

    // 2. Orbit mode: double-clicking already-locked entity resets observation angle
    controls->cameraReset.store(false, std::memory_order_relaxed);
    gui->setLabels(makeLabels(2));
    doubleClickAt(ImVec2(760.0f + 56.0f, 440.0f - 28.0f));
    CHECK(controls->cameraReset.load());

    // 3. Free mode: double-clicking entity label selects slot 0 and requests Free-camera focus jump
    controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Free), std::memory_order_relaxed);
    controls->focusJumpRequested.store(false, std::memory_order_relaxed);
    gui->setLabels(makeLabels(2));
    doubleClickAt(ImVec2(400.0f + 56.0f, 400.0f - 28.0f));
    CHECK(controls->cameraMode.load() == static_cast<int>(world::CameraController::Mode::Free));
    CHECK(controls->selectedVehicle.load() == 0);
    CHECK(controls->focusJumpRequested.load());

    // 4. Free mode: double-clicking sensor-only track badge jumps to track ECEF without switching selectedVehicle
    controls->focusJumpRequested.store(false, std::memory_order_relaxed);
    controls->focusJumpPointRequested.store(false, std::memory_order_relaxed);
    gui->setLabels(makeLabels(0));
    doubleClickAt(ImVec2(1040.0f + 44.0f, 520.0f));
    CHECK(controls->selectedVehicle.load() == 0);
    CHECK(controls->focusJumpPointRequested.load());
    CHECK(controls->focusJumpPointEcefX.load() == Catch::Approx(6391000.0));
    CHECK(controls->focusJumpPointEcefY.load() == Catch::Approx(-8000.0));
    CHECK(controls->focusJumpPointEcefZ.load() == Catch::Approx(11000.0));

    // 5. Redesigned carbon scene-loading curtain renders cleanly with non-zero draw geometry
    auto hub = ui::ScenarioHubGui::create(controls);
    ui::SceneLoadingState ls{};
    ls.active = true;
    ls.alpha = 1.0f;
    ls.scenarioId = "bvr_awacs_combat";
    ls.scenarioTitle = "预警机指挥 4v4 超视距体系空战";
    ls.phaseText = "正在加载三维实体与传感器参数...";
    ls.progress01 = 0.62f;
    ls.runnerReady = true;
    ls.cloudsReady = true;
    ls.elapsedSeconds = 1.4;
    hub->setSceneLoadingState(ls);
    io.DeltaTime = 0.016f;
    io.MousePos = ImVec2(100.0f, 100.0f);
    io.MouseDown[0] = false;
    ImGui::NewFrame();
    hub->record(*dummyCb);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 0);

    ImGui::DestroyContext();
}

TEST_CASE("ScenarioHubGui tactical preview parses all built-in and user-created scenarios", "[visualization][hub][hub_preview]") {
    auto controls = std::make_shared<ui::ViewerControls>();
    auto hub = ui::ScenarioHubGui::create(controls);
    const std::filesystem::path scenariosDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "scenarios";

    // 1. Every single built-in scenario in scenarios/*/main.py must resolve >= 2 tactical preview entities
    int checkedBuiltins = 0;
    for (const auto& entry : std::filesystem::directory_iterator(scenariosDir)) {
        if (!entry.is_directory()) continue;
        const auto mainPy = entry.path() / "main.py";
        if (!std::filesystem::is_regular_file(mainPy)) continue;

        std::ifstream ifs(mainPy, std::ios::binary);
        REQUIRE(ifs.good());
        std::string code((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());

        ui::LiveScenarioItem item{};
        item.id = entry.path().filename().string();
        item.title = item.id;
        item.scriptPath = mainPy.string();
        item.entryFile = "main.py";
        item.pythonCode = code;
        item.fileContents["main.py"] = code;
        // Parse origin_lat / origin_lon literals from SCENARIO_META when present
        auto extractMetaNum = [&](const char* key, double fallback) -> double {
            const std::string pat = std::string("\"") + key + "\"";
            const auto p = code.find(pat);
            if (p == std::string::npos) return fallback;
            const auto c = code.find(':', p + pat.size());
            if (c == std::string::npos) return fallback;
            char* end = nullptr;
            const double v = std::strtod(code.c_str() + c + 1, &end);
            return (end != code.c_str() + c + 1 && std::isfinite(v)) ? v : fallback;
        };
        item.originLatDeg = extractMetaNum("origin_lat", 37.5);
        item.originLonDeg = extractMetaNum("origin_lon", -123.0);
        if (item.id.find("wvr") != std::string::npos) item.tags.push_back("wvr");

        const std::size_t nEnt = hub->previewEntityCount(item);
        INFO("Built-in scenario: " << item.id << " OOB=" << hub->previewOobSummary(item));
        CHECK(nEnt >= 2u);
        ++checkedBuiltins;
    }
    CHECK(checkedBuiltins >= 14);

    // 2. Built-in "新建场景" starter template uses lat=/lon=/alt_m=/speed_ms=/aircraft_type=
    {
        ui::LiveScenarioItem starter{};
        starter.id = "user_starter_test";
        starter.originLatDeg = 37.62;
        starter.originLonDeg = -122.38;
        starter.pythonCode = R"(
SCENARIO_META = {"id": "user_starter_test", "title": "自定义测试", "origin_lat": 37.62, "origin_lon": -122.38}
def setup(sim):
    sim.add_aircraft(
        callsign="blue-lead-1",
        aircraft_type="jsbsim:f16c",
        side="blue",
        lat=37.62,
        lon=-122.45,
        alt_m=3000.0,
        heading_deg=90.0,
        speed_ms=230.0,
    )
)";
        CHECK(hub->previewEntityCount(starter) == 1u);
    }

    // 3. User-created 1v1 BVR with arithmetic expressions + lat=/lon= aliases (e.g. j20_vs_f22_1v1)
    {
        ui::LiveScenarioItem u1{};
        u1.id = "j20_vs_f22_1v1_expr";
        u1.originLatDeg = 37.50;
        u1.originLonDeg = -123.00;
        u1.pythonCode = R"(
SCENARIO_META = {"title": "J-20A vs F-22A", "origin_lat": 37.50, "origin_lon": -123.00}
ORIGIN_LAT = 37.50
ORIGIN_LON = -123.00
SEP_KM = 90.0
HALF_DLON = (SEP_KM * 0.5) / (111.32 * math.cos(math.radians(ORIGIN_LAT)))
def setup(sim):
    sim.add_aircraft(callsign="blue-f22-1", aircraft_type="jsbsim:f22a", side="blue",
                     lat=ORIGIN_LAT, lon=ORIGIN_LON - HALF_DLON, alt_m=11000.0, heading_deg=90.0, speed_ms=340.0)
    sim.add_aircraft(callsign="red-j20-1", aircraft_type="jsbsim:j20a", side="red",
                     lat=ORIGIN_LAT, lon=ORIGIN_LON + HALF_DLON, alt_m=11000.0, heading_deg=270.0, speed_ms=340.0)
)";
        CHECK(hub->previewEntityCount(u1) == 2u);
        CHECK(hub->previewOobSummary(u1).find("F-22A") != std::string::npos);
        CHECK(hub->previewOobSummary(u1).find("J-20A") != std::string::npos);
    }

    // 4. User-created scenario with bare aircraft types + dict specs + multi-file helper
    {
        ui::LiveScenarioItem u2{};
        u2.id = "j20_vs_f22_1v1_multifile";
        u2.originLatDeg = 37.50;
        u2.originLonDeg = -123.00;
        u2.pythonCode = "SCENARIO_META = {\"title\": \"J-20A vs F-22A\"}\nfrom agents.setup_forces import deploy\ndef setup(sim): deploy(sim)\n";
        u2.fileContents["main.py"] = u2.pythonCode;
        u2.fileContents["agents/setup_forces.py"] = R"(
def deploy(sim):
    f22_lat, f22_lon = offset_deg(37.50, -123.00, 0.0, -45000.0)
    j20_lat, j20_lon = offset_deg(37.50, -123.00, 0.0, +45000.0)
    sim.add_aircraft("blue-f22", "f22a", side="blue", lat=f22_lat, lon=f22_lon, alt_m=10500.0, heading_deg=90.0, speed_ms=320.0)
    sim.add_aircraft("red-j20", "j20a", side="red", lat=j20_lat, lon=j20_lon, alt_m=10500.0, heading_deg=270.0, speed_ms=320.0)
)";
        CHECK(hub->previewEntityCount(u2) == 2u);
    }

    // 5. Truly empty earth scenario honestly reports 0 entities ("等待脚本实体部署")
    {
        ui::LiveScenarioItem empty{};
        empty.id = "empty_earth_test";
        empty.pythonCode = "SCENARIO_META = {\"title\": \"空地球\"}\ndef setup(sim):\n    pass\n";
        CHECK(hub->previewEntityCount(empty) == 0u);
    }
}

TEST_CASE("Pass 25 physical atmospheric optics, SkyDome radiative transfer and Koschmieder path", "[render][pass25]") {
    // 1. Kasten-Young solar airmass reddening, geometric horizon dip at high altitude, stratospheric sky darkening
    const vsg::dvec3 zenith(0.0, 0.0, 1.0);
    const auto sunAtDeg = [](double elDeg) {
        const double r = elDeg * kDegToRad;
        return vsg::dvec3(std::cos(r), 0.0, std::sin(r));
    };

    const auto noon = world::daylightAt(sunAtDeg(55.0), zenith, 0.0, 0.0, 50000.0);
    const auto sunset = world::daylightAt(sunAtDeg(2.5), zenith, 0.0, 0.0, 50000.0);
    const auto overcastNoon = world::daylightAt(sunAtDeg(55.0), zenith, 0.95, 0.0, 15000.0);
    const auto stratoNoon = world::daylightAt(sunAtDeg(55.0), zenith, 0.0, 22000.0, 50000.0);

    CHECK(noon.sun > 0.7f);
    CHECK(sunset.sun > 0.05f);
    CHECK(sunset.sun < noon.sun * 0.7f);
    // Low sun must strongly redden through Rayleigh + Chappuis ozone extinction (R/B ratio >> noon)
    const float noonRB = noon.sunColour.r / std::max(noon.sunColour.b, 1e-4f);
    const float sunsetRB = sunset.sunColour.r / std::max(sunset.sunColour.b, 1e-4f);
    CHECK(sunsetRB > noonRB * 1.6f);
    // Overcast attenuates direct sun while preserving diffuse ambient/sky fill
    CHECK(overcastNoon.sun < noon.sun * 0.25f);
    CHECK(overcastNoon.ambient > 0.1f);
    // Stratospheric sky scatter drops dramatically above 20 km (~exp(-22/8) < 0.07)
    CHECK(stratoNoon.sky < noon.sky * 0.25f);

    // Geometric horizon dip: at -2.5 deg below sea-level horizon, ground is dark but 18 km altitude sees sunlit sun!
    const auto groundBelowHorizon = world::daylightAt(sunAtDeg(-2.5), zenith, 0.0, 0.0, 50000.0);
    const auto hiAltHorizon = world::daylightAt(sunAtDeg(-2.5), vsg::dvec3(0.0, 0.0, 6371000.0 + 18000.0), 0.0, -1.0, 50000.0);
    CHECK(groundBelowHorizon.sun < 0.02f);
    CHECK(hiAltHorizon.sun > 0.10f);

    // Koschmieder extinction & exact two-scale-height exponential optical path
    CHECK(world::koschmiederBetaM(2000.0) > world::koschmiederBetaM(50000.0) * 15.0);
    const double pathLow = world::exponentialOpticalPathM(20000.0, 0.0, 0.0, 1200.0);
    const double pathHigh = world::exponentialOpticalPathM(20000.0, 10000.0, 10000.0, 1200.0);
    const double pathSlant = world::exponentialOpticalPathM(20000.0, 0.0, 10000.0, 1200.0);
    CHECK(pathLow == Catch::Approx(20000.0).margin(1.0));
    CHECK(pathHigh < 10.0);
    CHECK(pathSlant > pathHigh);
    CHECK(pathSlant < pathLow * 0.2);

    // 2. SkyDome physical radiance: stratospheric zenith darkens, sunset horizon reddens, haze whitens, night is dark
    const vsg::vec3 viewZenith(0.0f, 0.0f, 1.0f);
    const vsg::vec3 viewHorizonSun(0.996f, 0.0f, 0.087f);
    const vsg::vec3 sunHigh(0.5f, 0.0f, 0.866f);
    const vsg::vec3 sunLow(0.999f, 0.0f, 0.044f);
    const vsg::vec3 sunNight(0.94f, 0.0f, -0.34f);

    const vsg::vec3 zSea = world::SkyDome::radianceAt(viewZenith, sunHigh, 0.0, 50000.0, 0.0);
    const vsg::vec3 zStrato = world::SkyDome::radianceAt(viewZenith, sunHigh, 22000.0, 50000.0, 0.0);
    const vsg::vec3 hClear = world::SkyDome::radianceAt(viewHorizonSun, sunLow, 0.0, 50000.0, 0.0);
    const vsg::vec3 zHazy = world::SkyDome::radianceAt(viewZenith, sunHigh, 0.0, 3000.0, 0.0);
    const vsg::vec3 zNight = world::SkyDome::radianceAt(viewZenith, sunNight, 0.0, 50000.0, 0.0);

    CHECK(zSea.z > zSea.x);                 // Rayleigh blue zenith at sea level
    CHECK(vsg::length(zStrato) < vsg::length(zSea) * 0.28f); // Deep dark indigo stratosphere at 22 km
    CHECK(hClear.x > hClear.z);             // Warm sunset sky toward low sun
    CHECK((zHazy.x / std::max(zHazy.z, 1e-4f)) > (zSea.x / std::max(zSea.z, 1e-4f))); // Mie haze desaturates blue
    CHECK(vsg::length(zNight) < 0.08f);     // Astronomical night is dark

    // GPU SkyDome GLSL shader builds cleanly without Vulkan device
    auto opts = vsg::Options::create();
    world::SkyDome dome(opts, vsg::dvec3(0.5, 0.0, 0.866));
    REQUIRE(dome.node());
    dome.setWeather(12000.0, 0.45);
    dome.update(vsg::dvec3(0.0, 0.0, 6371000.0 + 15000.0));
}

TEST_CASE("Pass 25 ICAO PAPI optical glide path, runway shaders, EMALS steam, ocean whitecaps, exhaust and Wilson cloud", "[render][pass25]") {
    // 1. ICAO Annex 14 4-unit PAPI optical transition angles (3.50 / 3.167 / 2.833 / 2.50 deg)
    const auto pHigh = world::RunwayVisuals::evalPapiLights(4.0);
    const auto pSlHigh = world::RunwayVisuals::evalPapiLights(3.30);
    const auto pOnGlide = world::RunwayVisuals::evalPapiLights(3.0);
    const auto pSlLow = world::RunwayVisuals::evalPapiLights(2.65);
    const auto pLow = world::RunwayVisuals::evalPapiLights(2.0);
    CHECK((pHigh == std::array<bool, 4>{true, true, true, true}));       // 4W
    CHECK((pSlHigh == std::array<bool, 4>{false, true, true, true}));    // 1R 3W (innermost 3.5 deg is Red)
    CHECK((pOnGlide == std::array<bool, 4>{false, false, true, true}));  // 2R 2W on 3.0 deg glide
    CHECK((pSlLow == std::array<bool, 4>{false, false, false, true}));   // 3R 1W
    CHECK((pLow == std::array<bool, 4>{false, false, false, false}));    // 4R

    // Runway mesh emits unit forward vectors & PAPI geometry and live runway.vert/frag compile cleanly
    auto ell = vsg::EllipsoidModel::create();
    core::RunwaySpec rwy{};
    rwy.icao = "KSFO";
    rwy.leIdent = "10L";
    rwy.heIdent = "28R";
    rwy.leLatRad = 37.628 * kDegToRad;
    rwy.leLonRad = -122.393 * kDegToRad;
    rwy.heLatRad = 37.613 * kDegToRad;
    rwy.heLonRad = -122.357 * kDegToRad;
    rwy.leElevM = 4.0f;
    rwy.heElevM = 4.0f;
    rwy.lengthM = 3618.0;
    rwy.widthM = 61.0f;
    rwy.surface = core::RunwaySurface::Asphalt;
    rwy.paved = true;
    rwy.lighted = true;
    std::vector<vsg::vec3> rPos, rNorm, rFwds;
    std::vector<vsg::vec4> rGeom, rSpec, rMark;
    std::vector<std::uint32_t> rOIdx, rVIdx;
    const vsg::dvec3 anchor = ell->convertLatLongAltitudeToECEF(vsg::dvec3(37.62, -122.375, 4.0));
    const auto rStats = world::RunwayVisuals::appendRunwayMesh(rwy, *ell, anchor, rPos, rNorm, rGeom, rSpec, rMark, rOIdx, rVIdx, &rFwds);
    CHECK(rStats.opaqueVertices > 100u);
    REQUIRE(rFwds.size() == rPos.size());
    int papiVerts = 0;
    for (std::size_t i = 0; i < rPos.size(); ++i) {
        CHECK(vsg::length(rFwds[i]) == Catch::Approx(1.0f).margin(0.02f));
        if (rSpec[i].w >= 3.5f) ++papiVerts;
    }
    CHECK(papiVerts >= 32); // 8 PAPI optical boxes (4 per runway end)

    const std::filesystem::path shaderDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "clouds" / "shaders";
    if (std::filesystem::exists(shaderDir / "runway.frag")) {
        auto opts = vsg::Options::create();
        world::RunwayVisuals rv(opts, shaderDir, ell);
        CHECK(rv.valid());
    }

    // 2. Carrier catapult steam physics: ZERO steam on EMALS (CVN-78, CV-18) and STOBAR (CV-16);
    //    ambient temp/RH-scaled steam on C-13 steam catapults (CVN-68)
    const effects::CarrierGeometry cGeom{};
    effects::CarrierVisualOverlayState cOv{};
    cOv.catapultFiring[0] = true;
    cOv.catapultShuttleProgress[0] = 0.55;
    cOv.catapultFiring[1] = true;
    cOv.catapultShuttleProgress[1] = 0.35;
    std::vector<vsg::vec3> sVerts(world::CarrierVisuals::kSteamVertexCount);
    std::vector<vsg::vec4> sCols(world::CarrierVisuals::kSteamVertexCount);

    const auto idFord = world::CarrierVisuals::resolveCarrierIdentity("CVN-78");
    world::CarrierVisuals::fillCatapultSteamVertices(cGeom, cOv, 10.0, sVerts.data(), sCols.data(), sVerts.size(), &idFord, 280.0, 0.85);
    float maxFordAlpha = 0.0f;
    for (const auto& c : sCols) maxFordAlpha = std::max(maxFordAlpha, c.a);
    CHECK(maxFordAlpha == 0.0f);

    const auto idFujian = world::CarrierVisuals::resolveCarrierIdentity("CV-18");
    world::CarrierVisuals::fillCatapultSteamVertices(cGeom, cOv, 10.0, sVerts.data(), sCols.data(), sVerts.size(), &idFujian, 280.0, 0.85);
    float maxFujianAlpha = 0.0f;
    for (const auto& c : sCols) maxFujianAlpha = std::max(maxFujianAlpha, c.a);
    CHECK(maxFujianAlpha == 0.0f);

    const auto idNimitz = world::CarrierVisuals::resolveCarrierIdentity("CVN-68");
    world::CarrierVisuals::fillCatapultSteamVertices(cGeom, cOv, 10.0, sVerts.data(), sCols.data(), sVerts.size(), &idNimitz, 276.0, 0.90);
    float maxNimitzColdAlpha = 0.0f;
    for (const auto& c : sCols) maxNimitzColdAlpha = std::max(maxNimitzColdAlpha, c.a);
    world::CarrierVisuals::fillCatapultSteamVertices(cGeom, cOv, 10.0, sVerts.data(), sCols.data(), sVerts.size(), &idNimitz, 308.0, 0.25);
    float maxNimitzHotAlpha = 0.0f;
    for (const auto& c : sCols) maxNimitzHotAlpha = std::max(maxNimitzHotAlpha, c.a);
    CHECK(maxNimitzColdAlpha > 0.25f);
    CHECK(maxNimitzHotAlpha > 0.05f);
    CHECK(maxNimitzColdAlpha > maxNimitzHotAlpha * 1.4f);

    // 3. Monahan & O'Muircheartaigh (1980) ocean whitecap fraction: strictly 0 in Beaufort 0..2, monotonic above onset
    CHECK(world::Clouds::oceanWhitecapCover(0.0) == 0.0);
    CHECK(world::Clouds::oceanWhitecapCover(2.0) == 0.0);
    CHECK(world::Clouds::oceanWhitecapCover(3.3) == 0.0);
    const double wc5 = world::Clouds::oceanWhitecapCover(5.5);
    const double wc9 = world::Clouds::oceanWhitecapCover(8.5);
    const double wc13 = world::Clouds::oceanWhitecapCover(12.5);
    const double wc18 = world::Clouds::oceanWhitecapCover(17.5);
    const double wc24 = world::Clouds::oceanWhitecapCover(23.5);
    CHECK(wc5 > 0.0);
    CHECK(wc9 > wc5);
    CHECK(wc13 > wc9);
    CHECK(wc18 > wc13);
    CHECK(wc24 > wc18);
    CHECK(wc24 <= 0.30);

    // 4. Exhaust: dead windmilling engine suppresses fake glow/shimmer; live atmosphere alters ambient density row
    auto opts = vsg::Options::create();
    world::Exhaust exhaust(2, opts);
    REQUIRE(exhaust.valid());
    sim::VehicleState st{};
    st.engineCount = 1;
    st.engineN2[0] = 38.0; // Windmilling core RPM in flight
    st.airspeedTrueMs = 220.0;
    st.altitudeMslM = 3000.0;
    ipc::TacticalPropulsionExtWireV1 propDead{};
    propDead.engineCount = 1;
    propDead.engineN2[0] = 38.0f;
    propDead.thrustN[0] = 0.0f;
    propDead.fuelFlowKgS[0] = 0.0f;
    CHECK_FALSE(exhaust.set(0, 0, 0.4, 0.4, st, 0, world::Exhaust::Kind{}, &propDead));

    ipc::TacticalPropulsionExtWireV1 propLive = propDead;
    propLive.engineN2[0] = 92.0f;
    propLive.thrustN[0] = 55000.0f;
    propLive.fuelFlowKgS[0] = 1.25f;
    exhaust.setAtmosphere(250.0, 102000.0);
    REQUIRE(exhaust.set(0, 0, 0.4, 0.4, st, 0, world::Exhaust::Kind{}, &propLive));
    const float coldDensity = exhaust.rows()->at(9).x;
    exhaust.setAtmosphere(315.0, 99000.0);
    REQUIRE(exhaust.set(0, 0, 0.4, 0.4, st, 0, world::Exhaust::Kind{}, &propLive));
    const float hotDensity = exhaust.rows()->at(9).x;
    CHECK(coldDensity > hotDensity * 1.20f);

    // 5. Wilson blast adiabatic rarefaction condensation physics
    const double wilsonHumidSea = world::GpuParticles::wilsonCondensationFactor(200.0, 0.85);
    const double wilsonDryDesert = world::GpuParticles::wilsonCondensationFactor(200.0, 0.15);
    const double wilsonMidAlt = world::GpuParticles::wilsonCondensationFactor(5000.0, 0.65);
    const double wilsonStrato = world::GpuParticles::wilsonCondensationFactor(15000.0, 0.85);
    CHECK(wilsonHumidSea > 0.75);
    CHECK(wilsonDryDesert == 0.0);
    CHECK(wilsonMidAlt < wilsonHumidSea * 0.5);
    CHECK(wilsonStrato == 0.0);
}

TEST_CASE("Pass 30 optical canopy PBR, unified live Koschmieder scattering, maritime bounce, and plume shaders",
          "[render][pass30]") {
    auto opts = vsg::Options::create();
    auto compiler = vsg::ShaderCompiler::create();
    REQUIRE(compiler);
    REQUIRE(compiler->supported());

    // 1. Sky::createSunLight + setDaylight pack live (betaM, overcast, eyeAltKm) into "atmo" carrier
    //    and update maritime vs. land ground bounce color cleanly.
    auto sunNode = world::createSunLight(172, 12.0);
    REQUIRE(sunNode);
    const vsg::dvec3 zenith(0.0, 0.0, 1.0);
    const vsg::dvec3 sunDir = vsg::normalize(vsg::dvec3(0.4, 0.0, 0.9));
    const vsg::vec3 seaBounce(0.28f, 0.46f, 0.62f);
    world::setDaylight(sunNode.get(), sunDir, zenith, 0.65, 6000.0, 4200.0, seaBounce);

    auto* grp = dynamic_cast<vsg::Group*>(sunNode.get());
    REQUIRE(grp != nullptr);
    vsg::AmbientLight* atmo = nullptr;
    vsg::DirectionalLight* ground = nullptr;
    for (auto& ch : grp->children) {
        if (auto* a = dynamic_cast<vsg::AmbientLight*>(ch.get()); a && a->name == "atmo") atmo = a;
        if (auto* d = dynamic_cast<vsg::DirectionalLight*>(ch.get()); d && d->name == "ground") ground = d;
    }
    REQUIRE(atmo != nullptr);
    REQUIRE(ground != nullptr);
    CHECK(atmo->intensity == Catch::Approx(1.0e-6f));
    CHECK(atmo->color.r == Catch::Approx(static_cast<float>(world::koschmiederBetaM(6000.0))).epsilon(1e-3));
    CHECK(atmo->color.g == Catch::Approx(0.65f).margin(1e-4f));
    CHECK(atmo->color.b == Catch::Approx(4.2f).margin(1e-3f));
    CHECK(ground->color.b > ground->color.r * 1.8f); // Maritime ocean bounce is cool blue-teal

    // 2. Terrain Scattering & Aviation PBR shaders inject unified live atmosphere + optical canopy Fresnel
    //    and compile cleanly to valid SPIR-V.
    auto phongSet = vsg::createPhongShaderSet(opts);
    REQUIRE(phongSet);
    world::addAerialPerspective(*phongSet);
    std::string phongFrag;
    for (auto& st : phongSet->stages) {
        if (st && st->module && st->stage == VK_SHADER_STAGE_FRAGMENT_BIT) phongFrag = st->module->source;
    }
    CHECK(phongFrag.find("fsimEyeAltM") != std::string::npos);
    CHECK(phongFrag.find("fsimBetaM = clamp(fsimAtmo.r") != std::string::npos);
    CHECK(compiler->compile(phongSet->stages));

    auto pbrSet = vsg::createPhysicsBasedRenderingShaderSet(opts);
    REQUIRE(pbrSet);
    world::addAviationPbrEnvironment(*pbrSet);
    std::string pbrFrag;
    for (auto& st : pbrSet->stages) {
        if (st && st->module && st->stage == VK_SHADER_STAGE_FRAGMENT_BIT) pbrFrag = st->module->source;
    }
    CHECK(pbrFrag.find("fsimIsGoldCanopy") != std::string::npos);
    CHECK(pbrFrag.find("fsimAtmoBetaM") != std::string::npos);
    CHECK(pbrFrag.find("fsimInScat") != std::string::npos);
    CHECK(compiler->compile(pbrSet->stages));

    // 3. Exhaust plumeExpose daylight shader (replaces isolated AgX desaturation blowout)
    const std::string exhaustSrc(world::Exhaust::marchSource());
    CHECK(exhaustSrc.find("plumeExpose") != std::string::npos);
    CHECK(exhaustSrc.find("plumeAgx") == std::string::npos);
}

TEST_CASE("Tacview 3-tier luminance hierarchy dims Earth (-5) and 3-D layers (-3) while keeping entities full-bright and missile sizing restored",
          "[tacview][render][pass31]") {
    auto opts = vsg::Options::create();
    auto ell = vsg::EllipsoidModel::create();
    auto compiler = vsg::ShaderCompiler::create();
    REQUIRE(compiler);
    REQUIRE(compiler->supported());

    // 1. Pre-Pass-28 missile Tacview sizing restored: 44 px target span (not inflated 58 px), fighters 68 px
    const double fovY = 45.0 * kDegToRad;
    const double distM = 10000.0;
    const double mslR = 1.85;
    const double jetR = 7.5;
    const double mslScale = world::VehicleVisuals::computeTacviewScale(distM, fovY, 1080.0, mslR, true);
    const double jetScale = world::VehicleVisuals::computeTacviewScale(distM, fovY, 1080.0, jetR, false);
    const double mslPx = (2.0 * mslR * mslScale) / (2.0 * distM * std::tan(0.5 * fovY)) * 1080.0;
    const double jetPx = (2.0 * jetR * jetScale) / (2.0 * distM * std::tan(0.5 * fovY)) * 1080.0;
    CHECK(mslPx > 40.0);
    CHECK(mslPx < 50.0); // ~46.8 px with depthCue at 10 km (was inflated > 61 px at baseTargetPx=58)
    CHECK(jetPx > 65.0);
    CHECK(jetPx < 76.0);
    CHECK(mslPx < jetPx * 0.72);

    // 2. Tier 1 (Earth environment) linear dimming: 1.0x in Realistic, 0.22x linear (~0.50 sRGB / -5/10) in Tacview
    auto sunNode = world::createSunLight(172, 12.0);
    REQUIRE(sunNode);
    const vsg::dvec3 zenith(0.0, 0.0, 1.0);
    const vsg::dvec3 sunDir = vsg::normalize(vsg::dvec3(0.4, 0.0, 0.9));
    world::setDaylight(sunNode.get(), sunDir, zenith, 0.0, 50000.0, 5000.0, vsg::vec3(0.66f, 0.63f, 0.56f), 1.0f);

    auto readLightIntensities = [&](float& outSun, float& outSky, float& outGround, float& outAmb, float& outAtmo) {
        auto* grp = dynamic_cast<vsg::Group*>(sunNode.get());
        REQUIRE(grp != nullptr);
        for (auto& ch : grp->children) {
            if (auto* d = dynamic_cast<vsg::DirectionalLight*>(ch.get())) {
                if (d->name == "sun") outSun = d->intensity;
                else if (d->name == "sky") outSky = d->intensity;
                else if (d->name == "ground") outGround = d->intensity;
            } else if (auto* a = dynamic_cast<vsg::AmbientLight*>(ch.get())) {
                if (a->name == "atmo") outAtmo = a->intensity;
                else outAmb = a->intensity;
            }
        }
    };
    float sunFull = 0.0f, skyFull = 0.0f, gndFull = 0.0f, ambFull = 0.0f, atmoFull = 0.0f;
    readLightIntensities(sunFull, skyFull, gndFull, ambFull, atmoFull);
    CHECK(sunFull > 0.5f);

    world::setDaylight(sunNode.get(), sunDir, zenith, 0.0, 50000.0, 5000.0, vsg::vec3(0.66f, 0.63f, 0.56f), 0.22f);
    float sunDim = 0.0f, skyDim = 0.0f, gndDim = 0.0f, ambDim = 0.0f, atmoDim = 0.0f;
    readLightIntensities(sunDim, skyDim, gndDim, ambDim, atmoDim);
    CHECK(sunDim == Catch::Approx(sunFull * 0.22f).epsilon(1e-4));
    CHECK(skyDim == Catch::Approx(skyFull * 0.22f).epsilon(1e-4));
    CHECK(gndDim == Catch::Approx(gndFull * 0.22f).epsilon(1e-4));
    CHECK(ambDim == Catch::Approx(ambFull * 0.22f).epsilon(1e-4));
    CHECK(atmoDim == Catch::Approx(1.0e-6f)); // Atmospheric telemetry carrier untouched

    // 3. SkyDome, Atmosphere, and CarrierVisuals brightness scale controls default to 1.0 and clamp cleanly
    world::SkyDome skyDome(opts, sunDir);
    CHECK(skyDome.brightnessScale() == Catch::Approx(1.0f));
    skyDome.setBrightnessScale(0.22f);
    CHECK(skyDome.brightnessScale() == Catch::Approx(0.22f));
    skyDome.setBrightnessScale(-5.0f);
    CHECK(skyDome.brightnessScale() == Catch::Approx(0.05f));

    world::Atmosphere atmoShell(opts, ell, sunDir);
    CHECK(atmoShell.brightnessScale() == Catch::Approx(1.0f));
    atmoShell.setBrightnessScale(0.22f);
    CHECK(atmoShell.brightnessScale() == Catch::Approx(0.22f));

    world::CarrierVisuals carrierVis(opts);
    CHECK(carrierVis.brightnessScale() == Catch::Approx(1.0f));
    carrierVis.setBrightnessScale(0.22f);
    CHECK(carrierVis.brightnessScale() == Catch::Approx(0.22f));

    // 4. Tier 2 (3-D tactical layers) shader & runway shader compile cleanly with Tacview luminance hierarchy
    auto readFileStr = [](const std::filesystem::path& p) {
        std::ifstream ifs(p, std::ios::binary);
        REQUIRE(ifs.good());
        return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    };
#ifdef FSIM_TEST_AIRCRAFT_DIR
    const std::filesystem::path shaderRoot = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "assets" / "clouds" / "shaders";
#else
    const std::filesystem::path shaderRoot = std::filesystem::path("assets") / "clouds" / "shaders";
#endif
    const std::string tvFragSrc = readFileStr(shaderRoot / "tactical_volume.frag");
    CHECK(tvFragSrc.find("tacviewLumaMul = mix(1.0, 0.46, isTacview)") != std::string::npos);
    {
        auto vs = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main",
                                           readFileStr(shaderRoot / "tactical_volume.vert"));
        auto fs = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", tvFragSrc);
        vsg::ShaderStages st{vs, fs};
        CHECK(compiler->compile(st));
    }
    const std::string rwyFragSrc = readFileStr(shaderRoot / "runway.frag");
    CHECK(rwyFragSrc.find("frame.envScale.x") != std::string::npos);
    {
        auto vs = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main",
                                           readFileStr(shaderRoot / "runway.vert"));
        auto fs = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", rwyFragSrc);
        vsg::ShaderStages st{vs, fs};
        CHECK(compiler->compile(st));
    }
    const std::string oceanFragSrc = readFileStr(shaderRoot / "ocean" / "ocean.frag");
    CHECK(oceanFragSrc.find("P_oceanLight.w") != std::string::npos);
    const std::string composeFragSrc = readFileStr(shaderRoot / "composite.frag");
    CHECK(composeFragSrc.find("P_oceanLight.w") != std::string::npos);
}
