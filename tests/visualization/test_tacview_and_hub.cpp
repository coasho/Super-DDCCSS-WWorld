// Req #4 Tacview-Style Observation Mode & AI-Era Scenario Hub Unit Tests (CPU-only, no Vulkan device required).

#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/ScenarioHubGui.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"
#include "visualization/vfx/effects/TacviewRibbon.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vsgImGui/imgui.h>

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

TEST_CASE("ScenarioHubGui discovers all 6 flagship fsim.scenario.v1 specs and renders studio drawer", "[scenario_hub][ui]") {
#ifdef FSIM_TEST_SCENARIOS_DIR
    const std::filesystem::path scenariosDir(FSIM_TEST_SCENARIOS_DIR);
#else
    const std::filesystem::path scenariosDir("scenarios");
#endif
    const auto cards = ui::ScenarioHubGui::scanScenarios(scenariosDir);
    REQUIRE(cards.size() == 6u);

    std::set<std::string> ids;
    for (const auto& c : cards) {
        ids.insert(c.id);
        CHECK_FALSE(c.titleZh.empty());
        CHECK_FALSE(c.summaryZh.empty());
        CHECK(c.aircraftCount >= 2u);
        CHECK((c.recommendedViewMode == "tacview" || c.recommendedViewMode == "realistic"));
    }
    CHECK(ids.count("bvr_1v1_fox3") == 1u);
    CHECK(ids.count("bvr_4v4_awacs_ew") == 1u);
    CHECK(ids.count("carrier_case1_ops") == 1u);
    CHECK(ids.count("tanker_refuel_wing") == 1u);
    CHECK(ids.count("dogfight_wvr_2v2") == 1u);
    CHECK(ids.count("rcs_engineering_proving_ground") == 1u);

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

    // Headless ImGui render of ScenarioHubGui drawer when toggled open.
    initHeadlessImGui(1920.0f, 1080.0f);
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->scenarioHubOpen.store(true, std::memory_order_relaxed);
    auto hub = ui::ScenarioHubGui::create(controls);
    hub->setScenarios(cards);
    CHECK(hub->selectScenarioById("bvr_4v4_awacs_ew"));

    ImGui::NewFrame();
    auto* dummyCb = reinterpret_cast<vsg::CommandBuffer*>(alignof(vsg::CommandBuffer));
    hub->record(*dummyCb);
    ImGui::Render();
    CHECK(ImGui::GetDrawData()->TotalVtxCount > 0);
    ImGui::DestroyContext();
}
