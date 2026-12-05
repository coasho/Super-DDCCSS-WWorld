// Req #4 Tacview-Style Observation Mode & AI-Era Scenario Hub Unit Tests (CPU-only, no Vulkan device required).

#include "visualization/scene/AviationPbr.h"
#include "visualization/scene/CarrierVisuals.h"
#include "visualization/scene/VehicleVisuals.h"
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

    // 2. Adaptive 3-D mesh scaling math: strictly 1:1 close up, smooth growth across BVR, clamped <= 120x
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
    CHECK(s25km <= 120.0);
    CHECK(s200km == Catch::Approx(120.0));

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
