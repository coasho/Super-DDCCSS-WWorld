// VIS-M14 Visualization & Fleet VFX unit tests (CPU-only, no Vulkan device required):
// - B-57: 8-engine Exhaust::kPerSlot (B-52H 8x TF33), per-engine turbineExitK (F-22A / Mirage 2000)
// - B-59: Rotorcraft (UH-60, UH-1H) and turboprop (C-130J) placed exhaust heat-haze & rotor disk manifests
// - OfflineTiles::hasAnyChild & ElevatedTile::pruneOfflineLeaves (zero read_subtile warning spam)
// - CameraController 4-mode contract & TacticalVolumes Blue/Red affiliation

#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "visualization/scene/CameraController.h"
#include "visualization/scene/ElevatedTile.h"
#include "visualization/scene/Interpolator.h"
#include "visualization/scene/OfflineTiles.h"
#include "visualization/scene/VehicleVisuals.h"
#include "visualization/scene/WeaponFollowPolicy.h"
#include "visualization/vfx/effects/Exhaust.h"
#include "visualization/vfx/effects/TacticalVolumes.h"
#include "visualization/vfx/effects/WingVapour.h"
#include "visualization/vfx/flow/FlowSolver.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vsgXchange/all.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

using namespace fsim;

namespace {

sim::VehicleState sampleAirborneState(double latDeg, double lonDeg, double altM, double speedMs) {
    sim::VehicleState s{};
    s.simTime = 5.0;
    s.latitudeRad = latDeg * 3.14159265358979323846 / 180.0;
    s.longitudeRad = lonDeg * 3.14159265358979323846 / 180.0;
    s.altitudeMslM = altM;
    s.altitudeAglM = altM;
    auto ell = vsg::EllipsoidModel::create();
    const vsg::dvec3 p = ell->convertLatLongAltitudeToECEF(vsg::dvec3(latDeg, lonDeg, altM));
    s.positionEcef[0] = p.x;
    s.positionEcef[1] = p.y;
    s.positionEcef[2] = p.z;
    // Level north-facing body frame at equator/prime-ish orientation: build valid orthonormal ECEF basis.
    const vsg::dvec3 up = vsg::normalize(p);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 north = vsg::normalize(vsg::cross(up, east));
    const vsg::dvec3 down = -up;
    // Columns of rotationBodyToEcef are body X (north), body Y (east), body Z (down) in row-major order.
    s.rotationBodyToEcef[0] = north.x; s.rotationBodyToEcef[1] = east.x; s.rotationBodyToEcef[2] = down.x;
    s.rotationBodyToEcef[3] = north.y; s.rotationBodyToEcef[4] = east.y; s.rotationBodyToEcef[5] = down.y;
    s.rotationBodyToEcef[6] = north.z; s.rotationBodyToEcef[7] = east.z; s.rotationBodyToEcef[8] = down.z;
    s.velocityBodyMs[0] = speedMs;
    s.airspeedTrueMs = speedMs;
    s.mach = speedMs / 340.0;
    s.engineCount = 4;
    for (int i = 0; i < 4; ++i) {
        s.throttlePosition[i] = 0.85;
        s.engineN2[i] = 92.0;
        s.thrustN[i] = 60000.0;
        s.engineRpm[i] = 300.0;
    }
    return s;
}

} // namespace

TEST_CASE("VIS-M14 B-57 8-engine B-52H flames and per-engine turbineExitK manifest override", "[vis-m14][render][b57]") {
    static_assert(world::Exhaust::kPerSlot == 8u);

    // Per-engine turbineExitK raises reheat total temperature physically (Mirage 2000 M53-P2 1180 K vs default 1050 K).
    const double tDefault = world::Exhaust::reheatTotalK(0.36, 64300.0, 95100.0, world::Exhaust::kTurbineExitK);
    const double tM53 = world::Exhaust::reheatTotalK(0.36, 64300.0, 95100.0, 1180.0);
    CHECK(tM53 > tDefault + 100.0);
    CHECK(tM53 <= world::Exhaust::kMostReheatK);

    // Verify F-22A and Mirage 2000 manifests parse their custom turbineExitK values.
    {
        world::VehicleVisuals::Settings f22;
        f22.modelPath = (std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR) / "f22a" / "f22a.glb").string();
        REQUIRE(world::VehicleVisuals::applyManifest(f22));
        REQUIRE(f22.engineExhaustK.count(0) == 1u);
        REQUIRE(f22.engineExhaustK.count(1) == 1u);
        CHECK(f22.engineExhaustK[0] == Catch::Approx(1280.0));
    }
    {
        world::VehicleVisuals::Settings m2k;
        m2k.modelPath = (std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR) / "mirage2000" / "mirage2000.glb").string();
        REQUIRE(world::VehicleVisuals::applyManifest(m2k));
        REQUIRE(m2k.engineExhaustK.count(0) == 1u);
        CHECK(m2k.engineExhaustK[0] == Catch::Approx(1180.0));
    }

    // Load real B-52H model + manifest and drive all 8 engines through TacticalOverlayFrameV1.
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(FSIM_TEST_AIRCRAFT_DIR);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:b52h");
    const auto& shape = visuals.shape(0);
    REQUIRE(shape.valid);
    CHECK(shape.engines.size() == 8u);
    REQUIRE(shape.engineExhaustK.count(7) == 1u);
    CHECK(shape.engineExhaustK.at(7) == Catch::Approx(950.0));

    sim::VehicleState st = sampleAirborneState(37.62, -122.38, 9000.0, 240.0);
    ipc::TacticalOverlayFrameV1 tact;
    tact.simTime = st.simTime;
    ipc::TacticalPropulsionExtWireV1 prop{};
    prop.vehicleId = 1;
    prop.slot = 0;
    prop.engineCount = 8;
    prop.flags = 0u;
    for (int e = 0; e < 8; ++e) {
        prop.throttle[e] = 0.85f;
        prop.engineN2[e] = 91.0f;
        prop.thrustN[e] = 55000.0f;
        prop.fuelFlowKgS[e] = 0.72f;
    }
    tact.propulsion.push_back(prop);

    std::vector<sim::VehicleState> states{st};
    visuals.update(states, &tact);
    CHECK(visuals.flames().size() == 8u);

    // Cut engines 4..7 only: flames drop from 8 to 4, proving outboard engines are driven independently!
    for (int e = 4; e < 8; ++e) {
        tact.propulsion[0].engineN2[e] = 0.0f;
        tact.propulsion[0].thrustN[e] = 0.0f;
    }
    visuals.update(states, &tact);
    CHECK(visuals.flames().size() == 4u);
}

TEST_CASE("VIS-M14 B-59 rotorcraft and turboprop manifests drive placed exhaust heat haze and rotor geometry", "[vis-m14][render][b59]") {
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(FSIM_TEST_AIRCRAFT_DIR);
    world::VehicleVisuals visuals(3, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:uh60");
    visuals.setModel(1, {}, "jsbsim:uh1h");
    visuals.setModel(2, {}, "jsbsim:c130j");

    REQUIRE(visuals.shape(0).valid);
    CHECK(visuals.shape(0).rotors.size() == 2u);
    CHECK(visuals.shape(0).rotors[0].radiusM == Catch::Approx(8.18).margin(0.01));
    CHECK(visuals.shape(0).jets.size() == 2u);
    CHECK(visuals.shape(0).jets[0].exhaustStack);

    REQUIRE(visuals.shape(1).valid);
    CHECK(visuals.shape(1).rotors.size() == 2u);
    CHECK(visuals.shape(1).rotors[0].radiusM == Catch::Approx(7.355).margin(0.01));
    CHECK(visuals.shape(1).jets.size() == 1u);
    CHECK(visuals.shape(1).jets[0].exhaustStack);

    REQUIRE(visuals.shape(2).valid);
    CHECK(visuals.shape(2).rotors.size() == 4u);
    CHECK(visuals.shape(2).jets.size() == 4u);
    CHECK(visuals.shape(2).jets[0].exhaustStack);

    std::vector<sim::VehicleState> states{
        sampleAirborneState(37.62, -122.38, 12.0, 5.0),
        sampleAirborneState(37.63, -122.38, 12.0, 5.0),
        sampleAirborneState(37.64, -122.38, 1500.0, 140.0),
    };
    visuals.update(states);
    // 2 (UH-60) + 1 (UH-1H) + 4 (C-130J) = 7 placed exhaust heat-haze stacks!
    CHECK(visuals.flames().size() == 7u);
}

TEST_CASE("VIS-M14 OfflineTiles hasAnyChild and ElevatedTile leaf pruning stops missing subtile paging", "[vis-m14][render][terrain]") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / "fsim_vis_m14_offline_prune_test";
    std::error_code ec;
    fs::remove_all(root, ec);
    fs::create_directories(root / "img" / "0" / "0");
    fs::create_directories(root / "img" / "1" / "0");
    {
        std::ofstream(root / "img" / "0" / "0" / "0.jpg") << "x";
        std::ofstream(root / "img" / "1" / "0" / "0.jpg") << "x";
    }

    const std::string imgTmpl = (root / "img" / "{z}" / "{y}" / "{x}.jpg").generic_string();
    auto offline = world::OfflineTiles::create(imgTmpl, "", world::ElevationEncoding::Terrarium);
    CHECK(offline->hasAnyChild(0, 0, 0));
    CHECK_FALSE(offline->hasAnyChild(1, 0, 0));
    CHECK_FALSE(offline->hasAnyChild(1, 1, 1));

    // Build a synthetic tile group containing two PagedLODs: one with children on disk, one leaf without.
    auto group = vsg::Group::create();
    auto pParent = vsg::PagedLOD::create();
    pParent->bound = vsg::dsphere(0.0, 0.0, 0.0, 1000.0);
    pParent->filename = "0 0 0.tile";
    pParent->children[0] = vsg::PagedLOD::Child{0.25, {}};
    pParent->children[1] = vsg::PagedLOD::Child{0.0, vsg::Group::create()};

    auto pLeaf = vsg::PagedLOD::create();
    pLeaf->bound = vsg::dsphere(0.0, 0.0, 0.0, 500.0);
    pLeaf->filename = "0 0 1.tile";
    pLeaf->children[0] = vsg::PagedLOD::Child{0.25, {}};
    pLeaf->children[1] = vsg::PagedLOD::Child{0.0, vsg::Group::create()};

    group->addChild(pParent);
    group->addChild(pLeaf);

    const std::size_t pruned = world::ElevatedTile::pruneOfflineLeaves(group.get(), *offline);
    CHECK(pruned == 1u);
    CHECK(group->children[0].cast<vsg::PagedLOD>() != nullptr);
    CHECK(group->children[1].cast<vsg::PagedLOD>() == nullptr);
    auto collapsed = group->children[1].cast<vsg::CullGroup>();
    REQUIRE(collapsed != nullptr);
    CHECK(collapsed->bound.radius == Catch::Approx(500.0));

    // Direct ElevatedTile::read on a missing subtile must return empty silently (never a ReadError).
    auto tileSettings = vsg::createOpenStreetMapSettings(vsg::Options::create());
    tileSettings->imageLayer = imgTmpl;
    auto reader = world::ElevatedTile::create(tileSettings, vsg::Options::create(), offline);
    auto missing = reader->read("0 0 1.tile", vsg::Options::create());
    CHECK(missing == nullptr);

    fs::remove_all(root, ec);
}

TEST_CASE("VIS-M14 TacticalVolumes Blue/Red affiliation and clean 4-mode CameraController", "[vis-m14][render][camera]") {
    CHECK(world::CameraController::kModeCount == 4);
    CHECK(std::string(world::CameraController::modeName(world::CameraController::Mode::Chase)) == "chase");
    CHECK(std::string(world::CameraController::modeName(world::CameraController::Mode::Orbit)) == "orbit");
    CHECK(std::string(world::CameraController::modeName(world::CameraController::Mode::Overview)) == "overview");
    CHECK(std::string(world::CameraController::modeName(world::CameraController::Mode::Free)) == "free");

    CHECK(world::TacticalVolumes::inferSide("viper-1") == world::TacticalVolumes::Side::Blue);
    CHECK(world::TacticalVolumes::inferSide("blue_1") == world::TacticalVolumes::Side::Blue);
    CHECK(world::TacticalVolumes::inferSide("growler-red") == world::TacticalVolumes::Side::Red);
    CHECK(world::TacticalVolumes::inferSide("bandit-red") == world::TacticalVolumes::Side::Red);
    CHECK(world::TacticalVolumes::inferSide("Su27-1") == world::TacticalVolumes::Side::Red);
    CHECK(world::TacticalVolumes::inferSide("civil-01") == world::TacticalVolumes::Side::Neutral);

    // Detached Free / --view camera must keep its configured focus & held altitude when a vehicle appears and later dies.
    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create();
    auto camera = vsg::Camera::create(vsg::Perspective::create(45.0, 16.0 / 9.0, 1.0, 1e6), lookAt,
                                      vsg::ViewportState::create(VkExtent2D{1920, 1080}));
    auto ctrl = world::CameraController::create(camera, lookAt, ellipsoid);
    ctrl->setFreeView(37.640044, -122.312063, 1814.8, 24.0, 135.0, 10.0);
    ctrl->update(nullptr, 0.016);
    const vsg::dvec3 expectedCenter = lookAt->center;

    sim::VehicleState target{};
    const vsg::dvec3 targetEcef = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(37.640037, -122.313274, 1754.9));
    target.positionEcef[0] = targetEcef.x;
    target.positionEcef[1] = targetEcef.y;
    target.positionEcef[2] = targetEcef.z;
    ctrl->update(&target, 0.016);
    CHECK(vsg::length(lookAt->center - expectedCenter) < 1e-3);
    // Simulate vehicle death (target -> nullptr): Free camera must NOT snap to dead vehicle coordinates!
    ctrl->update(nullptr, 0.016);
    CHECK(vsg::length(lookAt->center - expectedCenter) < 1e-3);

    // Switching Free -> Chase while a live target is present must clear heldAltitude_ and re-attach cleanly.
    ctrl->update(&target, 0.016);
    ctrl->setMode(world::CameraController::Mode::Chase);
    ctrl->update(&target, 0.016);
    CHECK(vsg::length(lookAt->center - targetEcef) < 25.0);
}

TEST_CASE("Cruciform X-fin missiles attach condensation vortices to all four actual fin tips", "[render][vapour]") {
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(FSIM_TEST_AIRCRAFT_DIR);
    world::VehicleVisuals visuals(4, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:aim9x");
    visuals.setModel(1, {}, "jsbsim:pl15");
    visuals.setModel(2, {}, "jsbsim:aim120c");
    visuals.setModel(3, {}, "jsbsim:r73");

    const auto air = world::WingVapour::moistAir(2000.0, 0.90, 0.0);
    const double sat = world::WingVapour::saturationDeficit(air);
    REQUIRE(sat > 0.0);

    for (std::size_t idx = 0; idx < 4; ++idx) {
        const auto& shape = visuals.shape(idx);
        REQUIRE(shape.valid);
        REQUIRE(shape.cruciformFins.valid);
        const auto& cf = shape.cruciformFins;
        CHECK(cf.tipY > 0.10);
        CHECK(cf.tipY < 0.35);
        CHECK(std::abs(cf.tipY - shape.hi.y) < 0.02);
        CHECK(cf.upperTipZ < -0.10);
        CHECK(cf.lowerTipZ > 0.10);
        CHECK(std::abs(cf.upperTipZ + cf.lowerTipZ) < 0.03);
        CHECK(cf.bodyRadius > 0.04);
        CHECK(cf.bodyRadius < 0.15);

        world::WingVapour::Flight flight;
        flight.airspeedMs = 620.0;
        flight.alphaRad = 0.18;
        flight.betaRad = 0.0;
        const double tipTeX = cf.tipLeX - cf.tipChord;
        const double ur = world::WingVapour::deficit(shape, flight, air, vsg::dvec3(tipTeX, cf.tipY, cf.upperTipZ));
        const double ul = world::WingVapour::deficit(shape, flight, air, vsg::dvec3(tipTeX, -cf.tipY, cf.upperTipZ));
        const double lr = world::WingVapour::deficit(shape, flight, air, vsg::dvec3(tipTeX, cf.tipY, cf.lowerTipZ));
        const double ll = world::WingVapour::deficit(shape, flight, air, vsg::dvec3(tipTeX, -cf.tipY, cf.lowerTipZ));
        CHECK(ur > sat);
        CHECK(ul == Catch::Approx(ur).margin(1e-4));
        CHECK(lr == Catch::Approx(ur).margin(1e-4));
        CHECK(ll == Catch::Approx(ur).margin(1e-4));

        // Old buggy 0.50 m synthetic semispan must NOT condense.
        const double oldBogus = world::WingVapour::deficit(shape, flight, air, vsg::dvec3(tipTeX, 0.50, cf.upperTipZ));
        CHECK(oldBogus < 0.05 * ur);

        // No synthetic horizontal wing-sheet slab spanning empty air between the upper X-fins.
        const double midGap = world::WingVapour::deficit(shape, flight, air, vsg::dvec3(cf.tipLeX - 0.5 * cf.tipChord, 0.0, cf.upperTipZ));
        CHECK(midGap < 0.25 * ur);

        // Pure skid-to-turn yaw pull (alpha = 0, beta = +/-0.35) must shed symmetric vortices on ALL 4 X-fins
        // (no swept-wing slipBias erasing the starboard or port fin pair).
        for (double betaSign : {1.0, -1.0}) {
            world::WingVapour::Flight yawFlight;
            yawFlight.airspeedMs = 620.0;
            yawFlight.alphaRad = 0.0;
            yawFlight.betaRad = betaSign * 0.35;
            const double yawUr = world::WingVapour::deficit(shape, yawFlight, air, vsg::dvec3(tipTeX, cf.tipY, cf.upperTipZ));
            const double yawUl = world::WingVapour::deficit(shape, yawFlight, air, vsg::dvec3(tipTeX, -cf.tipY, cf.upperTipZ));
            const double yawLr = world::WingVapour::deficit(shape, yawFlight, air, vsg::dvec3(tipTeX, cf.tipY, cf.lowerTipZ));
            const double yawLl = world::WingVapour::deficit(shape, yawFlight, air, vsg::dvec3(tipTeX, -cf.tipY, cf.lowerTipZ));
            CHECK(yawUr > sat);
            CHECK(yawUl > sat);
            CHECK(yawLr > sat);
            CHECK(yawLl > sat);
            CHECK(yawUl == Catch::Approx(yawUr).epsilon(0.02));
            CHECK(yawLr == Catch::Approx(yawUr).epsilon(0.02));
            CHECK(yawLl == Catch::Approx(yawUr).epsilon(0.02));
        }
    }
}

TEST_CASE("Weapon-follow auto-switch activates only when following the launching aircraft", "[render][camera]") {
    using world::FocusVehicleInfo;
    using world::WeaponFocusDecision;
    using world::decideWeaponFocusSwitch;

    std::vector<FocusVehicleInfo> rows(4);
    rows[0] = {true, false, "shooter_j20a", vsg::dvec3(6378137.0, 0.0, 8000.0), true};
    rows[1] = {true, false, "bandit_f16c", vsg::dvec3(6378137.0, 25000.0, 8000.0), true};
    rows[2] = {true, true, "shooter_j20a-pl-15-1", vsg::dvec3(6378139.0, 2.0, 7998.0), true};
    rows[3] = {true, true, "shooter_j20a-pl-15-2", vsg::dvec3(6378141.0, 4.0, 7998.0), true};

    // Following launching aircraft with toggle ON -> Switch!
    CHECK(decideWeaponFocusSwitch(rows, 2, 0, true, true) == WeaponFocusDecision::Switch);
    // Following bandit (different aircraft) with toggle ON -> Ignore!
    CHECK(decideWeaponFocusSwitch(rows, 2, 1, true, true) == WeaponFocusDecision::Ignore);
    // Following launching aircraft with toggle OFF -> Ignore!
    CHECK(decideWeaponFocusSwitch(rows, 2, 0, true, false) == WeaponFocusDecision::Ignore);
    // Already following another missile -> Ignore!
    CHECK(decideWeaponFocusSwitch(rows, 3, 2, true, true) == WeaponFocusDecision::Ignore);
    // Non-weapon focus request always switches regardless of toggle!
    CHECK(decideWeaponFocusSwitch(rows, 1, 0, true, false) == WeaponFocusDecision::Switch);
    // Initial startup before any vehicle was followed -> Switch!
    CHECK(decideWeaponFocusSwitch(rows, 2, -1, false, true) == WeaponFocusDecision::Switch);

    // Longest-prefix disambiguation ("f16" vs "f16-lead"):
    std::vector<FocusVehicleInfo> prefixRows(3);
    prefixRows[0] = {true, false, "f16", vsg::dvec3(6378137.0, 0.0, 5000.0), true};
    prefixRows[1] = {true, false, "f16-lead", vsg::dvec3(6378137.0, 500.0, 5000.0), true};
    prefixRows[2] = {true, true, "f16-lead-aim-120c-1", vsg::dvec3(6378137.0, 502.0, 4999.0), true};
    CHECK(decideWeaponFocusSwitch(prefixRows, 2, 1, true, true) == WeaponFocusDecision::Switch);
    CHECK(decideWeaponFocusSwitch(prefixRows, 2, 0, true, true) == WeaponFocusDecision::Ignore);

    // Custom-named weapon fallback by proximity (< 200 m) + defer when pose not yet arrived:
    std::vector<FocusVehicleInfo> customRows = rows;
    customRows[2].name = "salvo_round_1";
    customRows[2].hasPos = false;
    CHECK(decideWeaponFocusSwitch(customRows, 2, 0, true, true) == WeaponFocusDecision::Defer);
    customRows[2].hasPos = true;
    CHECK(decideWeaponFocusSwitch(customRows, 2, 0, true, true) == WeaponFocusDecision::Switch);
    CHECK(decideWeaponFocusSwitch(customRows, 2, 1, true, true) == WeaponFocusDecision::Ignore);
}

TEST_CASE("CameraController preserves view parity across aircraft-to-missile switch and detach/reset", "[render][camera]") {
    auto ellipsoid = vsg::EllipsoidModel::create();
    auto lookAt = vsg::LookAt::create();
    auto camera = vsg::Camera::create();
    camera->viewMatrix = lookAt;
    auto ctrl = world::CameraController::create(camera, lookAt, ellipsoid);
    ctrl->setChaseOffset(40.0, 14.0, 180.0);
    ctrl->setMode(world::CameraController::Mode::Chase);

    sim::VehicleState aircraft = sampleAirborneState(37.62, -122.38, 8000.0, 260.0);
    // Rotate aircraft heading 90 deg east so world ENU azimuth differs strongly from body azimuth (180 deg).
    const vsg::dvec3 pos(aircraft.positionEcef[0], aircraft.positionEcef[1], aircraft.positionEcef[2]);
    const vsg::dvec3 up = vsg::normalize(pos);
    const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
    const vsg::dvec3 north = vsg::normalize(vsg::cross(up, east));
    const vsg::dvec3 down = -up;
    // Eastbound: body X = east, body Y = -north, body Z = down.
    aircraft.rotationBodyToEcef[0] = east.x;   aircraft.rotationBodyToEcef[1] = -north.x; aircraft.rotationBodyToEcef[2] = down.x;
    aircraft.rotationBodyToEcef[3] = east.y;   aircraft.rotationBodyToEcef[4] = -north.y; aircraft.rotationBodyToEcef[5] = down.y;
    aircraft.rotationBodyToEcef[6] = east.z;   aircraft.rotationBodyToEcef[7] = -north.z; aircraft.rotationBodyToEcef[8] = down.z;

    ctrl->update(&aircraft, 0.016);
    CHECK(ctrl->azimuthDeg() == Catch::Approx(180.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));
    CHECK(ctrl->distance() == Catch::Approx(40.0).margin(1e-3));

    // Switch live aircraft -> launched missile with smooth velocity-carried transition: view must end in identical reset view!
    sim::VehicleState missile = aircraft;
    missile.positionEcef[0] += east.x * 5.0;
    missile.positionEcef[1] += east.y * 5.0;
    missile.positionEcef[2] += east.z * 5.0;
    ctrl->beginVehicleTransition(0.55, east * 260.0);
    for (int f = 0; f < 45; ++f) {
        missile.positionEcef[0] += east.x * 12.0;
        missile.positionEcef[1] += east.y * 12.0;
        missile.positionEcef[2] += east.z * 12.0;
        ctrl->update(&missile, 0.016);
    }
    CHECK(ctrl->azimuthDeg() == Catch::Approx(180.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));
    CHECK(ctrl->distance() == Catch::Approx(40.0).margin(1e-3));

    // With alignWithNose ON: death detach freezes in world ENU, then next live vehicle restores exact body view!
    ctrl->setAlignWithNose(true);
    for (int f = 0; f < 30; ++f) ctrl->update(&missile, 0.016);
    CHECK(ctrl->azimuthDeg() == Catch::Approx(180.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));
    ctrl->update(nullptr, 0.016); // genuine death detach
    ctrl->update(&aircraft, 0.016); // next round attaches
    CHECK(ctrl->azimuthDeg() == Catch::Approx(180.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));
    CHECK(ctrl->distance() == Catch::Approx(40.0).margin(1e-3));

    // resetView() while detached must clear foldedHeadingOnDetach and restore defaultElevation (14 deg) on re-attach!
    ctrl->setAlignWithNose(false);
    ctrl->update(&aircraft, 0.016);
    ctrl->update(nullptr, 0.016);
    ctrl->resetView();
    CHECK(ctrl->elevationDeg() == Catch::Approx(45.0).margin(0.05));
    ctrl->update(&aircraft, 0.016);
    CHECK(ctrl->azimuthDeg() == Catch::Approx(180.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));

    // Initial oblique startup angles must NOT poison resetView(); reset always returns straight behind tail (180 deg, 14 deg)!
    ctrl->setInitialAngles(18.0, 142.0);
    CHECK(ctrl->azimuthDeg() == Catch::Approx(142.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(18.0).margin(1e-3));
    ctrl->resetView();
    CHECK(ctrl->azimuthDeg() == Catch::Approx(180.0).margin(1e-3));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));

    // In Orbit mode (world-north reference) following an eastbound aircraft (heading = +90 deg), resetView()
    // still places the camera straight behind the tail (-90 deg = due west of the aircraft).
    ctrl->setMode(world::CameraController::Mode::Orbit);
    ctrl->setAlignWithNose(false);
    ctrl->update(&aircraft, 0.016);
    ctrl->resetView();
    CHECK(ctrl->azimuthDeg() == Catch::Approx(-90.0).margin(1e-2));
    CHECK(ctrl->elevationDeg() == Catch::Approx(14.0).margin(1e-3));
}

TEST_CASE("DebrisInterpolatorV1 interpolates 30 Hz live debris smoothly at 160 Hz with bounce safety", "[render][debris]") {
    ipc::DebrisInterpolatorV1 interp;
    constexpr double kDt = 1.0 / 30.0;
    constexpr double kV0 = 250.0;
    constexpr double kA = -9.81;

    for (int step = 0; step < 6; ++step) {
        const double t = 10.0 + step * kDt;
        const double dt = t - 10.0;
        ipc::DebrisFrameV1 f;
        f.simTime = t;
        ipc::DebrisBodyWireV1 b{};
        b.id = 7;
        b.ownerVehicleId = 42;
        b.positionEcef[0] = 6378137.0 + kV0 * dt;
        b.positionEcef[1] = 100.0 + 0.5 * kA * dt * dt;
        b.positionEcef[2] = 5000.0;
        b.velocityEcef[0] = kV0;
        b.velocityEcef[1] = kA * dt;
        b.velocityEcef[2] = 0.0;
        const float halfAngle = static_cast<float>(dt * 2.0);
        b.quatBodyToEcef[0] = 0.0f;
        b.quatBodyToEcef[1] = 0.0f;
        b.quatBodyToEcef[2] = std::sin(halfAngle);
        b.quatBodyToEcef[3] = std::cos(halfAngle);
        b.ageS = static_cast<float>(dt);
        b.maxAgeS = 10.0f;
        f.bodies.push_back(b);
        interp.push(std::move(f));
    }

    // Sample at 160 Hz across all 5 intervals + a small 12 ms lead past newest frame: strictly monotonic & accurate!
    double prevX = -1e30;
    ipc::DebrisFrameV1 out;
    for (int k = 0; k <= 28; ++k) {
        const double t = 10.0 + k * (1.0 / 160.0);
        REQUIRE(interp.atTime(t, out, true));
        REQUIRE(out.bodies.size() == 1u);
        const auto& b = out.bodies[0];
        const double dt = t - 10.0;
        const double expectedX = 6378137.0 + kV0 * dt;
        const double expectedY = 100.0 + 0.5 * kA * dt * dt;
        CHECK(b.positionEcef[0] > prevX); // strictly monotonic: zero 30 Hz stall or backwards jump!
        CHECK(b.positionEcef[0] == Catch::Approx(expectedX).margin(0.05));
        CHECK(b.positionEcef[1] == Catch::Approx(expectedY).margin(0.02));
        const float qLen = std::sqrt(b.quatBodyToEcef[0] * b.quatBodyToEcef[0] + b.quatBodyToEcef[1] * b.quatBodyToEcef[1] +
                                     b.quatBodyToEcef[2] * b.quatBodyToEcef[2] + b.quatBodyToEcef[3] * b.quatBodyToEcef[3]);
        CHECK(qLen == Catch::Approx(1.0f).margin(1e-4f));
        prevX = b.positionEcef[0];
    }

    // Sharp ground-bounce discontinuity must fall back to linear position without subterranean overshoot!
    ipc::DebrisInterpolatorV1 bounce;
    ipc::DebrisFrameV1 f0, f1;
    f0.simTime = 1.0;
    f1.simTime = 1.1;
    ipc::DebrisBodyWireV1 b0{}, b1{};
    b0.id = b1.id = 9;
    b0.positionEcef[2] = 2.0;  b0.velocityEcef[2] = -60.0;
    b1.positionEcef[2] = 1.5;  b1.velocityEcef[2] = +40.0;
    b0.quatBodyToEcef[3] = b1.quatBodyToEcef[3] = 1.0f;
    f0.bodies.push_back(b0);
    f1.bodies.push_back(b1);
    bounce.push(f0);
    bounce.push(f1);
    REQUIRE(bounce.atTime(1.05, out, true));
    REQUIRE(out.bodies.size() == 1u);
    CHECK(out.bodies[0].positionEcef[2] == Catch::Approx(1.75).margin(1e-6));
}

TEST_CASE("Interpolator snaps across multi-km slot-reuse or replay-loop teleports without ghost chords",
          "[vis-m14][render][camera]") {
    world::Interpolator interp(2);
    sim::SnapshotBatch b0, b1;
    b0.simTime = 3.50;
    b0.states.resize(2);
    b1.simTime = 3.52;
    b1.states.resize(2);

    // Slot 0: smooth continuous motion
    b0.states[0].simTime = 3.50;
    b0.states[0].positionEcef[0] = 6380000.0;
    b0.states[0].airspeedTrueMs = 265.0;
    b1.states[0].simTime = 3.52;
    b1.states[0].positionEcef[0] = 6380005.3;
    b1.states[0].airspeedTrueMs = 265.0;

    // Slot 1: simulates stale end-of-loop state 4.5 km away jumping to fresh launch point
    b0.states[1].simTime = 9.98;
    b0.states[1].positionEcef[0] = 6384500.0;
    b0.states[1].airspeedTrueMs = 950.0;
    b1.states[1].simTime = 3.52;
    b1.states[1].positionEcef[0] = 6380000.0;
    b1.states[1].airspeedTrueMs = 265.0;

    interp.push(b0);
    interp.push(b1);
    REQUIRE(interp.updateAt(3.51));
    CHECK(interp.states()[0].positionEcef[0] == Catch::Approx(6380002.65).margin(0.05));
    // Slot 1 must snap cleanly to b1 (never interpolate halfway across a 4.5 km teleport!)
    CHECK(interp.states()[1].positionEcef[0] == Catch::Approx(6380000.0).margin(1e-6));
}


TEST_CASE("B-61 NVIDIA Flow zero-copy Vulkan external-memory interop exports double-buffered handles with 0 B PCIe readback",
          "[vis-m14][gpu][b61]") {
    world::FlowSolver::Settings cfg;
    cfg.cellM = 0.5;
    cfg.stepsPerSecond = 60.0;
    cfg.enableInterop = true;

    world::FlowSolver solver;
    if (!solver.start(cfg)) {
        SUCCEED("NVIDIA Flow DLLs or Vulkan GPU unavailable in this test environment; skipping live B-61 GPU interop check");
        return;
    }

    const auto& info = solver.interopInfo();
    REQUIRE(info.enabled);
    CHECK(info.win32Handles[0] != 0u);
    CHECK(info.win32Handles[1] != 0u);
    CHECK(info.win32Handles[0] != info.win32Handles[1]);
    CHECK(info.bufferBytes > 0u);
    CHECK(info.blockDim[0] == 16u);
    CHECK(info.blockDim[1] == 8u);
    CHECK(info.blockDim[2] == 8u);
    CHECK(info.blockStride[0] == 18u);
    CHECK(info.blockStride[1] == 10u);
    CHECK(info.blockStride[2] == 10u);
    CHECK(info.blocksPerDim[0] * info.blockStride[0] == info.dim[0]);
    CHECK(info.blocksPerDim[1] * info.blockStride[1] == info.dim[1]);
    CHECK(info.blocksPerDim[2] * info.blockStride[2] == info.dim[2]);

    world::FlowSolver::Sphere sph;
    sph.at[0] = 2.0; sph.at[1] = 1.0; sph.at[2] = 3.0;
    sph.radius = 2.5;
    sph.temperature = 0.9;
    sph.smoke = 0.8;
    sph.temperatureRate = 60.0;
    sph.smokeRate = 60.0;
    sph.luid = 42u;

    solver.step(1.0 / 60.0, {}, /*clear=*/true, /*wait=*/true, nullptr, /*exportFields=*/true);
    solver.step(1.0 / 60.0, {sph}, /*clear=*/false, /*wait=*/true, nullptr, /*exportFields=*/true);
    const auto f1 = solver.interopFrame();
    CHECK(f1.frame > 0u);
    CHECK(f1.slot == 0u);
    CHECK_FALSE(f1.blocks.empty());
    CHECK(solver.fields().bytes == 0u); // Zero CPU PCIe readback!

    solver.step(1.0 / 60.0, {sph}, /*clear=*/false, /*wait=*/true, nullptr, /*exportFields=*/true);
    const auto f2 = solver.interopFrame();
    CHECK(f2.frame > f1.frame);
    CHECK(f2.slot == 1u); // Double-buffer ping-pong!
    CHECK_FALSE(f2.blocks.empty());
    CHECK(solver.fields().bytes == 0u);
}

TEST_CASE("VIS-M14 Aerial refueling TacticalRefuelWireV1 SHM/.tact round-trip and always-on 3D Boom/Drogue geometry",
          "[vis-m14][render][refuel]") {
    static_assert(sizeof(ipc::TacticalOverlayHeaderV1) == 64u);
    static_assert(sizeof(ipc::TacticalOverlaySlotV1) == 64u);
    static_assert(sizeof(ipc::TacticalRefuelWireV1) == 96u);

    const sim::VehicleState tankerSt = sampleAirborneState(37.62, -122.38, 7600.0, 225.0);
    const vsg::dvec3 tankerPos(tankerSt.positionEcef[0], tankerSt.positionEcef[1], tankerSt.positionEcef[2]);
    const vsg::dvec3 north(tankerSt.rotationBodyToEcef[0], tankerSt.rotationBodyToEcef[3], tankerSt.rotationBodyToEcef[6]);
    const vsg::dvec3 east(tankerSt.rotationBodyToEcef[1], tankerSt.rotationBodyToEcef[4], tankerSt.rotationBodyToEcef[7]);
    const vsg::dvec3 down(tankerSt.rotationBodyToEcef[2], tankerSt.rotationBodyToEcef[5], tankerSt.rotationBodyToEcef[8]);

    // Build Flying Boom (Contact) and Hose & Drogue (Ready) wire records.
    ipc::TacticalRefuelWireV1 boom{};
    boom.tankerVehicleId = 10u;
    boom.receiverVehicleId = 11u;
    boom.tankerSlot = 0u;
    boom.receiverSlot = 1u;
    boom.method = ipc::kTactRefuelMethodBoom;
    boom.state = ipc::kTactRefuelStateContact;
    boom.flags = 0u;
    const vsg::dvec3 boomPivot = tankerPos - north * 18.5 + down * 1.6;
    const vsg::dvec3 boomTip = boomPivot - north * 11.2 + down * 6.0;
    boom.pivotEcef[0] = boomPivot.x; boom.pivotEcef[1] = boomPivot.y; boom.pivotEcef[2] = boomPivot.z;
    boom.tipEcef[0] = boomTip.x;     boom.tipEcef[1] = boomTip.y;     boom.tipEcef[2] = boomTip.z;
    boom.boomLengthM = 12.7f;
    boom.transferRateKgS = 50.0f;
    boom.deployProgress01 = 1.0f;
    REQUIRE(ipc::validTacticalRefuelV1(boom));

    ipc::TacticalRefuelWireV1 drogue{};
    drogue.tankerVehicleId = 20u;
    drogue.receiverVehicleId = 0u;
    drogue.tankerSlot = 2u;
    drogue.receiverSlot = 0u;
    drogue.method = ipc::kTactRefuelMethodDrogue;
    drogue.state = ipc::kTactRefuelStateReady;
    const vsg::dvec3 droguePivot = tankerPos + east * 300.0 - north * 21.0 + down * 1.8;
    const vsg::dvec3 drogueTip = droguePivot - north * 15.2 + down * 3.2;
    drogue.pivotEcef[0] = droguePivot.x; drogue.pivotEcef[1] = droguePivot.y; drogue.pivotEcef[2] = droguePivot.z;
    drogue.tipEcef[0] = drogueTip.x;     drogue.tipEcef[1] = drogueTip.y;     drogue.tipEcef[2] = drogueTip.z;
    drogue.boomLengthM = 15.5f;
    drogue.transferRateKgS = 0.0f;
    drogue.deployProgress01 = 1.0f;
    REQUIRE(ipc::validTacticalRefuelV1(drogue));

    ipc::TacticalOverlayFrameV1 frame{};
    frame.simTime = 12.5;
    frame.refuels = {boom, drogue};
    CHECK_FALSE(frame.empty());

    // 1. SHM publish / read round-trip.
    const std::string shmWorld = "test-vis-m14-refuel-shm";
    ipc::TacticalOverlaySegmentV1 pub;
    REQUIRE(pub.create(shmWorld, 99123u, 1u));
    REQUIRE(pub.publish(7u, frame));
    ipc::TacticalOverlaySegmentV1 reader;
    REQUIRE(reader.open(shmWorld, 99123u, 1u));
    ipc::TacticalOverlayFrameV1 shmOut{};
    REQUIRE(reader.read(7u, shmOut));
    REQUIRE(shmOut.refuels.size() == 2u);
    CHECK(shmOut.refuels[0].method == ipc::kTactRefuelMethodBoom);
    CHECK(shmOut.refuels[0].state == ipc::kTactRefuelStateContact);
    CHECK(shmOut.refuels[0].transferRateKgS == Catch::Approx(50.0f));
    CHECK(shmOut.refuels[1].method == ipc::kTactRefuelMethodDrogue);
    CHECK(shmOut.refuels[1].state == ipc::kTactRefuelStateReady);
    CHECK(shmOut.refuels[1].tipEcef[0] == Catch::Approx(drogue.tipEcef[0]).margin(1e-6));
    reader.close();
    pub.close();

    // 2. .tact sidecar recorder / replay round-trip.
    namespace fs = std::filesystem;
    const fs::path tactPath = fs::temp_directory_path() / "fsim_vis_m14_refuel_test.tact";
    std::error_code ec;
    fs::remove(tactPath, ec);
    {
        ipc::TacticalOverlayRecorderV1 rec;
        REQUIRE(rec.open(tactPath));
        REQUIRE(rec.write(frame));
        rec.close();
    }
    {
        ipc::TacticalOverlayReplayV1 replay;
        REQUIRE(replay.load(tactPath));
        REQUIRE(replay.frameCount() == 1u);
        ipc::TacticalOverlayFrameV1 repOut{};
        REQUIRE(replay.atTime(12.5, repOut));
        REQUIRE(repOut.refuels.size() == 2u);
        CHECK(repOut.refuels[0].tankerVehicleId == 10u);
        CHECK(repOut.refuels[0].receiverVehicleId == 11u);
        CHECK(repOut.refuels[0].transferRateKgS == Catch::Approx(50.0f));
        CHECK(repOut.refuels[1].method == ipc::kTactRefuelMethodDrogue);
    }
    fs::remove(tactPath, ec);

    // 3. TacticalVolumes CPU geometry test: even with overlayMask == 0 (--overlays none) and selectedSlot == -1,
    //    active Flying Boom & Hose/Drogue links MUST generate crisp 3-D vertices!
    world::TacticalVolumes vols({}, {});
    REQUIRE(vols.initCpuOnlyForTest());
    const vsg::dvec3 camEye = tankerPos - north * 50.0 - down * 15.0;
    const vsg::dvec3 camFwd = vsg::normalize(tankerPos - camEye);
    const vsg::dmat4 proj = vsg::perspective(45.0 * 3.14159265358979323846 / 180.0, 16.0 / 9.0, 1.0, 1e6);
    std::vector<sim::VehicleState> states{tankerSt};
    std::vector<unsigned char> alive{1u};
    std::vector<world::TacticalVolumes::Side> sides{world::TacticalVolumes::Side::Blue};

    vols.update(/*overlayMask=*/0u, &frame, states, alive, sides, /*selectedSlot=*/-1,
                proj, camEye, 1920u, 1080u, 1.0f, 12.5, 12.5, -down, 1500.0, camFwd);
    const std::size_t boomAndDrogueVerts = vols.lastVertexCount();
    CHECK(boomAndDrogueVerts >= 300u);

    // Stowed links produce zero vertices when overlays are off.
    ipc::TacticalOverlayFrameV1 stowedFrame{};
    stowedFrame.simTime = 13.0;
    ipc::TacticalRefuelWireV1 stowed = boom;
    stowed.state = ipc::kTactRefuelStateStowed;
    stowedFrame.refuels.push_back(stowed);
    vols.update(/*overlayMask=*/0u, &stowedFrame, states, alive, sides, /*selectedSlot=*/-1,
                proj, camEye, 1920u, 1080u, 1.0f, 13.0, 13.0, -down, 1500.0, camFwd);
    CHECK(vols.lastVertexCount() == 0u);

    // Breakaway boom also renders (warning flash state).
    ipc::TacticalOverlayFrameV1 breakawayFrame{};
    breakawayFrame.simTime = 13.5;
    ipc::TacticalRefuelWireV1 brk = boom;
    brk.state = ipc::kTactRefuelStateBreakaway;
    brk.transferRateKgS = 0.0f;
    brk.flags = ipc::kTactRefuelFlagHasExt | ipc::kTactRefuelFlagRimStrike;
    brk.mode2VertOrElev = 32;  // +8.0 deg ruddervator elevator deflection
    brk.mode2LatOrRud = -24;   // -6.0 deg ruddervator rudder deflection
    brk.basketPitchOrPdl = static_cast<std::int8_t>((2 + 1) | ((2 - 1) << 4)); // PDL: DN+1, AFT-1
    brk.maxLengthDm = 143u;    // 14.3 m native KC-135R max length
    brk.totalTransferredHalfKg = 1125u; // 562.5 kg native transferred total
    REQUIRE(ipc::validTacticalRefuelV1(brk));
    breakawayFrame.refuels.push_back(brk);
    vols.update(/*overlayMask=*/0u, &breakawayFrame, states, alive, sides, /*selectedSlot=*/-1,
                proj, camEye, 1920u, 1080u, 1.0f, 13.5, 13.5, -down, 1500.0, camFwd);
    CHECK(vols.lastVertexCount() >= 150u);

    // 4. Pure-visualization probe check: ZERO fake distance pop-out!
    //    When receiver probe is stowed (refuelProbePos255 == 0), TacticalVolumes draws ZERO probe vertices;
    //    when simulation commands probe extended (refuelProbePos255 == 255), probe geometry renders directly from IPC!
    ipc::TacticalOverlayFrameV1 probeFrame{};
    probeFrame.simTime = 14.0;
    ipc::TacticalPropulsionExtWireV1 recProp{};
    recProp.slot = 0u;
    recProp.vehicleId = 42u;
    recProp.engineCount = 2u;
    recProp.refuelProbePos255 = 0u;
    REQUIRE(ipc::validTacticalPropulsionExtV1(recProp));
    probeFrame.propulsion.push_back(recProp);
    vols.setVehicleTypes({"jsbsim:fa18c"});
    vols.update(/*overlayMask=*/0u, &probeFrame, states, alive, sides, /*selectedSlot=*/-1,
                proj, camEye, 1920u, 1080u, 1.0f, 14.0, 14.0, -down, 1500.0, camFwd);
    CHECK(vols.lastVertexCount() == 0u);

    probeFrame.propulsion[0].refuelProbePos255 = 255u;
    vols.update(/*overlayMask=*/0u, &probeFrame, states, alive, sides, /*selectedSlot=*/-1,
                proj, camEye, 1920u, 1080u, 1.0f, 14.1, 14.1, -down, 1500.0, camFwd);
    CHECK(vols.lastVertexCount() >= 80u);
}
