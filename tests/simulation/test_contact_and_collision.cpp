// Physically grounded takeoff/landing wheel friction smoke/spray/dust, moving-deck
// contact hook (DeckContactProvider), graded scrape & hard-landing mechanics (Req #2),
// and continuous swept aircraft-to-aircraft mid-air physical collision (Req #3).

#include "contracts/world_stream/CombatVfxLayoutV1.h"
#include "contracts/world_stream/DebrisLayoutV1.h"
#include "foundation/core/Units.h"
#include "simulation/mission_systems/damage/Debris.h"
#include "simulation/mission_systems/damage/Impact.h"
#include "simulation/runtime/world/World.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

using namespace fsim;
namespace dmg = fsim::ms::damage;

namespace {

session::WorldOptions makeWorldOptions(const char* name, std::uint64_t seed = 107, int frameSkip = 2) {
    session::WorldOptions o;
    o.name = name;
    o.jsbsimRoot = FSIM_TEST_JSBSIM_ROOT;
    o.dt = 1.0 / 100.0;
    o.frameSkip = frameSkip;
    o.seed = seed;
    o.terrain = false;
    // Pin synthetic 0 m MSL flat ground so sea-level contact/deck fixtures at (34.905, -117.884)
    // do not inherit KEDW's 700.56 m RunwayCatalog elevation from RunwayAwareFlatGround.
    o.ground = std::make_shared<sim::FlatGround>(0.0);
    o.publish = false;
    return o;
}

session::VehicleSpec makeF16Spec(const std::string& name, double latDeg, double lonDeg, double altMslM,
                                 double headingDeg, double speedMs, bool onGround = false,
                                 double pitchDeg = 0.0, double rollDeg = 0.0) {
    session::VehicleSpec spec;
    spec.name = name;
    spec.type = "jsbsim:f16c";
    spec.aircraftDir = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR);
    spec.initial.latitudeDeg = latDeg;
    spec.initial.longitudeDeg = lonDeg;
    spec.initial.altitudeMslM = altMslM;
    spec.initial.headingDeg = headingDeg;
    spec.initial.pitchDeg = pitchDeg;
    spec.initial.rollDeg = rollDeg;
    spec.initial.airspeedTrueMs = speedMs;
    spec.initial.onGround = onGround;
    spec.initial.enginesRunning = true;
    spec.initial.fuelFraction = 0.55;
    return spec;
}

void applyControls(session::World& w, std::uint32_t id, double throttle, double gearDown = 1.0, double brake = 0.0) {
    control::ActuatorCommand cmd;
    cmd.throttle = throttle;
    cmd.gearDown = gearDown;
    cmd.brakeLeft = brake;
    cmd.brakeRight = brake;
    w.command(id, cmd);
}

void forceGearExtended(session::World& w, std::uint32_t id) {
    if (auto* m = w.model(id)) {
        if (auto p = m->property("gear/gear-cmd-norm"); p.valid()) p.set(1.0);
        if (auto p = m->property("gear/gear-pos-norm"); p.valid()) p.set(1.0);
    }
    applyControls(w, id, 0.25, 1.0, 0.0);
}

double vecLen(const double v[3]) noexcept { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

bool hasDebrisArchetype(const session::DebrisField& field, ipc::DebrisArchetypeV1 arch) noexcept {
    for (const auto& b : field.slots()) {
        if (b.alive && b.archetype == arch) return true;
    }
    return false;
}

/// Synthetic moving 6-DOF carrier flight deck provider for verifying the DeckContactProvider seam.
class FlatMovingDeckProvider final : public session::DeckContactProvider {
public:
    double deckHeightMslM = 20.0;
    double northVelMs = 15.0;
    double frictionScale = 1.08;
    bool wet = false;
    std::uint32_t carrierId = 77;

    bool sampleDeckContact(const double pointEcefM[3], double /*simTimeS*/,
                           session::DeckContactSample& out) const noexcept override {
        double lat = 0.0, lon = 0.0, h = 0.0;
        dmg::geodetic({pointEcefM[0], pointEcefM[1], pointEcefM[2]}, lat, lon, h);
        const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
        const dmg::V3 up{cl * co, cl * so, sl};
        const dmg::V3 north{-sl * co, -sl * so, cl};
        out.onDeck = true;
        out.deckHeightMslM = deckHeightMslM;
        out.signedClearanceM = h - deckHeightMslM;
        out.deckNormalEcef[0] = up.x;
        out.deckNormalEcef[1] = up.y;
        out.deckNormalEcef[2] = up.z;
        out.deckVelocityEcef[0] = north.x * northVelMs;
        out.deckVelocityEcef[1] = north.y * northVelMs;
        out.deckVelocityEcef[2] = north.z * northVelMs;
        out.frictionScale = frictionScale;
        out.wet = wet;
        out.carrierId = carrierId;
        return true;
    }
};

} // namespace

TEST_CASE("Contact/collision wire contracts, graded ground classifier, and 3-D rigid collision math",
          "[contact_collision]") {
    // 1. Frozen CombatVfxLayoutV1 wire size & additive event kinds.
    static_assert(sizeof(ipc::CombatVfxEventWireV1) == 80 && alignof(ipc::CombatVfxEventWireV1) == 8);
    ipc::CombatVfxEventWireV1 ev{};
    ev.serial = 1;
    ev.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::TireFrictionPlume);
    ev.flags = static_cast<std::uint8_t>(ipc::TirePlumeKindV1::DryRubberSmoke);
    ev.dirEcef[2] = 1.0f;
    ev.magnitude = 185000.0f;
    ev.param = 540.0f;
    CHECK(ipc::validCombatVfxEventV1(ev));

    ev.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
    ev.flags = ipc::kScrapeFlagMidairCollision;
    ev.magnitude = 9.5e6f;
    ev.param = 180.0f;
    CHECK(ipc::validCombatVfxEventV1(ev));

    // 2. Graded ground-contact classifier vs legacy exceedsGearOrBellyContact preservation.
    CHECK_FALSE(dmg::exceedsGearOrBellyContact(2.0, 0.0, 65.0));
    CHECK(dmg::exceedsGearOrBellyContact(7.2, 0.0, 50.0));
    CHECK(dmg::exceedsGearOrBellyContact(1.5, 0.08, 70.0));

    dmg::GradedContactInput normalTd;
    normalTd.gearContact = true;
    normalTd.gearExtended = true;
    normalTd.verticalSinkMs = 2.1;
    normalTd.tangentMs = 72.0;
    CHECK(dmg::classifyGroundContact(normalTd) == dmg::GroundContactGrade::NormalGearTouchdown);

    dmg::GradedContactInput tailScrape = normalTd;
    tailScrape.extremityDepthM = 0.12;
    tailScrape.extremityCrushM = 0.45;
    CHECK(dmg::classifyGroundContact(tailScrape) == dmg::GroundContactGrade::ExtremityScrape);

    dmg::GradedContactInput hardGear = normalTd;
    hardGear.verticalSinkMs = 6.2;
    hardGear.gearDesignSinkMs = 4.5;
    hardGear.gearCollapseSinkMs = 9.5;
    CHECK(dmg::classifyGroundContact(hardGear) == dmg::GroundContactGrade::GearOverloadDamage);

    dmg::GradedContactInput catDive = normalTd;
    catDive.verticalSinkMs = 14.0;
    CHECK(dmg::classifyGroundContact(catDive) == dmg::GroundContactGrade::CatastrophicImpact);

    dmg::GradedContactInput bellySlam;
    bellySlam.gearContact = false;
    bellySlam.gearExtended = false;
    bellySlam.bellyDepthM = 0.09;
    bellySlam.verticalSinkMs = 13.5;
    bellySlam.tangentMs = 154.0;
    CHECK(dmg::classifyGroundContact(bellySlam) == dmg::GroundContactGrade::CatastrophicImpact);

    // 3. 3-D rigid-body collision solver: exact momentum conservation & positive 6-DOF dissipation
    //    with off-diagonal symmetric inertia tensors.
    dmg::ContactBody a, b;
    a.massKg = 10000.0;
    b.massKg = 14000.0;
    const double iA[9] = {12800.0, 0.0, -1330.0, 0.0, 75600.0, 0.0, -1330.0, 0.0, 85500.0};
    const double iB[9] = {18000.0, 400.0, -900.0, 400.0, 92000.0, 0.0, -900.0, 0.0, 104000.0};
    std::copy_n(iA, 9, a.inertia);
    std::copy_n(iB, 9, b.inertia);
    a.velocity = {120.0, 10.0, 2.0};
    b.velocity = {-95.0, -15.0, -1.0};
    a.angularVelocity = {0.1, -0.05, 0.02};
    b.angularVelocity = {-0.08, 0.03, -0.04};
    a.arm = {1.2, 4.1, 0.15};
    b.arm = {-0.8, -3.9, -0.2};

    const dmg::V3 normal{-1.0, 0.15, 0.05}; // points from B toward A (opposing A's +X motion)
    const auto out = dmg::solveRigidBodyCollision(a, b, normal, 0.12, 0.35);
    REQUIRE(out.valid);
    REQUIRE(out.approaching);
    CHECK(out.closingMs > 200.0);
    // Exact linear momentum conservation: J_A + J_B == 0.
    CHECK(dmg::length(out.impulseA + out.impulseB) < 1e-6);
    // Coulomb friction cone respected.
    CHECK(dmg::length(out.tangentImpulseA) <= 0.35 * dmg::length(out.normalImpulseA) + 1e-6);
    // Non-negative, physically substantial kinetic energy dissipation.
    CHECK(out.dissipatedJ > 1.0e6);
    // Separating bodies produce zero impulse.
    const auto sep = dmg::solveRigidBodyCollision(a, b, normal * (-1.0), 0.12, 0.35);
    REQUIRE(sep.valid);
    CHECK_FALSE(sep.approaching);
    CHECK(dmg::length(sep.impulseA) == 0.0);
}

TEST_CASE("Req #2: Touchdown wheel spin-up smoke spikes, decays naturally, and stays silent during slow taxi",
          "[contact_collision]") {
    // 1. Touchdown spin-up smoke test: F-16C descending gently onto dry paved runway at 76 m/s.
    {
        session::World w(makeWorldOptions("touchdown_smoke", 201));
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);
        auto spec = makeF16Spec("f16_td", 34.905, -117.884, 2.75, 90.0, 76.0, false, 4.5, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 76.0;
        spec.initial.velocityNedMs[2] = 1.9;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        bool touched = false;
        double peakPowerW = 0.0;
        double peakTempK = 0.0;
        double peakStepPowerW = 0.0;
        double finalStepPowerW = 0.0;
        double spinupMaxRimMs = 0.0;
        bool sawDrySmokeVfx = false;
        int smokeEventsLateRollout = 0;

        for (int step = 0; step < 90; ++step) { // 1.8 s at 50 Hz
            applyControls(w, id, 0.15, 1.0, 0.0);
            w.step(1);

            const auto* st = w.vehicleState(id);
            const auto* gc = w.groundContactState(id);
            REQUIRE(st != nullptr);
            REQUIRE(gc != nullptr);
            REQUIRE_FALSE(st->crashed);

            double stepPow = 0.0;
            for (int k = 0; k < gc->wheelCount; ++k) {
                const auto& wh = gc->wheels[static_cast<std::size_t>(k)];
                if (wh.inContact) touched = true;
                stepPow += wh.slipPowerW;
                peakPowerW = std::max(peakPowerW, wh.peakSlipPowerW);
                peakTempK = std::max(peakTempK, wh.peakTreadTempK);
                spinupMaxRimMs = std::max(spinupMaxRimMs, std::abs(wh.rimSpeedMs));
            }
            peakStepPowerW = std::max(peakStepPowerW, stepPow);
            finalStepPowerW = stepPow;

            const auto vfx = w.combatVfxFrame();
            for (const auto& ev : vfx.events) {
                if (ev.kind == static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::TireFrictionPlume) &&
                    ev.flags == static_cast<std::uint8_t>(ipc::TirePlumeKindV1::DryRubberSmoke)) {
                    sawDrySmokeVfx = true;
                    if (step >= 65) ++smokeEventsLateRollout; // > 1.3 s after start: spin-up already complete
                }
            }
        }

        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(touched);
        CHECK(peakPowerW > 40000.0);
        CHECK(peakTempK >= 470.0);
        CHECK(gc->drySmokeEvents > 0);
        CHECK(sawDrySmokeVfx);
        CHECK(spinupMaxRimMs > 40.0);
        // Spin-up slip power naturally drops once wheel rim speed catches up to runway speed,
        // and tire smoke MUST cease cleanly after spin-up (zero continuous rollout smoking).
        CHECK(finalStepPowerW < 0.35 * peakStepPowerW);
        CHECK(smokeEventsLateRollout == 0);
    }

    // 2. Slow taxi negative control: wheels start spun up at taxi speed -> ZERO smoke!
    {
        session::World w(makeWorldOptions("slow_taxi", 202));
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);
        auto spec = makeF16Spec("f16_taxi", 34.905, -117.884, 0.0, 90.0, 8.0, true, 0.0, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 8.0;
        spec.initial.velocityNedMs[2] = 0.0;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);

        for (int step = 0; step < 50; ++step) { // 1.0 s
            applyControls(w, id, 0.12, 1.0, 0.0);
            w.step(1);
        }
        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(gc->drySmokeEvents == 0);
        CHECK(gc->wetSprayEvents == 0);
        CHECK(gc->dustPlumeEvents == 0);
    }
}

TEST_CASE("Req #2: Heavy braking skid, wet water spray, unpaved dust, and moving DeckContactProvider",
          "[contact_collision]") {
    // 1. Heavy braking on dry paved runway -> sustained wheel slip + rubber smoke.
    {
        session::World w(makeWorldOptions("heavy_braking", 203));
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);
        auto spec = makeF16Spec("f16_brake", 34.905, -117.884, 0.0, 90.0, 58.0, true, 0.0, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 58.0;
        spec.initial.velocityNedMs[2] = 0.0;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);

        double maxSlipMs = 0.0;
        for (int step = 0; step < 45; ++step) { // 0.9 s full braking
            applyControls(w, id, 0.0, 1.0, 1.0);
            w.step(1);
            const auto* gc = w.groundContactState(id);
            REQUIRE(gc != nullptr);
            for (int k = 0; k < gc->wheelCount; ++k) {
                maxSlipMs = std::max(maxSlipMs, gc->wheels[static_cast<std::size_t>(k)].slipSpeedMs);
            }
        }
        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(maxSlipMs > 10.0);
        CHECK(gc->drySmokeEvents > 0);
    }

    // 2. Wet runway (precipitation = 0.8) -> WetWaterSpray plumes, dry rubber smoke quenched.
    {
        session::World w(makeWorldOptions("wet_spray", 204));
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);
        sim::EnvironmentState env = w.environment();
        env.precipitation = 0.8;
        ++env.revision;
        w.setEnvironment(env);

        auto spec = makeF16Spec("f16_wet", 34.905, -117.884, 0.0, 90.0, 62.0, true, 0.0, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 62.0;
        spec.initial.velocityNedMs[2] = 0.0;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);

        bool sawWetVfx = false;
        for (int step = 0; step < 30; ++step) {
            applyControls(w, id, 0.0, 1.0, 0.9);
            w.step(1);
            for (const auto& ev : w.combatVfxFrame().events) {
                if (ev.kind == static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::TireFrictionPlume) &&
                    ev.flags == static_cast<std::uint8_t>(ipc::TirePlumeKindV1::WetWaterSpray)) {
                    sawWetVfx = true;
                }
            }
        }
        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(gc->wetSprayEvents > 0);
        CHECK(sawWetVfx);
        CHECK(gc->drySmokeEvents == 0);
    }

    // 3. Unpaved soil surface -> UnpavedDust plumes.
    {
        session::World w(makeWorldOptions("unpaved_dust", 205));
        w.setGroundSurfaceV1(session::ContactSurfaceKind::UnpavedSoil);
        auto spec = makeF16Spec("f16_dust", 34.905, -117.884, 0.0, 90.0, 40.0, true, 0.0, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 40.0;
        spec.initial.velocityNedMs[2] = 0.0;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);

        for (int step = 0; step < 25; ++step) {
            applyControls(w, id, 0.0, 1.0, 0.0);
            w.step(1);
        }
        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(gc->dustPlumeEvents > 0);
    }

    // 4. Moving 6-DOF DeckContactProvider hook: deck steaming North at 15 m/s shifts relative wheel slip
    //    and triggers touchdown spin-up smoke on the elevated 20 m flight deck.
    {
        session::World w(makeWorldOptions("carrier_deck_hook", 206));
        auto deck = std::make_shared<FlatMovingDeckProvider>();
        deck->deckHeightMslM = 0.0;
        deck->northVelMs = 15.0;
        deck->carrierId = 77;
        w.setDeckContactProvider(deck);

        // Aircraft flying North at 70 m/s onto the moving flight deck (relative deck speed ~55 m/s).
        auto spec = makeF16Spec("f16_deck", 34.905, -117.884, 2.70, 0.0, 70.0, false, 4.5, 0.0);
        spec.initial.velocityNedMs[0] = 70.0;
        spec.initial.velocityNedMs[1] = 0.0;
        spec.initial.velocityNedMs[2] = 1.9;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        bool deckContacted = false;
        double observedRelLongMs = 0.0;
        for (int step = 0; step < 25; ++step) {
            applyControls(w, id, 0.0, 1.0, 0.0);
            w.step(1);
            const auto* gc = w.groundContactState(id);
            REQUIRE(gc != nullptr);
            if (gc->onDeck) {
                for (int k = 0; k < gc->wheelCount; ++k) {
                    const auto& wh = gc->wheels[static_cast<std::size_t>(k)];
                    if (wh.inContact) {
                        deckContacted = true;
                        observedRelLongMs = wh.groundSpeedLongMs;
                    }
                }
            }
        }
        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(gc->onDeck);
        CHECK(gc->carrierId == 77u);
        CHECK(gc->surface == session::ContactSurfaceKind::CarrierDeck);
        CHECK(deckContacted);
        // Relative wheel speed along moving deck must reflect deck motion (~55 m/s, well below 70 m/s inertial).
        CHECK(observedRelLongMs > 42.0);
        CHECK(observedRelLongMs < 62.0);
        CHECK(gc->drySmokeEvents > 0);
    }
}

TEST_CASE("Req #2: Tailstrike and wingtip scrape impart physical restoring torques, sparks, and abrasion without instant crash",
          "[contact_collision]") {
    // 1. Tailstrike during high nose-up rotation: nose-down pitch restoring impulse + sparks + abrasion + survives!
    {
        session::World w(makeWorldOptions("tailstrike_scrape", 207));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        // Over-rotated 15.5 deg pitch at 2.04 m MSL -> aft tail ventral fin dips ~0.12 m into pavement while CG stays clear.
        auto spec = makeF16Spec("f16_tail", 34.905, -117.884, 2.04, 90.0, 74.0, false, 15.5, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 74.0;
        spec.initial.velocityNedMs[2] = 0.4;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        double minPitchRateQ = 1e9;
        bool sawScrapeVfx = false;
        for (int step = 0; step < 12; ++step) { // 0.24 s
            applyControls(w, id, 0.6, 1.0, 0.0);
            w.step(1);

            const auto* st = w.vehicleState(id);
            REQUIRE(st != nullptr);
            REQUIRE_FALSE(st->crashed);
            minPitchRateQ = std::min(minPitchRateQ, st->angularRateBodyRadS[1]);

            for (const auto& ev : w.combatVfxFrame().events) {
                if (ev.kind == static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks) &&
                    (ev.flags & ipc::kScrapeFlagMidairCollision) == 0u) {
                    sawScrapeVfx = true;
                }
            }
        }

        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(gc->worstGrade == dmg::GroundContactGrade::ExtremityScrape);
        CHECK(minPitchRateQ < -0.05); // Restoring nose-down pitch impulse from aft upward normal + drag!
        CHECK(gc->scrapeSparkEvents > 0);
        CHECK(sawScrapeVfx);
        CHECK(hasDebrisArchetype(w.debrisField(), ipc::DebrisArchetypeV1::SparkEmber));
        CHECK(gc->totalAbrasionEnergyJ > 1000.0);
        CHECK(gc->totalAbrasionHoleM2 > 0.0);
        REQUIRE(w.damage(id) != nullptr);
    }

    // 2. Wingtip scrape during banked low flare: restoring roll + drag yaw + sparks + survives!
    {
        session::World w(makeWorldOptions("wingtip_scrape", 208));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        // 24 deg right bank at 1.75 m MSL -> right wingtip (y=+4.57 m) dips ~0.12 m below surface.
        auto spec = makeF16Spec("f16_wing", 34.905, -117.884, 1.75, 90.0, 68.0, false, 2.0, 24.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 68.0;
        spec.initial.velocityNedMs[2] = 0.3;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        double minRollRateP = 1e9;
        double maxYawRateR = -1e9;
        for (int step = 0; step < 12; ++step) {
            applyControls(w, id, 0.4, 1.0, 0.0);
            w.step(1);

            const auto* st = w.vehicleState(id);
            REQUIRE(st != nullptr);
            REQUIRE_FALSE(st->crashed);
            minRollRateP = std::min(minRollRateP, st->angularRateBodyRadS[0]);
            maxYawRateR = std::max(maxYawRateR, st->angularRateBodyRadS[2]);
        }

        const auto* gc = w.groundContactState(id);
        REQUIRE(gc != nullptr);
        CHECK(gc->worstGrade == dmg::GroundContactGrade::ExtremityScrape);
        CHECK(minRollRateP < -0.05); // Upward normal on right wingtip restores bank (rolls left, p < 0)
        CHECK(maxYawRateR > 0.01);   // Aft Coulomb drag on right wingtip yaws nose right (r > 0)
        CHECK(gc->scrapeSparkEvents > 0);
        CHECK(gc->totalAbrasionEnergyJ > 1000.0);
    }

    // 3. Graded hard landing: overload (6.4 m/s sink -> tire burst, survives) vs catastrophic dive (15 m/s -> crashes).
    {
        session::World w(makeWorldOptions("hard_landing_overload", 209));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        auto spec = makeF16Spec("f16_hard", 34.905, -117.884, 3.0, 90.0, 72.0, false, 2.5, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 72.0;
        spec.initial.velocityNedMs[2] = 6.3; // Between design (4.5) and collapse (9.5)
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        for (int step = 0; step < 30; ++step) {
            applyControls(w, id, 0.05, 1.0, 0.0);
            w.step(1);
        }
        const auto* st = w.vehicleState(id);
        const auto* gc = w.groundContactState(id);
        REQUIRE(st != nullptr);
        REQUIRE(gc != nullptr);
        CHECK_FALSE(st->crashed);
        CHECK(gc->anyTireBurst);
        CHECK(gc->gearOverloadEvents > 0);
        CHECK(gc->scrapeSparkEvents > 0);
    }

    {
        session::World w(makeWorldOptions("catastrophic_dive", 210));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        auto spec = makeF16Spec("f16_dive", 34.905, -117.884, 6.0, 90.0, 95.0, false, -22.0, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 88.0;
        spec.initial.velocityNedMs[2] = 32.0;
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        bool crashed = false;
        for (int step = 0; step < 30; ++step) {
            w.step(1);
            if (const auto* st = w.vehicleState(id); !st || st->crashed) {
                crashed = true;
                break;
            }
        }
        CHECK(crashed);
        CHECK(w.debrisField().activeCount() > 0);
    }
}

TEST_CASE("Req #3: Mid-air glancing wingtip clip shears wingtip and imparts roll without vanishing",
          "[contact_collision]") {
    session::World w(makeWorldOptions("midair_wingtip", 301));
    w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

    // Two F-16Cs at 3000 m flying opposite headings (North vs South) at 110 m/s each (220 m/s closing).
    // F-16C wingtip half-span is ~4.57 m -> 8.2 m East-West separation overlaps right/left wingtips by ~0.94 m
    // while keeping both fuselages separated by > 6 m!
    constexpr double kBaseLat = 35.0;
    constexpr double kBaseLon = -118.0;
    const double dLatPerM = 1.0 / 111320.0;
    const double dLonPerM = 1.0 / (111320.0 * std::cos(units::degreesToRadians(kBaseLat)));

    auto specA = makeF16Spec("viper_1", kBaseLat - 18.0 * dLatPerM, kBaseLon, 3000.0, 0.0, 110.0, false, 0.0, 0.0);
    auto specB = makeF16Spec("viper_2", kBaseLat + 18.0 * dLatPerM, kBaseLon + 8.2 * dLonPerM, 3000.0, 180.0, 110.0, false, 0.0, 0.0);
    const auto idA = w.createVehicle(specA);
    const auto idB = w.createVehicle(specB);
    REQUIRE(idA != 0);
    REQUIRE(idB != 0);

    double maxRateA = 0.0, maxRateB = 0.0;
    for (int step = 0; step < 25; ++step) { // 0.5 s
        w.step(1);
        if (const auto* sa = w.vehicleState(idA)) {
            maxRateA = std::max(maxRateA, vecLen(sa->angularRateBodyRadS));
        }
        if (const auto* sb = w.vehicleState(idB)) {
            maxRateB = std::max(maxRateB, vecLen(sb->angularRateBodyRadS));
        }
    }

    REQUIRE(w.midairCollisions().size() == 1);
    const auto& rec = w.midairCollisions().front();
    CHECK(rec.closingSpeedMs > 150.0);
    CHECK((rec.sectionA == "left wing" || rec.sectionA == "right wing"));
    CHECK((rec.sectionB == "left wing" || rec.sectionB == "right wing"));
    CHECK(rec.sectionShearedA);
    CHECK(rec.sectionShearedB);
    CHECK_FALSE(rec.catastrophicA);
    CHECK_FALSE(rec.catastrophicB);

    // Equal and opposite rigid-body parent impulse conservation.
    const double netImp[3] = {rec.impulseA[0] + rec.impulseB[0],
                              rec.impulseA[1] + rec.impulseB[1],
                              rec.impulseA[2] + rec.impulseB[2]};
    CHECK(vecLen(netImp) < 1e-4);
    CHECK(vecLen(rec.impulseA) > 1000.0);

    // Both jets survive without vanishing or teleporting, and acquire significant roll/yaw rate.
    REQUIRE(w.alive(idA));
    REQUIRE(w.alive(idB));
    CHECK(maxRateA > 0.20);
    CHECK(maxRateB > 0.20);
    CHECK(hasDebrisArchetype(w.debrisField(), ipc::DebrisArchetypeV1::WingFragment));
    CHECK(hasDebrisArchetype(w.debrisField(), ipc::DebrisArchetypeV1::SparkEmber));
}

TEST_CASE("Req #3: High-speed 700 m/s head-on fuselage collision prevents tunneling, triggers breakup/fire, and logs telemetry",
          "[contact_collision]") {
    // Use frameSkip = 4 (dtStep = 0.04 s -> 28 m relative closure per step > 15 m fuselage length!)
    // to prove continuous swept broadphase/narrowphase prevents tunneling at 700 m/s!
    auto opts = makeWorldOptions("midair_700ms_headon", 302, 4);
    const auto tmpDir = std::filesystem::temp_directory_path();
    const auto recPath = tmpDir / "fsim_test_midair_700ms.fsrec";
    std::error_code ec;
    std::filesystem::remove(recPath, ec);
    opts.recordPath = recPath;

    {
        session::World w(opts);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        constexpr double kBaseLat = 35.0;
        constexpr double kBaseLon = -118.0;
        const double dLatPerM = 1.0 / 111320.0;

        auto specA = makeF16Spec("bandit_1", kBaseLat - 32.0 * dLatPerM, kBaseLon, 3500.0, 0.0, 350.0, false, 0.0, 0.0);
        auto specB = makeF16Spec("bandit_2", kBaseLat + 32.0 * dLatPerM, kBaseLon, 3500.0, 180.0, 350.0, false, 0.0, 0.0);
        const auto idA = w.createVehicle(specA);
        const auto idB = w.createVehicle(specB);
        REQUIRE(idA != 0);
        REQUIRE(idB != 0);

        bool sawMidairVfx = false;
        bool sawShockwaveVfx = false;
        for (int step = 0; step < 8; ++step) { // 0.32 s
            w.step(1);
            for (const auto& ev : w.combatVfxFrame().events) {
                if (ev.kind == static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks) &&
                    (ev.flags & ipc::kScrapeFlagMidairCollision) != 0u) {
                    sawMidairVfx = true;
                }
                if (ev.kind == static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::DetonationShockwave)) {
                    sawShockwaveVfx = true;
                }
            }
        }

        REQUIRE(w.midairCollisions().size() == 1);
        const auto& rec = w.midairCollisions().front();
        CHECK(rec.closingSpeedMs > 600.0);
        CHECK(rec.dissipatedEnergyJ > 1.0e8);
        CHECK(rec.catastrophicA);
        CHECK(rec.catastrophicB);
        CHECK(rec.fuelIgnitedA);
        CHECK(rec.fuelIgnitedB);

        CHECK(sawMidairVfx);
        CHECK(sawShockwaveVfx);
        CHECK(hasDebrisArchetype(w.debrisField(), ipc::DebrisArchetypeV1::AirframeHull));
        CHECK(hasDebrisArchetype(w.debrisField(), ipc::DebrisArchetypeV1::SparkEmber));

        // Verify engagement stream & Referee combat telemetry.
        const auto streamEvs = w.takeEngagementEvents();
        bool hasImpact = false, hasFire = false, hasCrewLost = false;
        for (const auto& e : streamEvs) {
            if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Impact)) hasImpact = true;
            if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Fire)) hasFire = true;
            if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost)) hasCrewLost = true;
        }
        CHECK(hasImpact);
        CHECK(hasFire);
        CHECK(hasCrewLost);

        const auto refEvs = w.engagementEvents();
        int destroyedMidair = 0;
        for (const auto& r : refEvs) {
            if (r.kind == "midair_collision" && r.destroyed) ++destroyedMidair;
        }
        CHECK(destroyedMidair == 2);
    }

    // Recording + companion .vfx/.debris files written cleanly.
    CHECK(std::filesystem::exists(recPath));
    CHECK(std::filesystem::file_size(recPath) > 0);
    std::filesystem::remove(recPath, ec);
    auto vfxPath = recPath; vfxPath.replace_extension(".vfx");
    auto debPath = recPath; debPath.replace_extension(".debris");
    auto tacPath = recPath; tacPath.replace_extension(".tact");
    auto avPath = recPath; avPath.replace_extension(".m15");
    std::filesystem::remove(vfxPath, ec);
    std::filesystem::remove(debPath, ec);
    std::filesystem::remove(tacPath, ec);
    std::filesystem::remove(avPath, ec);
}

TEST_CASE("Req #3: High-speed near-miss outside wingspan produces zero false collisions",
          "[contact_collision]") {
    session::World w(makeWorldOptions("midair_near_miss", 303, 4));
    w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

    constexpr double kBaseLat = 35.0;
    constexpr double kBaseLon = -118.0;
    const double dLatPerM = 1.0 / 111320.0;
    const double dLonPerM = 1.0 / (111320.0 * std::cos(units::degreesToRadians(kBaseLat)));

    // 14.5 m lateral separation: passes well inside bounding-sphere sum (~16 m),
    // but strictly clears both wingspans (4.57 + 4.57 = 9.14 m) in OBB narrowphase!
    auto specA = makeF16Spec("pass_1", kBaseLat - 30.0 * dLatPerM, kBaseLon, 3500.0, 0.0, 350.0, false, 0.0, 0.0);
    auto specB = makeF16Spec("pass_2", kBaseLat + 30.0 * dLatPerM, kBaseLon + 14.5 * dLonPerM, 3500.0, 180.0, 350.0, false, 0.0, 0.0);
    const auto idA = w.createVehicle(specA);
    const auto idB = w.createVehicle(specB);
    REQUIRE(idA != 0);
    REQUIRE(idB != 0);

    for (int step = 0; step < 8; ++step) w.step(1);

    CHECK(w.midairCollisions().empty());
    CHECK(w.alive(idA));
    CHECK(w.alive(idB));
}

TEST_CASE("Honesty audit: passive ground scrape creates no phantom bounce energy and separating aircraft never collide",
          "[contact_collision][honesty_audit]") {
    // 1. Quasi-static shallow tail scrape (0.0 m/s sink) must NOT launch the aircraft upward out of thin air.
    {
        session::World w(makeWorldOptions("scrape_energy_passive", 304));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setGroundSurfaceV1(session::ContactSurfaceKind::PavedRunway);

        auto spec = makeF16Spec("f16_static_scrape", 34.905, -117.884, 2.02, 90.0, 50.0, false, 15.5, 0.0);
        spec.initial.velocityNedMs[0] = 0.0;
        spec.initial.velocityNedMs[1] = 50.0;
        spec.initial.velocityNedMs[2] = 0.0; // Zero sink rate!
        const auto id = w.createVehicle(spec);
        REQUIRE(id != 0);
        forceGearExtended(w, id);

        double maxUpwardMs = -1e9;
        for (int step = 0; step < 6; ++step) {
            applyControls(w, id, 0.2, 1.0, 0.0);
            w.step(1);
            const auto* st = w.vehicleState(id);
            REQUIRE(st != nullptr);
            REQUIRE_FALSE(st->crashed);
            maxUpwardMs = std::max(maxUpwardMs, -st->velocityNedMs[2]);
        }
        // Previously +4.5 m/s Baumgarte kick launched statically scraping aircraft upward; passive guard keeps it <= 1.8 m/s.
        CHECK(maxUpwardMs < 1.8);
    }

    // 2. Two aircraft starting close together and flying strictly AWAY from each other must produce zero collisions.
    {
        session::World w(makeWorldOptions("midair_separating", 305, 4));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        constexpr double kBaseLat = 35.0;
        constexpr double kBaseLon = -118.0;
        const double dLatPerM = 1.0 / 111320.0;
        // Start 6 m apart longitudinally, flying opposite headings AWAY from each other (North vs South).
        auto specA = makeF16Spec("sep_north", kBaseLat + 3.0 * dLatPerM, kBaseLon, 3500.0, 0.0, 220.0, false, 0.0, 0.0);
        auto specB = makeF16Spec("sep_south", kBaseLat - 3.0 * dLatPerM, kBaseLon, 3500.0, 180.0, 220.0, false, 0.0, 0.0);
        const auto idA = w.createVehicle(specA);
        const auto idB = w.createVehicle(specB);
        REQUIRE(idA != 0);
        REQUIRE(idB != 0);

        for (int step = 0; step < 6; ++step) w.step(1);
        CHECK(w.midairCollisions().empty());
        CHECK(w.alive(idA));
        CHECK(w.alive(idB));
    }
}
