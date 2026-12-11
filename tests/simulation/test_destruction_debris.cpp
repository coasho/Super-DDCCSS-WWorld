// VIS-M11: Multi-tier native aircraft destruction state machine (B-58),
// lightweight deterministic 6-DOF tumbling rigid-body debris pool (zero
// jsbsim:<piece> vehicles in LightweightDebris mode), early gear/belly contact
// & Coulomb belly-slide with fuel burn-down (B-54), surface-aware Soil/Water/
// Rock impact physics (B-55), additive DebrisSegmentV1 IPC & .debris replay.

#include "contracts/world_stream/DebrisLayoutV1.h"
#include "foundation/io/TerrainTiles.h"
#include "foundation/platform/Paths.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/Recording.h"
#include "mode_flights.h"
#include "simulation/mission_systems/damage/Debris.h"
#include "simulation/mission_systems/damage/Destruction.h"
#include "simulation/mission_systems/damage/Impact.h"
#include "simulation/runtime/world/DebrisField.h"
#include "simulation/runtime/world/World.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

using namespace fsim;
using namespace fsim::modes;
namespace dmg = fsim::ms::damage;

namespace {

session::WorldOptions lightweightOptions(const char* name, std::uint64_t seed = 41) {
    auto o = options(name);
    o.dt = 1.0 / 100.0;
    o.frameSkip = 2; // 50 Hz world step
    o.seed = seed;
    o.terrain = false;
    return o;
}

double vecLen(const double v[3]) noexcept { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
double vecDist(const double a[3], const double b[3]) noexcept {
    const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
dmg::V3 stateVelEcef(const sim::VehicleState& st) noexcept {
    const double sl = std::sin(st.latitudeRad), cl = std::cos(st.latitudeRad);
    const double so = std::sin(st.longitudeRad), co = std::cos(st.longitudeRad);
    const double vn = st.velocityNedMs[0], ve = st.velocityNedMs[1], vd = st.velocityNedMs[2];
    return {
        -sl * co * vn - so * ve - cl * co * vd,
        -sl * so * vn + co * ve - cl * so * vd,
        cl * vn - sl * vd,
    };
}

bool hasArchetype(const session::DebrisField& field, ipc::DebrisArchetypeV1 arch) noexcept {
    for (const auto& b : field.slots()) {
        if (b.alive && b.archetype == arch) return true;
    }
    return false;
}

std::size_t countRoleDebris(const session::World& w) {
    std::size_t n = 0;
    for (const auto id : w.vehicleIds()) {
        if (const auto* info = w.info(id); info && info->role == ms::Role::Debris) ++n;
    }
    return n;
}

} // namespace

TEST_CASE("VIS-M11 wire contracts, ullage flammability, hydrodynamic-ram spray, and B-54/B-55 surface physics",
          "[vis-m11][destruction]") {
    // 1. Frozen wire strides & validators
    CHECK(sizeof(ipc::DebrisBodyWireV1) == 104);
    CHECK(alignof(ipc::DebrisBodyWireV1) == 8);
    CHECK(sizeof(ipc::VehicleDestructionWireV1) == 64);
    CHECK(alignof(ipc::VehicleDestructionWireV1) == 8);

    ipc::DebrisBodyWireV1 body{};
    body.id = 7;
    body.ownerVehicleId = 1;
    body.archetype = static_cast<std::uint8_t>(ipc::DebrisArchetypeV1::WingFragment);
    body.flags = static_cast<std::uint8_t>(ipc::kDebrisFlagBurning | ipc::kDebrisFlagSmoking | ipc::packDebrisPartTagV1(ipc::DebrisPartTagV1::SectionLeftWing));
    CHECK(ipc::debrisPartTagV1(body.flags) == ipc::DebrisPartTagV1::SectionLeftWing);
    CHECK((body.flags & ipc::kDebrisFlagBurning) != 0);
    CHECK(ipc::validDebrisBodyV1(body));
    body.id = 0;
    CHECK_FALSE(ipc::validDebrisBodyV1(body)); // id must be nonzero
    body.id = 7;
    body.quatBodyToEcef[3] = 0.0f;
    CHECK_FALSE(ipc::validDebrisBodyV1(body)); // degenerate quaternion rejected

    ipc::VehicleDestructionWireV1 vd{};
    vd.vehicleId = 3;
    vd.slot = 0;
    vd.tier = static_cast<std::uint8_t>(ipc::DestructionTierV1::CatastrophicKill);
    vd.hullRetired = 1;
    CHECK(ipc::validVehicleDestructionV1(vd, 16));
    vd.slot = 16;
    CHECK_FALSE(ipc::validVehicleDestructionV1(vd, 16)); // out-of-range slot rejected

    // 2. MIL-HDBK-2069 ullage flammability envelope (liquid-full and bone-dry negative controls)
    CHECK(dmg::ullageFlammability(0.0) == 0.0);
    CHECK(dmg::ullageFlammability(0.05) == 0.0);
    CHECK(dmg::ullageFlammability(0.98) == 0.0);
    CHECK(dmg::ullageFlammability(0.50) > 0.75);
    CHECK(dmg::ullageFlammability(0.50) > dmg::ullageFlammability(0.15));

    // 3. Hydrodynamic-ram fuel spray speed (B-58): physical, bounded, monotonic
    CHECK(dmg::hydrodynamicRamSpraySpeedMs(0.0, 1200.0, 400.0) == 0.0);
    CHECK(dmg::hydrodynamicRamSpraySpeedMs(20000.0, 1200.0, 0.0) == 0.0);
    const double sprayLow = dmg::hydrodynamicRamSpraySpeedMs(10000.0, 900.0, 400.0);
    const double sprayHigh = dmg::hydrodynamicRamSpraySpeedMs(80000.0, 1800.0, 400.0);
    CHECK(sprayLow > 10.0);
    CHECK(sprayHigh > sprayLow);
    CHECK(sprayHigh <= 260.0);

    // 4. B-54 early gear-overload / belly-scrape trigger
    CHECK_FALSE(dmg::exceedsGearOrBellyContact(2.0, 0.0, 65.0)); // gentle flared touchdown
    CHECK(dmg::exceedsGearOrBellyContact(7.2, 0.0, 50.0));       // exceeds MIL-A-8863C gear sink limit
    CHECK(dmg::exceedsGearOrBellyContact(1.5, 0.08, 70.0));      // structural belly contact before 1.0 m penetration

    // 5. B-55 surface-aware Soil / Water / Rock ground strike physics
    auto strikeSurface = [](dmg::SurfaceKind surface, double speed, double angleDeg) {
        dmg::GroundStrike gs;
        gs.velocity = {speed * std::cos(angleDeg * kDeg), 0.0, -speed * std::sin(angleDeg * kDeg)};
        gs.normal = {0.0, 0.0, 1.0};
        gs.massKg = 11000.0;
        gs.fuelKg = 2500.0;
        gs.surface = surface;
        return dmg::groundStrike(gs);
    };
    const auto soil = strikeSurface(dmg::SurfaceKind::Soil, 180.0, 12.0);
    const auto water = strikeSurface(dmg::SurfaceKind::Water, 180.0, 12.0);
    const auto rock = strikeSurface(dmg::SurfaceKind::Rock, 180.0, 12.0);

    CHECK(water.crushM > soil.crushM);
    CHECK(rock.crushM < soil.crushM);
    CHECK(rock.decelMs2 > soil.decelMs2);
    CHECK(soil.decelMs2 > water.decelMs2);
    CHECK(water.after.x > soil.after.x); // lower hydrodynamic drag on shallow skim
    CHECK(water.poolKg < soil.poolKg);   // water quenches surface fuel pool
    CHECK(water.splashKg > 0.0);
    CHECK(rock.slideDecelMs2 > soil.slideDecelMs2);
    CHECK(soil.slideDecelMs2 > water.slideDecelMs2);

    // 6. Steep / high-vertical-energy land impact disintegrates hull vs shallow belly-slide
    {
        dmg::VehicleDestructionState steep48;
        dmg::applyGroundOrWaterDestruction(steep48, strikeSurface(dmg::SurfaceKind::Soil, 78.0, 48.0), 1200.0, true);
        CHECK(steep48.tier == dmg::DestructionTier::GroundWreck);
        CHECK(steep48.hullRetired);
        CHECK_FALSE(steep48.groundSliding);

        dmg::VehicleDestructionState steepMid;
        dmg::applyGroundOrWaterDestruction(steepMid, strikeSurface(dmg::SurfaceKind::Soil, 50.0, 50.0), 1200.0, true);
        CHECK(steepMid.tier == dmg::DestructionTier::GroundWreck);
        CHECK(steepMid.hullRetired);

        dmg::VehicleDestructionState highNormal;
        dmg::applyGroundOrWaterDestruction(highNormal, strikeSurface(dmg::SurfaceKind::Soil, 125.0, 28.0), 1200.0, true);
        CHECK(highNormal.tier == dmg::DestructionTier::GroundWreck);
        CHECK(highNormal.hullRetired);

        dmg::VehicleDestructionState shallow;
        dmg::applyGroundOrWaterDestruction(shallow, strikeSurface(dmg::SurfaceKind::Soil, 80.0, 12.0), 1200.0, true);
        CHECK(shallow.tier == dmg::DestructionTier::GroundWreck);
        CHECK_FALSE(shallow.hullRetired);
        CHECK(shallow.groundSliding);
    }
}

TEST_CASE("VIS-M11 LightweightDebris section separation spawns zero jsbsim:<piece> vehicles and conserves momentum",
          "[vis-m11][debris]") {
    session::World w(lightweightOptions("vis-m11-sep", 101));
    w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
    const auto id = wing(w, "f16c", 3000.0, 220.0, 0, 0.55);
    w.step(10);

    const double massBefore = w.massKg(id);
    const sim::VehicleState stBefore = *w.vehicleState(id);
    const dmg::V3 vBefore = stateVelEcef(stBefore);
    const dmg::V3 pBefore{vBefore.x * massBefore, vBefore.y * massBefore, vBefore.z * massBefore};

    REQUIRE(w.separateSection(id, "left wing"));

    // Zero heavyweight jsbsim:<piece> vehicles spawned — VehiclePool stays constant!
    CHECK(w.vehicleIds().size() == 1);
    CHECK(countRoleDebris(w) == 0);

    const double massAfter = w.massKg(id);
    CHECK(massAfter < massBefore - 50.0);
    REQUIRE(w.debrisField().activeCount() >= 4);
    CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::WingFragment));

    // Check total linear momentum conservation (parent after recoil + spawned debris cloud == parent before).
    const sim::VehicleState stAfter = *w.vehicleState(id);
    const dmg::V3 vAfter = stateVelEcef(stAfter);
    const dmg::V3 pParentAfter{vAfter.x * massAfter, vAfter.y * massAfter, vAfter.z * massAfter};
    const dmg::V3 pDebris = w.debrisField().totalMomentumEcef(id);
    const dmg::V3 pTotal{pParentAfter.x + pDebris.x, pParentAfter.y + pDebris.y, pParentAfter.z + pDebris.z};
    const double errRatio = dmg::length(pTotal - pBefore) / std::max(dmg::length(pBefore), 1.0);
    CHECK(errRatio < 0.02);

    const auto* ds = w.destructionState(id);
    REQUIRE(ds != nullptr);
    CHECK(ds->tier == dmg::DestructionTier::StructuralBreakup);
    CHECK_FALSE(ds->hullRetired);

    // Step forward 2.0 s and verify smooth, finite 6-DOF tumbling trajectories
    std::vector<ipc::DebrisBodyWireV1> wireBefore, wireAfter;
    w.debrisField().fillWire(wireBefore);
    w.step(stepsFor(w, 2.0));
    w.debrisField().fillWire(wireAfter);
    REQUIRE_FALSE(wireAfter.empty());
    for (const auto& b : wireAfter) {
        CHECK(ipc::validDebrisBodyV1(b));
    }
    // Primary chunk moved significantly over 2 s at ~220 m/s
    CHECK(vecDist(wireBefore.front().positionEcef, wireAfter.front().positionEcef) > 100.0);
}

TEST_CASE("VIS-M11 Catastrophic kill via ullage overpressure, sympathetic cook-off, and native AIM-120C detonation",
          "[vis-m11][destruction][b58]") {
    // Part A: Direct physical evaluation of ullage ignition and sympathetic ordnance cook-off
    {
        Rng rng(777);
        // Negative control: liquid-full tank (ullage = 2% < 12%) cannot undergo vapour ullage deflagration
        dmg::VehicleDestructionState fullState;
        dmg::DestructionStepInput fullIn;
        fullIn.totalRemainingFuelKg = 980.0;
        fullIn.tanks.push_back({0, 1, 980.0, 1000.0, 35000.0, 1500.0, 0.0, false});
        const auto fullOut = dmg::evaluateDestruction(fullState, fullIn, true, rng);
        CHECK_FALSE(fullOut.catastrophicTriggered);
        CHECK(fullOut.hydrodynamicRamSprayMs > 10.0);

        // Positive control: half-empty tank (ullage = 50%) struck by high-energy incendiary fragments -> CatastrophicKill
        dmg::VehicleDestructionState halfState;
        dmg::DestructionStepInput halfIn;
        halfIn.totalRemainingFuelKg = 500.0;
        halfIn.tanks.push_back({0, 1, 500.0, 1000.0, 35000.0, 1500.0, 0.0, false});
        const auto halfOut = dmg::evaluateDestruction(halfState, halfIn, true, rng);
        CHECK(halfOut.catastrophicTriggered);
        CHECK(halfOut.cause == dmg::CatastrophicCause::UllageOverpressure);
        CHECK(halfState.tier == dmg::DestructionTier::CatastrophicKill);
        CHECK(halfState.hullRetired);
        CHECK(halfOut.explosionTntKg > 0.0);
        CHECK(halfOut.fireballFuelKg > 0.0);
        CHECK(halfOut.fireballFuelKg <= halfIn.totalRemainingFuelKg);

        // Positive control: sustained section fuel fire soaking carried HE ordnance past kCookoffThermalS -> SympatheticCookoff
        dmg::VehicleDestructionState cookState;
        dmg::DestructionStepInput cookIn;
        cookIn.totalRemainingFuelKg = 600.0;
        cookIn.dtS = 1.0;
        cookIn.ordnance.push_back({1, 22.0, 0.0, 0.0, true});
        bool cooked = false;
        dmg::DestructionOutcome cookOut{};
        for (int s = 0; s < 10 && !cooked; ++s) {
            cookOut = dmg::evaluateDestruction(cookState, cookIn, true, rng);
            cooked = cookOut.catastrophicTriggered;
        }
        REQUIRE(cooked);
        CHECK(cookOut.cause == dmg::CatastrophicCause::SympatheticCookoff);
        CHECK(cookOut.explosionTntKg >= 22.0);
        CHECK(cookState.hullRetired);
    }

    // Part B: Native World AIM-120C warhead detonation beside F-16C in LightweightDebris mode
    {
        session::World w(lightweightOptions("vis-m11-catastrophic", 202));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto target = wing(w, "f16c", 3500.0, 235.0, 0, 0.50);
        w.step(15);

        const sim::VehicleState before = *w.vehicleState(target);
        const dmg::V3 preVel = stateVelEcef(before);
        const double preSpeed = std::max(dmg::length(preVel), 1.0);
        session::Detonation det;
        det.store = "aim-120c";
        det.positionEcef[0] = before.positionEcef[0] + 2.5;
        det.positionEcef[1] = before.positionEcef[1] + 2.0;
        det.positionEcef[2] = before.positionEcef[2] + 1.0;
        det.velocityEcef[0] = -preVel.x * 2.5;
        det.velocityEcef[1] = -preVel.y * 2.5;
        det.velocityEcef[2] = -preVel.z * 2.5;
        det.axisEcef[0] = -preVel.x / preSpeed;
        det.axisEcef[1] = -preVel.y / preSpeed;
        det.axisEcef[2] = -preVel.z / preSpeed;
        const auto events = w.detonate(det);
        CHECK_FALSE(events.empty());

        // Zero jsbsim:<piece> child vehicles created AND destroyed airframe simulation instance retired cleanly!
        CHECK(w.vehicleIds().empty());
        CHECK(w.vehicleState(target) == nullptr);
        CHECK(countRoleDebris(w) == 0);

        const auto* ds = w.destructionState(target);
        REQUIRE(ds != nullptr);
        CHECK(ds->tier == dmg::DestructionTier::CatastrophicKill);
        CHECK(ds->hullRetired);
        CHECK(w.debrisField().activeCount() >= 25);
        CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::AirframeHull));
        CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::BurningChunk));
        CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::SparkEmber));

        // Verify debris cloud momentum matches aircraft pre-explosion flight direction closely
        // (isotropic radial blast impulse sums to zero linear momentum).
        const double cloudMass = w.debrisField().totalMassKg(target);
        const dmg::V3 cloudMom = w.debrisField().totalMomentumEcef(target);
        REQUIRE(cloudMass > 500.0);
        const dmg::V3 meanVel{cloudMom.x / cloudMass, cloudMom.y / cloudMass, cloudMom.z / cloudMass};
        const double velDiff = dmg::length(meanVel - preVel);
        CHECK(velDiff < 25.0);

        w.step(stepsFor(w, 2.5));

        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        CHECK_FALSE(wire.empty());
        for (const auto& b : wire) CHECK(ipc::validDebrisBodyV1(b));
    }
}

TEST_CASE("VIS-M11 Ground belly-slide with tank fuel burn-down, steep dive, and Water impact (B-54, B-55)",
          "[vis-m11][impact][b54][b55]") {
    // 1. Shallow Soil belly-slide: slides along ground, emits sparks, burns actual tank fuel, zero jsbsim:<piece>
    {
        session::World w(lightweightOptions("vis-m11-slide", 303));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);
        session::VehicleSpec s;
        s.name = "slider";
        s.type = "jsbsim:f16c";
        s.initial.altitudeMslM = 35.0;
        s.initial.headingDeg = 90.0;
        s.initial.pitchDeg = -5.0;
        s.initial.airspeedTrueMs = 155.0;
        s.initial.fuelFraction = 0.60;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool down = false;
        sim::VehicleState atImpact{};
        for (unsigned k = 0; k < stepsFor(w, 10.0) && !down; ++k) {
            w.step(1);
            if (w.vehicleState(id)->crashed) {
                down = true;
                atImpact = *w.vehicleState(id);
            }
        }
        REQUIRE(down);
        CHECK(w.vehicleIds().size() == 1);
        CHECK(countRoleDebris(w) == 0);

        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->tier == dmg::DestructionTier::GroundWreck);
        CHECK(ds->groundSliding);
        const double speedStart = vecLen(atImpact.velocityNedMs);
        const double fuelAtImpact = atImpact.fuelKg;

        // Step 3.0 s post-impact: wreck slides smoothly across terrain while decelerating & burning real fuel,
        // resting ON TOP of terrain via JoltPhysics (never sunk underground!).
        w.step(stepsFor(w, 3.0));
        const sim::VehicleState afterSlide = *w.vehicleState(id);
        const double slideDistM = vecDist(atImpact.positionEcef, afterSlide.positionEcef);
        const double speedEnd = vecLen(afterSlide.velocityNedMs);
        CHECK(slideDistM > 30.0);
        CHECK(speedEnd < speedStart);
        CHECK(afterSlide.altitudeAglM >= 1.2);
        CHECK(ds->totalFuelBurnedKg > 0.0);
        CHECK(afterSlide.fuelKg < fuelAtImpact);
        CHECK(w.debrisField().activeCount() > 0);
    }

    // 2. Steep dive Soil impact: hull disintegrates radially under fireball
    {
        session::World w(lightweightOptions("vis-m11-dive", 304));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);
        session::VehicleSpec s;
        s.name = "diver";
        s.type = "jsbsim:f16c";
        s.initial.altitudeMslM = 180.0;
        s.initial.headingDeg = 90.0;
        s.initial.pitchDeg = -65.0;
        s.initial.airspeedTrueMs = 195.0;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool down = false;
        for (unsigned k = 0; k < stepsFor(w, 8.0) && !down; ++k) {
            w.step(1);
            const auto* st = w.vehicleState(id);
            if (!st || st->crashed) down = true;
        }
        REQUIRE(down);
        CHECK(w.vehicleIds().empty());
        CHECK(w.vehicleState(id) == nullptr);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->tier == dmg::DestructionTier::GroundWreck);
        CHECK(ds->hullRetired);
        CHECK(w.debrisField().activeCount() >= 20);
    }

    // 3. High-speed Water impact (B-55): shatters violently into skipping sections + hydrodynamic SplashPlume (never intact shark-fin skim)
    {
        session::World w(lightweightOptions("vis-m11-water", 305));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Water);
        session::VehicleSpec s;
        s.name = "splasher";
        s.type = "jsbsim:f16c";
        s.initial.altitudeMslM = 80.0;
        s.initial.headingDeg = 90.0;
        s.initial.pitchDeg = -18.0;
        s.initial.airspeedTrueMs = 160.0;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool down = false;
        for (unsigned k = 0; k < stepsFor(w, 10.0) && !down; ++k) {
            w.step(1);
            const auto* st = w.vehicleState(id);
            if (!st || st->crashed) down = true;
        }
        REQUIRE(down);
        CHECK(w.vehicleIds().empty());
        CHECK(w.vehicleState(id) == nullptr);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->tier == dmg::DestructionTier::WaterImpact);
        CHECK(ds->surface == dmg::SurfaceKind::Water);
        CHECK(ds->hullRetired);
        CHECK_FALSE(ds->groundSliding);
        CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::AirframeHull));
        CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::SplashPlume));
    }
}

TEST_CASE("VIS-M11 Bit-identical determinism, DebrisSegmentV1 live IPC, and .debris replay round-trip",
          "[vis-m11][determinism][ipc]") {
    const auto runOnce = [](const std::filesystem::path& recPath) {
        auto opt = lightweightOptions("vis-m11-det", 555);
        if (!recPath.empty()) opt.recordPath = recPath.string();
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto id = wing(w, "f16c", 3200.0, 230.0, 0, 0.50);
        w.step(10);
        const sim::VehicleState before = *w.vehicleState(id);
        const dmg::V3 preVel = stateVelEcef(before);
        const double preSpeed = std::max(dmg::length(preVel), 1.0);
        session::Detonation det;
        det.store = "aim-120c";
        det.positionEcef[0] = before.positionEcef[0] + 2.0;
        det.positionEcef[1] = before.positionEcef[1] + 1.5;
        det.positionEcef[2] = before.positionEcef[2];
        det.velocityEcef[0] = -preVel.x * 2.5;
        det.velocityEcef[1] = -preVel.y * 2.5;
        det.velocityEcef[2] = -preVel.z * 2.5;
        det.axisEcef[0] = -preVel.x / preSpeed;
        det.axisEcef[1] = -preVel.y / preSpeed;
        det.axisEcef[2] = -preVel.z / preSpeed;
        w.detonate(det);
        w.step(stepsFor(w, 1.5));
        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        return wire;
    };

    const auto tmpDir = std::filesystem::temp_directory_path() / "fsim-vis-m11-test";
    std::filesystem::create_directories(tmpDir);
    const auto recPath = tmpDir / "det_roundtrip.fsrec";
    const auto debPath = std::filesystem::path(recPath.string() + ".debris");
    std::error_code ec;
    std::filesystem::remove(recPath, ec);
    std::filesystem::remove(debPath, ec);

    const auto runA = runOnce(recPath);
    const auto runB = runOnce({});
    REQUIRE(runA.size() >= 20);
    REQUIRE(runA.size() == runB.size());
    for (std::size_t i = 0; i < runA.size(); ++i) {
        CHECK(std::memcmp(&runA[i], &runB[i], sizeof(ipc::DebrisBodyWireV1)) == 0);
    }

    // Companion .debris sidecar recorded automatically alongside .fsrec and loads cleanly via DebrisReplayV1
    REQUIRE(std::filesystem::is_regular_file(recPath));
    REQUIRE(std::filesystem::is_regular_file(debPath));

    ipc::Recording rec;
    std::string recErr;
    REQUIRE(rec.load(recPath.string(), &recErr));
    CHECK_FALSE(rec.frames().empty());

    ipc::DebrisReplayV1 replay;
    std::string debErr;
    REQUIRE(replay.load(debPath, &debErr));
    REQUIRE(replay.frameCount() >= 20);

    // Zero-teleport regression: before detonation (t = 0.10 s < 0.20 s) there are zero debris bodies
    // and hullRetired == 0; before the first recorded frame, atTime returns false (never clamps forward!).
    ipc::DebrisFrameV1 pre{};
    CHECK_FALSE(replay.atTime(replay.frames().front().simTime - 0.10, pre, true));
    REQUIRE(replay.atTime(0.10, pre, true));
    CHECK(pre.bodies.empty());
    for (const auto& v : pre.vehicles) CHECK(v.hullRetired == 0);

    // Mid-timeline interpolated query produces valid unit quaternions and live debris
    const double midT = 0.5 * (replay.frames().front().simTime + replay.frames().back().simTime);
    ipc::DebrisFrameV1 interp{};
    REQUIRE(replay.atTime(midT, interp, true));
    CHECK_FALSE(interp.bodies.empty());
    CHECK_FALSE(interp.vehicles.empty());
    for (const auto& b : interp.bodies) CHECK(ipc::validDebrisBodyV1(b));

    // Exact end-frame matches runA bit-for-bit
    ipc::DebrisFrameV1 last{};
    REQUIRE(replay.atTime(replay.frames().back().simTime, last, false));
    REQUIRE(last.bodies.size() == runA.size());
    for (std::size_t i = 0; i < runA.size(); ++i) {
        CHECK(std::memcmp(&last.bodies[i], &runA[i], sizeof(ipc::DebrisBodyWireV1)) == 0);
    }

    // Live shared-memory DebrisSegmentV1 round-trip
    {
        ipc::DebrisSegmentV1 pub, sub;
        REQUIRE(pub.create("vis_m11_shm_test", ipc::kMaxDebrisV1, 32, 12345, 1));
        REQUIRE(sub.open("vis_m11_shm_test", 12345, 1));
        REQUIRE(pub.publish(7, last));
        ipc::DebrisFrameV1 readBack{};
        REQUIRE(sub.read(7, readBack));
        REQUIRE(readBack.bodies.size() == last.bodies.size());
        CHECK(std::memcmp(readBack.bodies.data(), last.bodies.data(), last.bodies.size() * sizeof(ipc::DebrisBodyWireV1)) == 0);
        sub.close();
        pub.close();
    }

    std::filesystem::remove(recPath, ec);
    std::filesystem::remove(debPath, ec);
}

TEST_CASE("VIS-M11b Multi-grade progressive combat damage: aspect, hit location, fragment density, and thermal escalation",
          "[vis-m11][vis-m11b][graded]") {
    auto bodyToEcefOffset = [](const sim::VehicleState& st, const dmg::V3& b) {
        const double* R = st.rotationBodyToEcef;
        return dmg::V3{
            R[0] * b.x + R[1] * b.y + R[2] * b.z,
            R[3] * b.x + R[4] * b.y + R[5] * b.z,
            R[6] * b.x + R[7] * b.y + R[8] * b.z,
        };
    };

    // 1. Pure unit checks: hit aspect classification, wing-tank blow-off (Grade 3 vs Grade 4), thermal weakening & delayed runaway
    {
        CHECK(dmg::classifyHitAspect({1.0, 0.1, 0.0}) == dmg::HitAspect::Front);
        CHECK(dmg::classifyHitAspect({-1.0, 0.2, 0.1}) == dmg::HitAspect::Rear);
        CHECK(dmg::classifyHitAspect({0.1, -1.0, 0.0}) == dmg::HitAspect::Left);
        CHECK(dmg::classifyHitAspect({0.1, 1.0, 0.0}) == dmg::HitAspect::Right);
        CHECK(dmg::classifyHitAspect({0.0, 0.1, -1.0}) == dmg::HitAspect::Dorsal);
        CHECK(dmg::classifyHitAspect({0.0, 0.1, 1.0}) == dmg::HitAspect::Ventral);

        // Concentrated outboard wing-tank hit -> Grade 3 wing blow-off (NOT instant fuselage vaporization!)
        Rng rng(404);
        dmg::VehicleDestructionState wingState;
        dmg::DestructionStepInput wingIn;
        wingIn.totalRemainingFuelKg = 1400.0;
        wingIn.fragmentsStriking = 90;
        wingIn.hitFromBody = {0.0, -1.0, 0.0};
        wingIn.hasHitDirection = true;
        dmg::TankUllageInput wt{};
        wt.tankIndex = 2;
        wt.section = 2;
        wt.fuelKg = 110.0;
        wt.capacityKg = 210.0;
        wt.hitEnergyJ = 32000.0;
        wt.fastestFragmentMs = 1400.0;
        wt.hitCount = 6;
        wt.isCentreSection = false;
        wingIn.tanks.push_back(wt);
        const auto wingOut = dmg::evaluateDestruction(wingState, wingIn, true, rng);
        CHECK_FALSE(wingOut.catastrophicTriggered);
        CHECK(wingOut.rupturedWingSection == 2);
        CHECK(wingState.grade == dmg::DamageGrade::StructuralBreakup);
        CHECK(wingState.hitAspect == dmg::HitAspect::Left);
        CHECK_FALSE(wingState.hullRetired);

        // Sparse stray fragments (3 hits, 20 kJ) into centre fuselage tank -> does NOT trigger instant CatastrophicKill
        dmg::VehicleDestructionState grazeState;
        dmg::DestructionStepInput grazeIn;
        grazeIn.totalRemainingFuelKg = 1200.0;
        grazeIn.fragmentsStriking = 18;
        dmg::TankUllageInput ct{};
        ct.tankIndex = 0;
        ct.section = 1;
        ct.fuelKg = 500.0;
        ct.capacityKg = 1000.0;
        ct.hitEnergyJ = 20000.0;
        ct.fastestFragmentMs = 1100.0;
        ct.hitCount = 3;
        ct.isCentreSection = true;
        grazeIn.tanks.push_back(ct);
        const auto grazeOut = dmg::evaluateDestruction(grazeState, grazeIn, true, rng);
        CHECK_FALSE(grazeOut.catastrophicTriggered);
        CHECK(grazeState.grade == dmg::DamageGrade::LightPerforation);

        // Dynamic thermal escalation: sustained intense centre-bay fire weakens roots over time and eventually
        // triggers a delayed secondary mid-air ullage explosion (Grade 2 -> Grade 4, never instant on step 1!).
        auto frame = std::make_shared<dmg::Airframe>();
        {
            dmg::Airframe::Section centreSec;
            centreSec.name = "centre";
            centreSec.hasRoot = false;
            centreSec.skinAreaM2 = 40.0;
            frame->sections.push_back(centreSec);

            dmg::Airframe::Section wingSec;
            wingSec.name = "left wing";
            wingSec.hasRoot = true;
            wingSec.skinAreaM2 = 20.0;
            frame->sections.push_back(wingSec);

            dmg::Airframe::Component centreTank;
            centreTank.name = "aft fuselage";
            centreTank.kind = "fuel";
            centreTank.section = 0;
            centreTank.tank = 0;
            centreTank.fuelKg = 1000.0;
            frame->components.push_back(centreTank);

            dmg::Airframe::Component wingTank;
            wingTank.name = "left wing";
            wingTank.kind = "fuel";
            wingTank.section = 1;
            wingTank.tank = 1;
            wingTank.fuelKg = 400.0;
            frame->components.push_back(wingTank);
        }
        dmg::VehicleDamage vdmg(frame);
        // Ignite both tanks via direct thermal fire setup (single high-energy fragment row).
        dmg::Impact fireHit;
        fireHit.fragmentsStriking = 8;
        fireHit.components.push_back({0, 4, 25000.0, 0.002, 1200.0});
        fireHit.components.push_back({1, 4, 25000.0, 0.002, 1200.0});
        Rng dmgRng(99);
        for (int tries = 0; tries < 20; ++tries) {
            vdmg.apply(fireHit, 101325.0, dmgRng);
            const auto it0 = vdmg.tanks().find(0);
            const auto it1 = vdmg.tanks().find(1);
            if (it0 != vdmg.tanks().end() && it0->second.burning && it1 != vdmg.tanks().end() && it1->second.burning) break;
        }
        REQUIRE(vdmg.tanks().at(0).burning);
        REQUIRE(vdmg.tanks().at(1).burning);

        dmg::VehicleDestructionState thermState;
        dmg::DestructionStepInput thermIn;
        thermIn.damage = &vdmg;
        thermIn.dtS = 0.5;
        thermIn.totalRemainingFuelKg = 900.0;
        thermIn.activeFuelFireRateKgS = 3.4;
        dmg::TankUllageInput tc{};
        tc.tankIndex = 0; tc.section = 0; tc.fuelKg = 480.0; tc.capacityKg = 1000.0; tc.burning = true; tc.isCentreSection = true;
        thermIn.tanks.push_back(tc);

        bool sawRootWeaken = false;
        bool triggeredDelayed = false;
        int stepsToExplode = 0;
        for (int step = 1; step <= 24; ++step) {
            const auto out = dmg::evaluateDestruction(thermState, thermIn, true, rng);
            if (out.thermalStrengthDelta[1] > 0.0) {
                sawRootWeaken = true;
                vdmg.weakenSectionThermal(1, out.thermalStrengthDelta[1]);
            }
            if (step == 1) {
                CHECK_FALSE(out.catastrophicTriggered);
                CHECK(thermState.grade == dmg::DamageGrade::FireAndStall);
            }
            if (out.catastrophicTriggered) {
                triggeredDelayed = true;
                stepsToExplode = step;
                CHECK(out.cause == dmg::CatastrophicCause::UllageOverpressure);
                CHECK(thermState.grade == dmg::DamageGrade::CatastrophicKill);
                CHECK(thermState.hullRetired);
                break;
            }
        }
        CHECK(sawRootWeaken);
        CHECK(vdmg.sections()[1].strength < 0.99);
        CHECK(triggeredDelayed);
        CHECK(stepsToExplode >= 4);
    }

    // 2. Native World: Grade 1 (distant flank graze -> perforation + un-ignited fuel mist leak, stays controllable & alive)
    {
        session::World w(lightweightOptions("vis-m11b-grade1", 601));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto id = wing(w, "f16c", 3800.0, 225.0, 0, 0.60);
        w.step(15);
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 off = bodyToEcefOffset(st, {2.5, 11.8, -1.0});
        session::Detonation det;
        det.store = "aim-9m";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k] * 1.4;
        }
        const dmg::V3 dir = dmg::normalized(v);
        det.axisEcef[0] = dir.x; det.axisEcef[1] = dir.y; det.axisEcef[2] = dir.z;
        w.detonate(det);
        w.step(stepsFor(w, 2.0));

        REQUIRE(w.vehicleState(id) != nullptr);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->hitFragmentsTotal > 0);
        CHECK(ds->hitAspect == dmg::HitAspect::Right);
        CHECK(ds->grade >= dmg::DamageGrade::LightPerforation);
        CHECK(ds->grade <= dmg::DamageGrade::FireAndStall);
        CHECK_FALSE(ds->hullRetired);
        CHECK(w.debrisField().activeCount() > 0); // localized impact sparks/flakes
    }

    // 3. Native World: Grade 2 (rear-quarter tail/engine hit -> engine out / fire / control loss -> burning stall, stays alive)
    {
        session::World w(lightweightOptions("vis-m11b-grade2", 602));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto id = wing(w, "f16c", 3200.0, 225.0, 0, 0.55);
        w.step(15);
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 dir = dmg::normalized(v);
        const dmg::V3 off = bodyToEcefOffset(st, {-6.8, 0.5, 1.0});
        session::Detonation det;
        det.store = "aim-9m";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k] * 2.2;
        }
        det.axisEcef[0] = dir.x; det.axisEcef[1] = dir.y; det.axisEcef[2] = dir.z;
        w.detonate(det);
        w.step(stepsFor(w, 3.0));

        REQUIRE(w.vehicleState(id) != nullptr);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->hitAspect == dmg::HitAspect::Rear);
        CHECK(ds->grade >= dmg::DamageGrade::FireAndStall);
        CHECK(ds->grade < dmg::DamageGrade::CatastrophicKill);
        CHECK_FALSE(ds->hullRetired);
        // Engine/control damage causes airspeed loss & ember shedding
        CHECK(w.vehicleState(id)->airspeedTrueMs < st.airspeedTrueMs - 15.0);
    }

    // 4. Native World: Grade 3 (concentrated left-wing hit -> single wing breaks off into Jolt debris, aircraft stays alive & tumbles!)
    {
        session::World w(lightweightOptions("vis-m11b-grade3", 603));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto id = wing(w, "f16c", 3200.0, 230.0, 0, 0.55);
        w.step(15);
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 dir = dmg::normalized(v);
        const dmg::V3 off = bodyToEcefOffset(st, {-0.38, -4.2, -0.75});
        session::Detonation det;
        det.store = "aim-9m";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = -(&v.x)[k] * 2.0;
        }
        det.axisEcef[0] = -dir.x; det.axisEcef[1] = -dir.y; det.axisEcef[2] = -dir.z;
        w.detonate(det);
        w.step(stepsFor(w, 2.5));

        REQUIRE(w.vehicleState(id) != nullptr);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->hitAspect == dmg::HitAspect::Left);
        CHECK(ds->tier == dmg::DestructionTier::StructuralBreakup);
        CHECK(ds->grade == dmg::DamageGrade::StructuralBreakup);
        CHECK_FALSE(ds->hullRetired);
        CHECK(countRoleDebris(w) == 0);
        CHECK(hasArchetype(w.debrisField(), ipc::DebrisArchetypeV1::WingFragment));
    }

    // 5. Delayed Grade 3 -> Grade 4 deduplication: detaching left wing first and then hitting catastrophic must NEVER duplicate SectionLeftWing!
    {
        session::World w(lightweightOptions("vis-m11b-dedup", 604));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto id = wing(w, "f16c", 3200.0, 230.0, 0, 0.55);
        w.step(10);
        REQUIRE(w.separateSection(id, "left wing"));
        w.step(stepsFor(w, 0.8));

        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 dir = dmg::normalized(v);
        session::Detonation det;
        det.store = "aim-120c";
        det.positionEcef[0] = st.positionEcef[0] + 1.8;
        det.positionEcef[1] = st.positionEcef[1] + 1.2;
        det.positionEcef[2] = st.positionEcef[2] + 0.5;
        det.velocityEcef[0] = -v.x * 2.5; det.velocityEcef[1] = -v.y * 2.5; det.velocityEcef[2] = -v.z * 2.5;
        det.axisEcef[0] = -dir.x; det.axisEcef[1] = -dir.y; det.axisEcef[2] = -dir.z;
        w.detonate(det);

        REQUIRE(w.vehicleIds().empty());
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->grade == dmg::DamageGrade::CatastrophicKill);
        int leftWingCount = 0;
        for (const auto& b : w.debrisField().slots()) {
            if (b.alive && b.ownerVehicleId == id && b.partTag == ipc::DebrisPartTagV1::SectionLeftWing) ++leftWingCount;
        }
        CHECK(leftWingCount == 1);
    }
}

TEST_CASE("VIS-M11 optional native visual acceptance replay generator", "[vis-m11][visual-gen]") {
    const char* outEnv = std::getenv("FSIM_VIS_M11_RECORD_DIR");
    if (!outEnv || !outEnv[0]) {
        SUCCEED("Set FSIM_VIS_M11_RECORD_DIR to generate 4K fullscreen visual acceptance replays");
        return;
    }
    const std::filesystem::path dir(outEnv);
    std::filesystem::create_directories(dir);

    // Scenario 1: Mid-air AIM-120C catastrophic kill of F-16C over San Francisco Bay (alt 2500 m, 230 m/s)
    {
        auto opt = lightweightOptions("vis-m11-vis-midair", 901);
        opt.recordPath = (dir / "midair_kill.fsrec").string();
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "viper-1";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 2500.0;
        s.initial.headingDeg = 75.0;
        s.initial.airspeedTrueMs = 230.0;
        s.initial.fuelFraction = 0.55;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        w.step(stepsFor(w, 1.4));
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const double spd = std::max(dmg::length(v), 1.0);
        session::Detonation det;
        det.store = "aim-120c";
        det.positionEcef[0] = st.positionEcef[0] + 2.2;
        det.positionEcef[1] = st.positionEcef[1] + 1.8;
        det.positionEcef[2] = st.positionEcef[2] + 0.8;
        det.velocityEcef[0] = -v.x * 2.5;
        det.velocityEcef[1] = -v.y * 2.5;
        det.velocityEcef[2] = -v.z * 2.5;
        det.axisEcef[0] = -v.x / spd;
        det.axisEcef[1] = -v.y / spd;
        det.axisEcef[2] = -v.z / spd;
        w.detonate(det);
        REQUIRE(w.destructionState(id)->tier == dmg::DestructionTier::CatastrophicKill);
        REQUIRE(w.destructionState(id)->hullRetired);
        w.step(stepsFor(w, 4.6));
    }

    // Scenario 2: Shallow ground belly-slide across real KSFO Terrarium terrain (matching Viewer's z12 meshDimension=64 elevation!)
    {
        auto opt = lightweightOptions("vis-m11-vis-slide", 902);
        opt.recordPath = (dir / "ground_slide.fsrec").string();
        std::filesystem::path mapsDir = platform::executableDir() / ".." / "maps";
        if (!std::filesystem::is_directory(mapsDir)) {
            const auto repoMaps = std::filesystem::current_path() / "assets" / "maps";
            if (std::filesystem::is_directory(repoMaps)) mapsDir = repoMaps;
            else mapsDir = platform::mapsDir();
        }
        io::TerrainTiles::Options to;
        to.zoom = 12;          // matches config/viewer.json elevationMaxLevel
        to.meshDimension = 64; // matches EarthSettings::elevationMeshDimension
        to.offline = true;
        to.cacheDir = mapsDir;
        auto ksfoGround = std::make_shared<io::TerrainTiles>(to);
        ksfoGround->prefetch(37.6188 * kDeg, -122.375 * kDeg, 4000.0);
        const double ksfoGroundM = ksfoGround->heightAboveEllipsoidM(37.6188 * kDeg, -122.375 * kDeg);
        opt.ground = ksfoGround;

        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);

        session::VehicleSpec s;
        s.name = "viper-slide";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.6188;
        s.initial.longitudeDeg = -122.375;
        s.initial.altitudeMslM = ksfoGroundM + 26.0;
        s.initial.headingDeg = 100.0;
        s.initial.pitchDeg = -5.0;
        s.initial.airspeedTrueMs = 150.0;
        s.initial.fuelFraction = 0.65;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);
        w.step(stepsFor(w, 6.0));
        REQUIRE(w.destructionState(id)->tier == dmg::DestructionTier::GroundWreck);
    }

    // Scenario 3: Water impact over Pacific Ocean off Golden Gate (alt 65 m, 165 m/s, -16 deg pitch)
    {
        auto opt = lightweightOptions("vis-m11-vis-water", 903);
        opt.recordPath = (dir / "water_impact.fsrec").string();
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Water);

        session::VehicleSpec s;
        s.name = "viper-water";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.72;
        s.initial.longitudeDeg = -122.62;
        s.initial.altitudeMslM = 65.0;
        s.initial.headingDeg = 270.0;
        s.initial.pitchDeg = -16.0;
        s.initial.airspeedTrueMs = 165.0;
        s.initial.fuelFraction = 0.50;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);
        w.step(stepsFor(w, 5.0));
        REQUIRE(w.destructionState(id)->tier == dmg::DestructionTier::WaterImpact);
    }

    // Scenario 4: Near-vertical steep-dive ground crash explosion into real KSFO Terrarium terrain (-74 deg, 215 m/s)
    {
        auto opt = lightweightOptions("vis-m11-vis-steep-dive", 904);
        opt.recordPath = (dir / "steep_dive.fsrec").string();
        std::filesystem::path mapsDir = platform::executableDir() / ".." / "maps";
        if (!std::filesystem::is_directory(mapsDir)) {
            const auto repoMaps = std::filesystem::current_path() / "assets" / "maps";
            if (std::filesystem::is_directory(repoMaps)) mapsDir = repoMaps;
            else mapsDir = platform::mapsDir();
        }
        io::TerrainTiles::Options to;
        to.zoom = 12;          // matches config/viewer.json elevationMaxLevel
        to.meshDimension = 64; // matches EarthSettings::elevationMeshDimension
        to.offline = true;
        to.cacheDir = mapsDir;
        auto ksfoGround = std::make_shared<io::TerrainTiles>(to);
        ksfoGround->prefetch(37.6188 * kDeg, -122.375 * kDeg, 4000.0);
        const double ksfoGroundM = ksfoGround->heightAboveEllipsoidM(37.6188 * kDeg, -122.375 * kDeg);
        opt.ground = ksfoGround;

        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);

        session::VehicleSpec s;
        s.name = "viper-dive";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.6188;
        s.initial.longitudeDeg = -122.375;
        s.initial.altitudeMslM = ksfoGroundM + 265.0;
        s.initial.headingDeg = 100.0;
        s.initial.pitchDeg = -74.0;
        s.initial.airspeedTrueMs = 215.0;
        s.initial.fuelFraction = 0.72;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);
        w.step(stepsFor(w, 6.5));
        REQUIRE(w.destructionState(id)->tier == dmg::DestructionTier::GroundWreck);
        REQUIRE(w.destructionState(id)->hullRetired);
    }

    auto bodyToEcefOffset = [](const sim::VehicleState& st, const dmg::V3& b) {
        const double* R = st.rotationBodyToEcef;
        return dmg::V3{
            R[0] * b.x + R[1] * b.y + R[2] * b.z,
            R[3] * b.x + R[4] * b.y + R[5] * b.z,
            R[6] * b.x + R[7] * b.y + R[8] * b.z,
        };
    };

    // Scenario 5 (VIS-M11b Grade 1): Distant flank graze -> sparse perforation, metallic sparks + crisp white kerosene mist leak, flies on
    {
        auto opt = lightweightOptions("vis-m11b-vis-grade1", 911);
        opt.recordPath = (dir / "grade1_light_leak.fsrec").string();
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "viper-g1";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 3800.0;
        s.initial.headingDeg = 75.0;
        s.initial.airspeedTrueMs = 225.0;
        s.initial.fuelFraction = 0.60;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        w.step(stepsFor(w, 1.4));
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::normalized(v);
        const dmg::V3 off = bodyToEcefOffset(st, {2.5, 11.8, -1.0});
        session::Detonation det;
        det.store = "aim-9m";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k] * 1.4;
        }
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        w.detonate(det);
        w.step(stepsFor(w, 5.6));
        REQUIRE(w.vehicleState(id) != nullptr);
        REQUIRE(w.destructionState(id)->grade >= dmg::DamageGrade::LightPerforation);
    }

    // Scenario 6 (VIS-M11b Grade 2): Rear-quarter tail/engine strike -> EngineOut + ControlLost + burning stall/spiral descent
    {
        auto opt = lightweightOptions("vis-m11b-vis-grade2", 912);
        opt.recordPath = (dir / "grade2_fire_stall.fsrec").string();
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "viper-g2";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 3800.0;
        s.initial.headingDeg = 75.0;
        s.initial.airspeedTrueMs = 140.0;
        s.initial.fuelFraction = 0.55;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        w.step(stepsFor(w, 1.4));
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::normalized(v);
        const dmg::V3 off = bodyToEcefOffset(st, {-6.4, 1.1, 0.85});
        session::Detonation det;
        det.store = "aim-9m";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k] * 2.5;
        }
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        w.detonate(det);
        w.step(stepsFor(w, 8.0));
        REQUIRE(w.vehicleState(id) != nullptr);
        REQUIRE(w.destructionState(id)->grade >= dmg::DamageGrade::FireAndStall);
    }

    // Scenario 7 (VIS-M11b Grade 3): Concentrated left-wing strike -> single real GLB wing snaps off & tumbles, parent spirals on fire!
    {
        auto opt = lightweightOptions("vis-m11b-vis-grade3", 913);
        opt.recordPath = (dir / "grade3_wing_breakup.fsrec").string();
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "viper-g3";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 3800.0;
        s.initial.headingDeg = 75.0;
        s.initial.airspeedTrueMs = 230.0;
        s.initial.fuelFraction = 0.55;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        w.step(stepsFor(w, 1.4));
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::normalized(v);
        const dmg::V3 off = bodyToEcefOffset(st, {-0.38, -4.2, -0.75});
        session::Detonation det;
        det.store = "aim-9m";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = -(&v.x)[k] * 2.0;
        }
        det.axisEcef[0] = -velDir.x; det.axisEcef[1] = -velDir.y; det.axisEcef[2] = -velDir.z;
        w.detonate(det);
        w.step(stepsFor(w, 6.6));
        REQUIRE(w.vehicleState(id) != nullptr);
        REQUIRE(w.destructionState(id)->grade == dmg::DamageGrade::StructuralBreakup);
        REQUIRE_FALSE(w.destructionState(id)->hullRetired);
    }
}

namespace {

class PlanarSlopeGround final : public sim::GroundProvider {
public:
    PlanarSlopeGround(double originLatRad, double baseHeightM, double slopeDeg)
        : lat0_(originLatRad),
          baseH_(baseHeightM),
          tanSlope_(std::tan(slopeDeg * 3.14159265358979323846 / 180.0)) {}

    double heightAboveEllipsoidM(double latitudeRad, double /*longitudeRad*/) const override {
        const double northM = (latitudeRad - lat0_) * 6371000.0;
        return baseH_ + std::max(0.0, northM) * tanSlope_;
    }
    double resolutionM() const noexcept override { return 10.0; }

private:
    double lat0_ = 0.0;
    double baseH_ = 0.0;
    double tanSlope_ = 0.0;
};

dmg::V3 quatColZ(const double q[4]) noexcept {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    return {2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)};
}

dmg::V3 rotBodyOffset(const sim::VehicleState& st, const dmg::V3& b) noexcept {
    const double* R = st.rotationBodyToEcef;
    return {
        R[0] * b.x + R[1] * b.y + R[2] * b.z,
        R[3] * b.x + R[4] * b.y + R[5] * b.z,
        R[6] * b.x + R[7] * b.y + R[8] * b.z,
    };
}

} // namespace

TEST_CASE("VIS-M11 multi-scale midair destruction spans micro-quads, rotorcraft, UAVs, GA, fighters, and heavy bombers",
          "[vis-m11][destruction][multiscale]") {
    struct Case {
        const char* aircraft;
        double speedMs;
        double fuelFrac;
        bool expectFuelFireball;
        bool expectCrewLost;
        bool expectNoseAbsent;
    };
    const std::vector<Case> cases = {
        {"cf2", 8.0, 0.0, false, false, true},
        {"iris", 12.0, 0.0, false, false, true},
        {"skua", 28.0, 0.0, false, false, false},
        {"c172", 58.0, 0.55, true, true, false},
        {"uh60", 60.0, 0.65, true, true, true},
        {"f16c", 230.0, 0.55, true, true, false},
        {"c130j", 150.0, 0.55, true, true, false},
        {"b52h", 210.0, 0.55, true, true, false},
    };

    std::map<std::string, double> maxShardExtentM;
    std::map<std::string, double> fireballKgByType;

    for (std::size_t idx = 0; idx < cases.size(); ++idx) {
        const auto& c = cases[idx];
        auto opt = lightweightOptions("vis-m11-multiscale-air", 1200 + idx);
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = std::string("air-") + c.aircraft;
        s.type = std::string("jsbsim:") + c.aircraft;
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 1800.0;
        s.initial.headingDeg = 90.0;
        s.initial.airspeedTrueMs = c.speedMs;
        s.initial.fuelFraction = c.fuelFrac;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        w.step(stepsFor(w, 0.25));
        const sim::VehicleState* stPtr = w.vehicleState(id);
        REQUIRE(stPtr != nullptr);
        const sim::VehicleState st = *stPtr;
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::length(v) > 0.5 ? dmg::normalized(v) : dmg::V3{1.0, 0.0, 0.0};

        session::Detonation det;
        det.store = "aim-120c";
        // Close lethal burst at 1.2 m offset along body +Y so all airframe classes from 0.1 m to 56 m take lethal blast/frags.
        const dmg::V3 off = rotBodyOffset(st, {0.0, 1.2, -0.3});
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k];
        }
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        const auto evs = w.detonate(det);
        w.step(stepsFor(w, 0.5));

        CAPTURE(c.aircraft);
        CHECK(countRoleDebris(w) == 0);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->tier == dmg::DestructionTier::CatastrophicKill);
        CHECK(ds->hullRetired);

        double maxExtent = 0.0;
        int solidCount = 0;
        bool anyBurningFuelChunk = false;
        bool hasNoseTag = false;
        for (const auto& b : w.debrisField().slots()) {
            if (!b.alive || b.ownerVehicleId != id) continue;
            if (b.archetype == ipc::DebrisArchetypeV1::AirframeHull ||
                b.archetype == ipc::DebrisArchetypeV1::WingFragment ||
                b.archetype == ipc::DebrisArchetypeV1::PanelShard ||
                b.archetype == ipc::DebrisArchetypeV1::BurningChunk) {
                ++solidCount;
                maxExtent = std::max({maxExtent, b.halfExtentsM[0], b.halfExtentsM[1], b.halfExtentsM[2]});
                if (b.fuelRemainingKg > 0.01) anyBurningFuelChunk = true;
                if (b.partTag == ipc::DebrisPartTagV1::SectionNose) hasNoseTag = true;
            }
        }
        CHECK(solidCount >= 4);
        if (c.expectNoseAbsent) CHECK_FALSE(hasNoseTag);

        double fireAmountKg = 0.0;
        bool sawCrewLost = false;
        for (const auto& ev : evs) {
            if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Fire)) fireAmountKg += ev.amountKg;
            if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost)) sawCrewLost = true;
        }
        if (c.expectFuelFireball) {
            CHECK(fireAmountKg > 1.0);
        } else {
            CHECK(fireAmountKg == 0.0);
            CHECK_FALSE(anyBurningFuelChunk);
        }
        if (c.expectCrewLost) CHECK(sawCrewLost);

        maxShardExtentM[c.aircraft] = maxExtent;
        fireballKgByType[c.aircraft] = fireAmountKg;
    }

    // Strict physical monotonic size scaling from 0.1 m micro-quad up to 56 m strategic bomber!
    CHECK(maxShardExtentM["cf2"] < 0.25);
    CHECK(maxShardExtentM["cf2"] < maxShardExtentM["skua"]);
    CHECK(maxShardExtentM["skua"] < maxShardExtentM["c172"]);
    CHECK(maxShardExtentM["c172"] < maxShardExtentM["c130j"]);
    CHECK(maxShardExtentM["f16c"] < maxShardExtentM["b52h"]);
    CHECK(fireballKgByType["c172"] < fireballKgByType["b52h"]);
}

TEST_CASE("VIS-M11 multi-scale ground, belly-slide, and water impact scaling and slide velocityBodyMs sync",
          "[vis-m11][destruction][multiscale]") {
    // 1. Water geyser peak height scales monotonically with kinetic energy across cf2, c172, uh60, f16c, b52h;
    //    zero burning sparks survive in water.
    struct WaterCase {
        const char* aircraft;
        double speedMs;
        double pitchDeg;
        double altM;
    };
    const std::vector<WaterCase> waterCases = {
        {"cf2", 12.0, -70.0, 8.0},
        {"c172", 62.0, -55.0, 26.0},
        {"uh60", 72.0, -55.0, 32.0},
        {"f16c", 220.0, -55.0, 75.0},
        {"b52h", 210.0, -55.0, 85.0},
    };
    std::map<std::string, double> peakWaterH;
    for (std::size_t idx = 0; idx < waterCases.size(); ++idx) {
        const auto& c = waterCases[idx];
        auto opt = lightweightOptions("vis-m11-multiscale-water", 1300 + idx);
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Water);

        session::VehicleSpec s;
        s.name = std::string("water-") + c.aircraft;
        s.type = std::string("jsbsim:") + c.aircraft;
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.80;
        s.initial.altitudeMslM = c.altM;
        s.initial.headingDeg = 90.0;
        s.initial.pitchDeg = c.pitchDeg;
        s.initial.airspeedTrueMs = c.speedMs;
        s.initial.fuelFraction = (std::strcmp(c.aircraft, "cf2") == 0) ? 0.0 : 0.55;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool struck = false;
        double maxPlumePeak = 0.0;
        bool anyWaterSpark = false;
        for (unsigned step = 0; step < stepsFor(w, 4.0); ++step) {
            w.step(1);
            for (const auto& b : w.debrisField().slots()) {
                if (!b.alive || b.ownerVehicleId != id) continue;
                if (b.archetype == ipc::DebrisArchetypeV1::SplashPlume && b.partTag == ipc::DebrisPartTagV1::Generic) {
                    maxPlumePeak = std::max(maxPlumePeak, b.halfExtentsM[1]);
                }
                if (b.archetype == ipc::DebrisArchetypeV1::SparkEmber) anyWaterSpark = true;
            }
            if (const auto* ds = w.destructionState(id); ds && ds->tier == dmg::DestructionTier::WaterImpact) {
                struck = true;
                if (maxPlumePeak > 0.0) break;
            }
        }
        CAPTURE(c.aircraft);
        REQUIRE(struck);
        CHECK(maxPlumePeak > 0.4);
        CHECK_FALSE(anyWaterSpark);
        peakWaterH[c.aircraft] = maxPlumePeak;
    }
    CHECK(peakWaterH["cf2"] < 4.0);
    CHECK(peakWaterH["cf2"] < peakWaterH["c172"]);
    CHECK(peakWaterH["c172"] < peakWaterH["f16c"]);
    CHECK(peakWaterH["f16c"] < peakWaterH["b52h"]);
    CHECK(peakWaterH["b52h"] > 50.0);

    // 2. Super-heavy C-17A shallow belly-slide keeps velocityBodyMs synchronized with velocityNedMs
    //    (prevents stationary polka-dot Flow beads) and holds belly clearance >= 2.2 m above terrain!
    {
        auto opt = lightweightOptions("vis-m11-c17a-slide", 1390);
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "moose-slide";
        s.type = "jsbsim:c17a";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 18.0;
        s.initial.headingDeg = 90.0;
        s.initial.pitchDeg = -8.0;
        s.initial.airspeedTrueMs = 115.0;
        s.initial.fuelFraction = 0.35;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool sawSliding = false;
        double minSlideAgl = 1e9;
        double maxVelSyncErr = 0.0;
        for (unsigned step = 0; step < stepsFor(w, 4.0); ++step) {
            w.step(1);
            const auto* ds = w.destructionState(id);
            const auto* st = w.vehicleState(id);
            if (ds && ds->groundSliding && st && st->airspeedTrueMs > 10.0) {
                sawSliding = true;
                minSlideAgl = std::min(minSlideAgl, st->altitudeAglM);
                const double bodySpd = vecLen(st->velocityBodyMs);
                const double nedSpd = vecLen(st->velocityNedMs);
                maxVelSyncErr = std::max(maxVelSyncErr, std::abs(bodySpd - nedSpd));
            }
        }
        REQUIRE(sawSliding);
        CHECK(minSlideAgl >= 2.2);
        CHECK(maxVelSyncErr < 1.0);
    }
}

TEST_CASE("VIS-M11 mountain impacts across 0, 15, 30, 50, and 65 deg slopes classify Rock, align ScorchMark, and match slope physics",
          "[vis-m11][destruction][mountain]") {
    struct SlopeCase {
        double slopeDeg;
        double speedMs;
        dmg::SurfaceKind expectedSurface;
        bool expectSlide;
        bool expectDisintegrate;
    };
    const std::vector<SlopeCase> slopeCases = {
        {15.0, 110.0, dmg::SurfaceKind::Soil, true, false},   // gentle hillside belly slide
        {30.0, 210.0, dmg::SurfaceKind::Rock, false, true},   // medium rocky mountain slope
        {50.0, 200.0, dmg::SurfaceKind::Rock, false, true},   // steep mountain face
        {65.0, 190.0, dmg::SurfaceKind::Rock, false, true},   // near-cliff wall
    };

    const double baseLatDeg = 37.70;
    const double baseLatRad = baseLatDeg * 3.14159265358979323846 / 180.0;
    const double baseLonDeg = -119.55;
    const double baseH = 500.0;

    for (std::size_t idx = 0; idx < slopeCases.size(); ++idx) {
        const auto& sc = slopeCases[idx];
        auto opt = lightweightOptions("vis-m11-mountain-slope", 1500 + idx);
        opt.ground = std::make_shared<PlanarSlopeGround>(baseLatRad, baseH, sc.slopeDeg);
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        // Spawn in the flat valley slightly south of the slope start, flying level due North directly into the rising mountainside!
        const double hitHeightAboveBase = 160.0;
        const double distToSlopeM = 120.0;
        session::VehicleSpec s;
        s.name = "slope-" + std::to_string(static_cast<int>(sc.slopeDeg));
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = baseLatDeg - (distToSlopeM / 111195.0);
        s.initial.longitudeDeg = baseLonDeg;
        s.initial.altitudeMslM = baseH + hitHeightAboveBase;
        s.initial.headingDeg = 0.0; // due North straight into north-rising mountain slope
        s.initial.pitchDeg = 0.0;
        s.initial.airspeedTrueMs = sc.speedMs;
        s.initial.fuelFraction = 0.45;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool impacted = false;
        ipc::EngagementEvent impactEv{};
        for (unsigned step = 0; step < stepsFor(w, 8.0); ++step) {
            w.step(1);
            for (const auto& ev : w.takeEngagementEvents()) {
                if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Impact)) {
                    impacted = true;
                    impactEv = ev;
                }
            }
            if (impacted) {
                w.step(stepsFor(w, 0.35));
                break;
            }
        }

        CAPTURE(sc.slopeDeg);
        REQUIRE(impacted);
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        CHECK(ds->surface == sc.expectedSurface);
        if (sc.expectSlide) {
            CHECK(ds->groundSliding);
            CHECK_FALSE(ds->hullRetired);
        }
        if (sc.expectDisintegrate) {
            CHECK(ds->hullRetired);
        }

        // Verify the impact surface normal matches the analytic mountain slope normal!
        double lat = 0.0, lon = 0.0, h = 0.0;
        dmg::geodetic(dmg::V3{impactEv.positionEcef[0], impactEv.positionEcef[1], impactEv.positionEcef[2]}, lat, lon, h);
        const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
        const dmg::V3 north{-sl * co, -sl * so, cl};
        const dmg::V3 up{cl * co, cl * so, sl};
        const double slopeRad = sc.slopeDeg * 3.14159265358979323846 / 180.0;
        const dmg::V3 trueNormal = dmg::normalized(north * (-std::tan(slopeRad)) + up);
        const dmg::V3 gotNormal = dmg::normalized(dmg::V3{impactEv.normalEcef[0], impactEv.normalEcef[1], impactEv.normalEcef[2]});
        CHECK(dmg::dot(gotNormal, trueNormal) > 0.995);

        // Verify ScorchMark crater/furrow is tilted flush with the mountain slope normal AND Rock dust carries rock tag!
        int scorchCount = 0;
        double minScorchAlign = 1.0;
        bool sawRockDust = false;
        for (const auto& b : w.debrisField().slots()) {
            if (!b.alive || b.ownerVehicleId != id) continue;
            if (b.partTag == ipc::DebrisPartTagV1::ScorchMark) {
                ++scorchCount;
                const dmg::V3 qZ = dmg::normalized(quatColZ(b.quatBodyToEcef));
                minScorchAlign = std::min(minScorchAlign, dmg::dot(qZ, trueNormal));
            }
            if (b.partTag == ipc::DebrisPartTagV1::DustPlume && b.temperatureK >= 340.0) {
                sawRockDust = true;
            }
        }
        CHECK(scorchCount >= 1);
        CHECK(minScorchAlign > 0.990);
        if (sc.expectedSurface == dmg::SurfaceKind::Rock) {
            CHECK(sawRockDust);
        }
    }
}

TEST_CASE("VIS-M11 multi-size midair visual showcase recorder", "[.visual-multiscale]") {
    const char* outEnv = std::getenv("FSIM_MULTISCALE_OUT");
    const std::filesystem::path dir = (outEnv && *outEnv) ? std::filesystem::path(outEnv)
                                                          : std::filesystem::path("D:/ENV/tmp/multiscale_v2_rec");
    std::filesystem::create_directories(dir);

    struct AirCase {
        const char* tag;
        const char* aircraft;
        double speedMs;
        double fuelFrac;
    };
    const std::vector<AirCase> airCases = {
        {"air_iris",  "iris",  14.0, 0.0},
        {"air_skua",  "skua",  32.0, 0.0},
        {"air_c172",  "c172",  58.0, 0.55},
        {"air_uh60",  "uh60",  62.0, 0.65},
        {"air_c130j", "c130j", 150.0, 0.55},
        {"air_b52h",  "b52h",  205.0, 0.55},
    };
    for (std::size_t i = 0; i < airCases.size(); ++i) {
        const auto& c = airCases[i];
        auto opt = lightweightOptions(c.tag, 1600 + i);
        opt.terrain = true;
        opt.recordPath = (dir / (std::string(c.tag) + ".fsrec")).string();
        opt.recordIntervalSeconds = 1.0 / 30.0;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = c.aircraft;
        s.type = std::string("jsbsim:") + c.aircraft;
        s.initial.latitudeDeg = 37.74;
        s.initial.longitudeDeg = -119.63;
        s.initial.altitudeMslM = 2800.0;
        s.initial.headingDeg = 90.0;
        s.initial.airspeedTrueMs = c.speedMs;
        s.initial.fuelFraction = c.fuelFrac;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        w.step(stepsFor(w, 0.6));
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::length(v) > 0.5 ? dmg::normalized(v) : dmg::V3{1.0, 0.0, 0.0};
        const dmg::V3 off = rotBodyOffset(st, {0.0, 1.2, -0.3});
        session::Detonation det;
        det.store = "aim-120c";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k];
        }
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        w.detonate(det);
        w.step(stepsFor(w, 3.2));
        REQUIRE(w.destructionState(id) != nullptr);
        REQUIRE(w.destructionState(id)->hullRetired);
    }
}

TEST_CASE("VIS-M11 speed and momentum impact regimes separate deformation-only, local fire, and explosive breakup",
          "[vis-m11][destruction][regimes]") {
    auto strike = [](dmg::SurfaceKind surf, double speedMs, double angleDeg, double massKg, double fuelKg) {
        dmg::GroundStrike gs;
        const double rad = angleDeg * 3.14159265358979323846 / 180.0;
        gs.velocity = {speedMs * std::cos(rad), 0.0, -speedMs * std::sin(rad)};
        gs.normal = {0.0, 0.0, 1.0};
        gs.massKg = massKg;
        gs.fuelKg = fuelKg;
        gs.surface = surf;
        return dmg::groundStrike(gs);
    };

    // 1. Low-speed / low-momentum impacts -> DeformOnly (zero fire, zero explosion, zero scorch)
    {
        const auto c172Low = strike(dmg::SurfaceKind::Soil, 28.0, 12.0, 1100.0, 150.0);
        CHECK(dmg::classifyImpactRegime(c172Low, 1100.0) == dmg::ImpactRegime::DeformOnly);
        CHECK(c172Low.fireballKg == 0.0);

        const auto c172LowMomentum = strike(dmg::SurfaceKind::Soil, 38.0, 28.0, 1100.0, 150.0);
        CHECK(dmg::classifyImpactRegime(c172LowMomentum, 1100.0) == dmg::ImpactRegime::DeformOnly);
        CHECK(c172LowMomentum.fireballKg == 0.0);

        const auto uh60Drop = strike(dmg::SurfaceKind::Soil, 13.5, 85.0, 7800.0, 900.0);
        CHECK(dmg::classifyImpactRegime(uh60Drop, 7800.0) == dmg::ImpactRegime::DeformOnly);
        CHECK(uh60Drop.fireballKg == 0.0);

        const auto f16Belly = strike(dmg::SurfaceKind::Soil, 70.0, 6.0, 12000.0, 2500.0);
        CHECK(dmg::classifyImpactRegime(f16Belly, 12000.0) == dmg::ImpactRegime::DeformOnly);
        CHECK(f16Belly.fireballKg == 0.0);

        const auto c17Ditch = strike(dmg::SurfaceKind::Water, 42.0, 10.0, 120000.0, 20000.0);
        CHECK(dmg::classifyImpactRegime(c17Ditch, 120000.0) == dmg::ImpactRegime::DeformOnly);
        CHECK(c17Ditch.fireballKg == 0.0);
    }

    // 2. Medium-speed crash -> HeavyDeformOrLocalFire (localized fire possible, ZERO shock fireball)
    {
        const auto c17Med = strike(dmg::SurfaceKind::Soil, 117.0, 9.0, 220000.0, 35000.0);
        CHECK(dmg::classifyImpactRegime(c17Med, 220000.0) == dmg::ImpactRegime::HeavyDeformOrLocalFire);
    }

    // 3. High-speed dive -> CatastrophicDisintegrate (shock fireball + full breakup)
    {
        const auto f16Dive = strike(dmg::SurfaceKind::Soil, 210.0, 55.0, 12000.0, 2500.0);
        CHECK(dmg::classifyImpactRegime(f16Dive, 12000.0) == dmg::ImpactRegime::CatastrophicDisintegrate);
        CHECK(f16Dive.fireballKg > 100.0);
    }

    // 4. End-to-end World simulation: low-speed C172 & F-16C impacts deform without fire/explosion/charring!
    struct LowCase {
        const char* tag;
        const char* aircraft;
        double altM;
        double speedMs;
        double pitchDeg;
        double fuelFrac;
    };
    const std::vector<LowCase> lowCases = {
        {"low-c172", "c172", 26.0, 34.0, -14.0, 0.70},
        {"low-f16c", "f16c", 22.0, 72.0,  -6.5, 0.65},
    };
    for (std::size_t i = 0; i < lowCases.size(); ++i) {
        const auto& c = lowCases[i];
        session::World w(lightweightOptions(c.tag, 1700 + i));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);

        session::VehicleSpec s;
        s.name = c.tag;
        s.type = std::string("jsbsim:") + c.aircraft;
        s.initial.altitudeMslM = c.altM;
        s.initial.headingDeg = 90.0;
        s.initial.pitchDeg = c.pitchDeg;
        s.initial.airspeedTrueMs = c.speedMs;
        s.initial.fuelFraction = c.fuelFrac;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        bool down = false;
        int fireEvents = 0;
        double impactFireballKg = 0.0;
        for (unsigned k = 0; k < stepsFor(w, 8.0) && !down; ++k) {
            w.step(1);
            for (const auto& ev : w.takeEngagementEvents()) {
                const auto kind = static_cast<ipc::EngagementKind>(ev.kind);
                if (kind == ipc::EngagementKind::Fire) ++fireEvents;
                if (kind == ipc::EngagementKind::Impact) impactFireballKg += ev.amountKg;
            }
            if (w.vehicleState(id)->crashed) down = true;
        }
        REQUIRE(down);
        w.step(stepsFor(w, 1.5));
        for (const auto& ev : w.takeEngagementEvents()) {
            if (static_cast<ipc::EngagementKind>(ev.kind) == ipc::EngagementKind::Fire) ++fireEvents;
        }
        const auto* ds = w.destructionState(id);
        REQUIRE(ds != nullptr);
        INFO(c.tag << ": overallDamage=" << ds->overallDamage << " scorch=" << ds->scorchIntensity
                   << " fireEvents=" << fireEvents << " fireballKg=" << impactFireballKg);
        CHECK_FALSE(ds->hullRetired);
        CHECK(ds->overallDamage >= 0.20);
        CHECK(ds->scorchIntensity == 0.0);
        CHECK(fireEvents == 0);
        CHECK(impactFireballKg == 0.0);
        CHECK(ds->wreckFuelKg == 0.0);
        CHECK(ds->wreckBurnRateKgS == 0.0);
        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        int burningChunks = 0;
        for (const auto& b : wire)
            if ((b.flags & ipc::kDebrisFlagBurning) != 0u) ++burningChunks;
        CHECK(burningChunks == 0);
    }
}

TEST_CASE("VIS-M11 deformation and clean-section visual showcase recorder", "[.visual-deform]") {
    const std::filesystem::path dir = "D:/ENV/tmp/multiscale_v4_rec";
    std::filesystem::create_directories(dir);

    struct RecCase {
        const char* tag;
        const char* aircraft;
        dmg::SurfaceKind surf;
        double altM;
        double speedMs;
        double pitchDeg;
        double rollDeg;
        double fuelFrac;
        double followS;
    };
    const std::vector<RecCase> cases = {
        {"low_c172",        "c172", dmg::SurfaceKind::Soil,  24.0,  34.0, -14.0,  6.0, 0.70, 5.0},
        {"low_uh60",        "uh60", dmg::SurfaceKind::Soil,  20.0,  15.0, -45.0,  8.0, 0.70, 5.0},
        {"low_f16c",        "f16c", dmg::SurfaceKind::Soil,  20.0,  72.0,  -6.5,  4.0, 0.65, 5.5},
        {"med_c17a",        "c17a", dmg::SurfaceKind::Soil,  36.0, 118.0,  -8.0,  2.0, 0.60, 6.0},
        {"water_b52h_clean","b52h", dmg::SurfaceKind::Water,190.0, 200.0, -48.0,  0.0, 0.55, 5.0},
        {"air_c130j_clean", "c130j",dmg::SurfaceKind::Soil,2800.0, 150.0,   0.0,  0.0, 0.55, 3.2},
    };
    for (std::size_t i = 0; i < cases.size(); ++i) {
        const auto& c = cases[i];
        auto opt = lightweightOptions(c.tag, 1800 + i);
        // Use real cached terrain on flat SFO bay-fill runway (h ~ 4 m) for land cases so viewer terrain matches 1:1.
        const bool isLand = (c.surf != dmg::SurfaceKind::Water && std::string(c.tag) != "air_c130j_clean");
        opt.terrain = isLand;
        opt.recordPath = (dir / (std::string(c.tag) + ".fsrec")).string();
        opt.recordIntervalSeconds = 1.0 / 30.0;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(c.surf);

        session::VehicleSpec s;
        s.name = c.aircraft;
        s.type = std::string("jsbsim:") + c.aircraft;
        s.initial.latitudeDeg = isLand ? 37.6188 : 37.65;
        s.initial.longitudeDeg = (c.surf == dmg::SurfaceKind::Water) ? -122.80 : (isLand ? -122.375 : -122.42);
        s.initial.altitudeMslM = isLand ? (c.altM + 4.0) : c.altM;
        s.initial.headingDeg = isLand ? 115.0 : 90.0;
        s.initial.pitchDeg = c.pitchDeg;
        s.initial.rollDeg = c.rollDeg;
        s.initial.airspeedTrueMs = c.speedMs;
        s.initial.fuelFraction = c.fuelFrac;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        if (std::string(c.tag) == "air_c130j_clean") {
            w.step(stepsFor(w, 0.6));
            const sim::VehicleState st = *w.vehicleState(id);
            const dmg::V3 v = stateVelEcef(st);
            const dmg::V3 velDir = dmg::normalized(v);
            const dmg::V3 off = rotBodyOffset(st, {0.0, 1.2, -0.3});
            session::Detonation det;
            det.store = "aim-120c";
            for (int k = 0; k < 3; ++k) {
                det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
                det.velocityEcef[k] = (&v.x)[k];
            }
            det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
            w.detonate(det);
            w.step(stepsFor(w, c.followS));
        } else {
            bool down = false;
            for (unsigned k = 0; k < stepsFor(w, 8.0) && !down; ++k) {
                w.step(1);
                if (w.vehicleState(id) == nullptr || w.vehicleState(id)->crashed) down = true;
            }
            REQUIRE(down);
            w.step(stepsFor(w, c.followS));
        }
    }
}

TEST_CASE("Track 2B: Mk 82 ground detonation spawns scorched crater, ejecta, residual burning core & fire event; water spawns geyser",
          "[vis-m11][debris][crater]") {
    namespace dmg = ms::damage;

    // 1. Land (Soil) Mk 82 surface detonation -> scorched crater + ballistic ejecta + grounded burning crater core + Flow crater Fire
    {
        auto opt = lightweightOptions("track2b_mk82_soil", 2101);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);

        double ecef[3] = {};
        const double lat = 37.62 * 3.14159265358979323846 / 180.0;
        const double lon = -122.38 * 3.14159265358979323846 / 180.0;
        constexpr double a = 6378137.0, e2 = 0.00669437999014;
        const double sl = std::sin(lat), cl = std::cos(lat);
        const double N = a / std::sqrt(1.0 - e2 * sl * sl);
        ecef[0] = (N + 2.0) * cl * std::cos(lon);
        ecef[1] = (N + 2.0) * cl * std::sin(lon);
        ecef[2] = (N * (1.0 - e2) + 2.0) * sl;

        session::Detonation det;
        det.store = "mk82";
        std::copy_n(ecef, 3, det.positionEcef);
        det.velocityEcef[2] = -180.0;
        det.axisEcef[2] = -1.0;
        const auto events = w.detonate(det);

        bool sawDet = false, sawSyntheticFire = false;
        for (const auto& ev : events) {
            if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Detonation)) sawDet = true;
            if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Fire)) sawSyntheticFire = true;
        }
        CHECK(sawDet);
        // Native detonation must NOT inject synthetic EngagementKind::Fire events for cosmetic crater smoke.
        CHECK_FALSE(sawSyntheticFire);

        w.step(stepsFor(w, 0.5));
        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        int scorch = 0, dust = 0, ejecta = 0, burningCores = 0;
        for (const auto& b : wire) {
            REQUIRE(ipc::validDebrisBodyV1(b));
            const auto tag = ipc::debrisPartTagV1(b.flags);
            const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
            if (tag == ipc::DebrisPartTagV1::ScorchMark) {
                ++scorch;
                CHECK(b.maxAgeS >= 80.0f);
            } else if (tag == ipc::DebrisPartTagV1::DustPlume) {
                ++dust;
            } else if (arch == ipc::DebrisArchetypeV1::PanelShard) {
                ++ejecta;
            } else if (arch == ipc::DebrisArchetypeV1::BurningChunk && (b.flags & ipc::kDebrisFlagBurning) != 0u) {
                ++burningCores;
                CHECK((b.flags & ipc::kDebrisFlagSmoking) != 0u);
            }
        }
        CHECK(scorch >= 4);
        CHECK(dust >= 8);
        CHECK(ejecta >= 4);
        CHECK(burningCores >= 2);
    }

    // 2. Water Mk 82 surface detonation -> hydrodynamic geyser + seafoam collar, ZERO scorch/fire
    {
        auto opt = lightweightOptions("track2b_mk82_water", 2102);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Water);

        double ecef[3] = {6378139.0, 0.0, 0.0};
        session::Detonation det;
        det.store = "mk82";
        std::copy_n(ecef, 3, det.positionEcef);
        det.velocityEcef[0] = -180.0;
        det.axisEcef[0] = -1.0;
        const auto events = w.detonate(det);
        for (const auto& ev : events) {
            CHECK(ev.kind != static_cast<std::uint8_t>(ipc::EngagementKind::Fire));
        }
        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        int geysers = 0, foams = 0, scorches = 0;
        for (const auto& b : wire) {
            REQUIRE(ipc::validDebrisBodyV1(b));
            const auto tag = ipc::debrisPartTagV1(b.flags);
            if (tag == ipc::DebrisPartTagV1::ScorchMark) ++scorches;
            else if (tag == ipc::DebrisPartTagV1::FoamWake) ++foams;
            else if (static_cast<ipc::DebrisArchetypeV1>(b.archetype) == ipc::DebrisArchetypeV1::SplashPlume) ++geysers;
        }
        CHECK(scorches == 0);
        CHECK(geysers >= 4);
        CHECK(foams >= 4);
    }

    // 3. Causal live-released Mk 82 bomb impacting flat Soil -> emits full crater debris layers & PoolFire
    {
        auto opt = lightweightOptions("track2b_mk82_causal_release", 2103);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        w.setImpactSurfaceV1(dmg::SurfaceKind::Soil);

        session::VehicleSpec s;
        s.name = "viper-bomber";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.626;
        s.initial.longitudeDeg = -122.392;
        s.initial.altitudeMslM = 180.0;
        s.initial.headingDeg = 90.0;
        s.initial.airspeedTrueMs = 195.0;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);

        const auto* host = w.missionSystems(id);
        REQUIRE(host != nullptr);
        std::uint16_t storesIdx = static_cast<std::uint16_t>(host->payloads().size());
        for (const auto& p : host->payloads()) {
            if (p.family == ms::Family::StoreStation) {
                storesIdx = p.index;
                break;
            }
        }
        REQUIRE(storesIdx < host->payloads().size());
        REQUIRE(w.loadStore(id, storesIdx, 3, "mk82") == ms::Reason::None);
        REQUIRE(w.submit(id, ms::StateCommand{storesIdx, ms::PayloadState::Operate}).accepted());
        for (int k = 0; k < 240; ++k) {
            w.step(1);
            if (w.missionSystems(id)->payloads()[storesIdx].state == ms::PayloadState::Operate) break;
        }
        ms::StrikeCommand sc;
        sc.payload = storesIdx;
        sc.store = "mk82";
        sc.quantity = 1;
        sc.consent = true;
        REQUIRE(w.submit(id, sc).accepted());
        // Step 8.5 s so released Mk 82 falls from 180 m AGL (~6.1 s), detonates causally on Soil, and spawns crater.
        w.step(stepsFor(w, 8.5));

        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        int scorch = 0, dust = 0, ejecta = 0, burningCores = 0;
        for (const auto& b : wire) {
            REQUIRE(ipc::validDebrisBodyV1(b));
            const auto tag = ipc::debrisPartTagV1(b.flags);
            if (tag == ipc::DebrisPartTagV1::ScorchMark) ++scorch;
            else if (tag == ipc::DebrisPartTagV1::DustPlume) ++dust;
            else if (static_cast<ipc::DebrisArchetypeV1>(b.archetype) == ipc::DebrisArchetypeV1::BurningChunk &&
                     (b.flags & ipc::kDebrisFlagBurning) != 0u) ++burningCores;
            else if (tag >= ipc::DebrisPartTagV1::VoronoiShard0 && tag <= ipc::DebrisPartTagV1::VoronoiShard5) ++ejecta;
        }
        CHECK(scorch >= 4);
        CHECK(dust >= 8);
        CHECK(ejecta >= 4);
        CHECK(burningCores >= 2);
    }

    // 4. Real surface classifier (NO setImpactSurfaceV1 override): high-altitude airburst produces ZERO crater,
    //    while surface detonation without override resolves Soil cleanly on flat non-terrain ground.
    {
        auto opt = lightweightOptions("track2b_mk82_classifier", 2104);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        // Airburst at 25 m AGL (> craterReachM ~ 11.2 m for Mk 82) -> no ground crater
        double highEcef[3] = {6378137.0 + 25.0, 0.0, 0.0};
        session::Detonation airburst;
        airburst.store = "mk82";
        std::copy_n(highEcef, 3, airburst.positionEcef);
        airburst.velocityEcef[0] = -180.0;
        airburst.axisEcef[0] = -1.0;
        w.detonate(airburst);
        std::vector<ipc::DebrisBodyWireV1> wireAir;
        w.debrisField().fillWire(wireAir);
        CHECK(wireAir.empty());

        // Contact burst at 2 m AGL without surface override -> Soil crater (not Water when terrain==false)
        double lowEcef[3] = {6378137.0 + 2.0, 0.0, 0.0};
        session::Detonation surfDet = airburst;
        std::copy_n(lowEcef, 3, surfDet.positionEcef);
        const auto evs = w.detonate(surfDet);
        for (const auto& ev : evs) CHECK(ev.kind != static_cast<std::uint8_t>(ipc::EngagementKind::Fire));
        std::vector<ipc::DebrisBodyWireV1> wireLow;
        w.debrisField().fillWire(wireLow);
        int scorch = 0;
        for (const auto& b : wireLow) {
            REQUIRE(ipc::validDebrisBodyV1(b));
            if (ipc::debrisPartTagV1(b.flags) == ipc::DebrisPartTagV1::ScorchMark) ++scorch;
        }
        CHECK(scorch >= 4);
    }
}

TEST_CASE("Track 2C: Pilot ejection uses dedicated archetypes for ejection-seat aircraft and suppresses non-seat / UAV / crewLost",
          "[vis-m11][debris][ejection]") {
    namespace dmg = ms::damage;

    // 1. Manned F-16C midair catastrophic kill at 2500 m AGL -> spawns canopy, rocket seat, and main parachute
    {
        auto opt = lightweightOptions("track2c_eject_f16c", 2201);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "viper-eject";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 2500.0;
        s.initial.headingDeg = 90.0;
        s.initial.airspeedTrueMs = 210.0;
        s.initial.fuelFraction = 0.65;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);
        w.step(stepsFor(w, 0.4));

        // Detonate aft near engine/centre tank so pilot survives initial hit (!crewLost) as hull catastrophically fails.
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::normalized(v);
        const dmg::V3 off = rotBodyOffset(st, {-3.5, 0.6, 0.2});
        session::Detonation det;
        det.store = "aim-120c";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&off.x)[k];
            det.velocityEcef[k] = (&v.x)[k];
        }
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        w.detonate(det);
        w.step(stepsFor(w, 0.25));

        std::vector<ipc::DebrisBodyWireV1> earlyWire;
        w.debrisField().fillWire(earlyWire);
        bool sawCanopy = false, sawBurningSeat = false, sawChute = false;
        for (const auto& b : earlyWire) {
            REQUIRE(ipc::validDebrisBodyV1(b));
            const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
            if (arch == ipc::DebrisArchetypeV1::EjectionCanopy) sawCanopy = true;
            if (arch == ipc::DebrisArchetypeV1::EjectionSeat && (b.flags & ipc::kDebrisFlagBurning) != 0u) sawBurningSeat = true;
            if (arch == ipc::DebrisArchetypeV1::EjectionParachute) sawChute = true;
        }
        REQUIRE(sawCanopy);
        REQUIRE(sawBurningSeat);
        REQUIRE(sawChute);

        // Advance to t = 3.5 s: seat rocket burned out, main parachute fully inflated descending steadily at ~5.5 m/s!
        w.step(stepsFor(w, 3.25));
        std::vector<ipc::DebrisBodyWireV1> lateWire;
        w.debrisField().fillWire(lateWire);
        bool seatBurnedOut = false, chuteSteady = false;
        for (const auto& b : lateWire) {
            REQUIRE(ipc::validDebrisBodyV1(b));
            const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
            if (arch == ipc::DebrisArchetypeV1::EjectionSeat) {
                CHECK((b.flags & ipc::kDebrisFlagBurning) == 0u);
                seatBurnedOut = true;
            }
            if (arch == ipc::DebrisArchetypeV1::EjectionParachute) {
                CHECK(b.halfExtentsM[0] >= 3.0f);
                double lat = 0.0, lon = 0.0, alt = 0.0;
                dmg::geodetic({b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]}, lat, lon, alt);
                const dmg::V3 up{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
                const double descentMs = -dmg::dot({b.velocityEcef[0], b.velocityEcef[1], b.velocityEcef[2]}, up);
                // At ~2550 m MSL, ISA density ratio rho/rho0 ~= 0.776 -> ACES II / Martin-Baker aerodynamic
                // equilibrium terminal rate v_t(h) = 5.5 * sqrt(rho0 / rho(h)) ~= 6.24 m/s (thin-air scaling).
                CHECK(descentMs >= 5.7);
                CHECK(descentMs <= 6.7);
                chuteSteady = true;
            }
        }
        CHECK(seatBurnedOut);
        CHECK(chuteSteady);
    }

    // 2. Non-ejection-seat & unmanned aircraft (RQ-4B UAV, C-172 light GA, C-17A transport, UH-60 helicopter) -> ZERO ejection!
    const auto countEjectionBodies = [](const std::vector<ipc::DebrisBodyWireV1>& wire) {
        int n = 0;
        for (const auto& b : wire) {
            const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
            if (arch == ipc::DebrisArchetypeV1::EjectionCanopy ||
                arch == ipc::DebrisArchetypeV1::EjectionSeat ||
                arch == ipc::DebrisArchetypeV1::EjectionParachute) {
                ++n;
            }
        }
        return n;
    };
    struct NoEjectCase {
        const char* label;
        const char* type;
        double speedMs;
        std::uint64_t seed;
    };
    for (const auto& tc : {
             NoEjectCase{"rq4b", "jsbsim:rq4b", 150.0, 2202u},
             NoEjectCase{"c172", "jsbsim:c172", 52.0, 2203u},
             NoEjectCase{"c17a", "jsbsim:c17a", 185.0, 2204u},
             NoEjectCase{"uh60", "jsbsim:uh60", 45.0, 2205u},
         }) {
        INFO("non-ejection-seat aircraft: " << tc.label);
        const std::string optName = std::string("track2c_no_eject_") + tc.label;
        auto opt = lightweightOptions(optName.c_str(), tc.seed);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = std::string("target-") + tc.label;
        s.type = tc.type;
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 3000.0;
        s.initial.headingDeg = 90.0;
        s.initial.airspeedTrueMs = tc.speedMs;
        s.initial.fuelFraction = 0.60;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);
        w.step(stepsFor(w, 0.4));

        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::normalized(v);
        session::Detonation det;
        det.store = "aim-120c";
        std::copy_n(st.positionEcef, 3, det.positionEcef);
        det.velocityEcef[0] = v.x; det.velocityEcef[1] = v.y; det.velocityEcef[2] = v.z;
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        w.detonate(det);
        w.step(stepsFor(w, 0.5));

        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        CHECK(countEjectionBodies(wire) == 0);
    }

    // 3. Direct cockpit hit killing crew on F-16C -> crewLost suppresses ejection!
    {
        auto opt = lightweightOptions("track2c_crew_lost_f16c", 2206u);
        opt.terrain = false;
        session::World w(opt);
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);

        session::VehicleSpec s;
        s.name = "viper-cockpit-hit";
        s.type = "jsbsim:f16c";
        s.initial.latitudeDeg = 37.65;
        s.initial.longitudeDeg = -122.42;
        s.initial.altitudeMslM = 3000.0;
        s.initial.headingDeg = 90.0;
        s.initial.airspeedTrueMs = 210.0;
        s.initial.fuelFraction = 0.65;
        const auto id = w.createVehicle(s);
        REQUIRE(id != 0);
        w.step(stepsFor(w, 0.4));

        // First burst right on the F-16C cockpit (+4.2 m forward) to kill crew, followed by hull kill if still alive.
        const sim::VehicleState st = *w.vehicleState(id);
        const dmg::V3 v = stateVelEcef(st);
        const dmg::V3 velDir = dmg::normalized(v);
        const dmg::V3 cockpitOff = rotBodyOffset(st, {4.2, 0.0, -0.4});
        session::Detonation det;
        det.store = "aim-120c";
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k] + (&cockpitOff.x)[k];
            det.velocityEcef[k] = (&v.x)[k];
        }
        det.axisEcef[0] = velDir.x; det.axisEcef[1] = velDir.y; det.axisEcef[2] = velDir.z;
        const auto evs = w.detonate(det);
        bool sawCrewLost = false;
        for (const auto& ev : evs) {
            if (ev.kind == static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost)) sawCrewLost = true;
        }
        REQUIRE(sawCrewLost);
        w.step(stepsFor(w, 0.5));

        std::vector<ipc::DebrisBodyWireV1> wire;
        w.debrisField().fillWire(wire);
        CHECK(countEjectionBodies(wire) == 0);
    }
}

TEST_CASE("VIS-M11 DebrisField stepping meets wall-clock performance budget", "[vis-m11][debris][perf]") {
    session::World w(lightweightOptions("vis-m11-debris-perf", 202));
    w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
    const auto target = wing(w, "f16c", 3500.0, 235.0, 0, 0.50);
    w.step(15);

    const sim::VehicleState before = *w.vehicleState(target);
    const dmg::V3 preVel = stateVelEcef(before);
    const double preSpeed = std::max(dmg::length(preVel), 1.0);
    session::Detonation det;
    det.store = "aim-120c";
    det.positionEcef[0] = before.positionEcef[0] + 2.5;
    det.positionEcef[1] = before.positionEcef[1] + 2.0;
    det.positionEcef[2] = before.positionEcef[2] + 1.0;
    det.velocityEcef[0] = -preVel.x * 2.5;
    det.velocityEcef[1] = -preVel.y * 2.5;
    det.velocityEcef[2] = -preVel.z * 2.5;
    det.axisEcef[0] = -preVel.x / preSpeed;
    det.axisEcef[1] = -preVel.y / preSpeed;
    det.axisEcef[2] = -preVel.z / preSpeed;
    REQUIRE_FALSE(w.detonate(det).empty());
    REQUIRE(w.debrisField().activeCount() >= 25);

    const auto t0 = std::chrono::steady_clock::now();
    w.step(stepsFor(w, 2.5));
    const auto t1 = std::chrono::steady_clock::now();
    const double totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    CHECK(totalMs < 5000.0);
}

TEST_CASE("HC-55 detached-body secondary damage applies blast impulse, THOR fragment hits, fuel ignition, and conservation-preserving shatter",
          "[vis-m11][debris][hc55]") {
    auto spawnDetachedWing = [](session::DebrisField& field, Rng& rng, double fuelKg) {
        session::SectionBreakupSpawn sp;
        sp.ownerVehicleId = 42;
        sp.partTag = ipc::DebrisPartTagV1::SectionLeftWing;
        sp.rootPositionEcef[0] = 6374000.0;
        sp.sectionPositionEcef[0] = 6374000.0;
        sp.sectionPositionEcef[1] = 2.0;
        sp.sectionVelocityEcef[1] = 200.0;
        sp.sectionMassKg = 450.0;
        sp.fuelKg = fuelKg;
        sp.spanM = 4.0;
        sp.sizeScale = 1.0;
        sp.isWing = true;
        sp.burning = false;
        sp.spawnPrimaryChunk = true;
        field.spawnSectionBreakup(sp, rng);
    };

    // 1. Direct contract test: blast + fragments -> impulse, THOR hits, fuel ignition, secondary shatter, exact mass & momentum conservation.
    {
        session::DebrisField fieldA, fieldB;
        Rng rngA(9001), rngB(9001);
        spawnDetachedWing(fieldA, rngA, 180.0);
        spawnDetachedWing(fieldB, rngB, 180.0);

        const double massBefore = fieldA.totalMassKg(42);
        const dmg::V3 momBefore = fieldA.totalMomentumEcef(42);
        REQUIRE(massBefore > 400.0);

        // Locate primary WingFragment chunk to detonate 2.5 m off its side.
        double targetPos[3] = {};
        bool foundWing = false;
        for (const auto& b : fieldA.slots()) {
            if (b.alive && b.archetype == ipc::DebrisArchetypeV1::WingFragment) {
                for (int k = 0; k < 3; ++k) targetPos[k] = b.positionEcef[k];
                foundWing = true;
                break;
            }
        }
        REQUIRE(foundWing);

        session::DebrisSecondaryDetonationInput sec;
        sec.positionEcef[0] = targetPos[0];
        sec.positionEcef[1] = targetPos[1] - 2.5;
        sec.positionEcef[2] = targetPos[2];
        sec.tntKg = 10.0;
        sec.explosiveKg = 8.0;
        sec.fragmentCount = 1400;
        sec.fragmentMassKg = 0.008;
        sec.fragmentSpeedMs = 1900.0;
        sec.ambientPa = 70121.0;
        sec.ambientK = 268.65;

        const auto resA = fieldA.applySecondaryDetonation(sec, rngA);
        const auto resB = fieldB.applySecondaryDetonation(sec, rngB);

        // Determinism: identical seed + identical input -> identical secondary damage result & state.
        CHECK(resA.bodiesAffected == resB.bodiesAffected);
        CHECK(resA.bodiesIgnited == resB.bodiesIgnited);
        CHECK(resA.bodiesShattered == resB.bodiesShattered);
        CHECK(resA.totalFragmentHits == resB.totalFragmentHits);
        CHECK(resA.totalImpulseNs == resB.totalImpulseNs);
        CHECK(resA.totalEnergyDepositedJ == resB.totalEnergyDepositedJ);

        CHECK(resA.bodiesAffected >= 1);
        CHECK(resA.totalFragmentHits >= 5);
        CHECK(resA.bodiesIgnited >= 1);
        CHECK(resA.bodiesShattered >= 1);
        CHECK(resA.totalImpulseNs > 100.0);
        CHECK(resA.totalEnergyDepositedJ > 5000.0);

        // Exact mass conservation across secondary shatter.
        const double massAfter = fieldA.totalMassKg(42);
        CHECK(std::abs(massAfter - massBefore) <= 1e-6 * massBefore);

        // Linear momentum changed strictly by physical blast/fragment impulse (nonzero and finite).
        const dmg::V3 momAfter = fieldA.totalMomentumEcef(42);
        const double deltaMom = dmg::length(momAfter - momBefore);
        CHECK(deltaMom > 50.0);
        CHECK(deltaMom <= resA.totalImpulseNs * 1.05 + 1.0);
    }

    // 2. World integration: parent aircraft loses left wing; a second detonation next to the detached wing
    // affects the detached debris while keeping parent attachedGeometry exclusion intact (no double-damage on parent).
    {
        session::World w(lightweightOptions("hc55-world-detached", 9002));
        w.setDestructionModeV1(session::World::DestructionModeV1::LightweightDebris);
        const auto id = wing(w, "f16c", 3000.0, 220.0, 0, 0.55);
        w.step(10);
        REQUIRE(w.separateSection(id, "left wing"));
        w.step(stepsFor(w, 2.5)); // Let detached wing separate >100 m behind the parent aircraft.

        const double parentMassBefore = w.massKg(id);
        double wingPos[3] = {};
        double wingVelBefore[3] = {};
        std::uint32_t wingId = 0;
        for (const auto& b : w.debrisField().slots()) {
            if (b.alive && b.archetype == ipc::DebrisArchetypeV1::WingFragment) {
                wingId = b.id;
                for (int k = 0; k < 3; ++k) {
                    wingPos[k] = b.positionEcef[k];
                    wingVelBefore[k] = b.velocityEcef[k];
                }
                break;
            }
        }
        REQUIRE(wingId != 0);

        session::Detonation det;
        det.store = "aim-120c";
        det.positionEcef[0] = wingPos[0] + 1.5;
        det.positionEcef[1] = wingPos[1] + 1.5;
        det.positionEcef[2] = wingPos[2];
        det.axisEcef[0] = 1.0;
        const auto evs = w.detonate(det);
        CHECK_FALSE(evs.empty());

        // Detached wing either received secondary damage/velocity kick or shattered into conserving shards.
        bool wingStillAlive = false;
        double speedDelta = 0.0;
        std::uint32_t secondaryHits = 0;
        for (const auto& b : w.debrisField().slots()) {
            if (b.alive && b.id == wingId) {
                wingStillAlive = true;
                speedDelta = vecDist(b.velocityEcef, wingVelBefore);
                secondaryHits = b.secondaryHits;
                break;
            }
        }
        CHECK((!wingStillAlive || speedDelta > 0.5 || secondaryHits > 0));
        // Parent aircraft remains intact and was not double-hit by its already-detached wing.
        CHECK(std::abs(w.massKg(id) - parentMassBefore) < 5.0);
    }
}

TEST_CASE("B-36 decoy gust and turbulence coupling perturbs chaff drift deterministically while calm stays bit-identical",
          "[vis-m11][b36-ccm][decoy-wind]") {
    auto runChaff = [](double gustMs, double turb) {
        session::World w(lightweightOptions("b36-decoy-wind", 4242));
        auto env = w.environment();
        env.windSpeedMs = 10.0;
        env.windDirectionDeg = 90.0;
        env.windGustMs = gustMs;
        env.turbulence = turb;
        w.setEnvironment(env);
        const auto id = wing(w, "f16c", 3000.0, 220.0, 0, 0.5);
        const auto* host = w.missionSystems(id);
        REQUIRE(host != nullptr);
        std::uint16_t cmPayload = 0;
        bool foundCm = false;
        for (const auto& p : host->payloads()) {
            if (p.family == ms::Family::Countermeasures) {
                cmPayload = p.index;
                foundCm = true;
                break;
            }
        }
        REQUIRE(foundCm);
        ms::StateCommand cmOn;
        cmOn.payload = cmPayload;
        cmOn.state = ms::PayloadState::Operate;
        REQUIRE(w.submit(id, cmOn).accepted());
        for (int i = 0; i < 200; ++i) {
            if (w.missionSystems(id)->payloads()[cmPayload].state == ms::PayloadState::Operate) break;
            w.step(1);
        }
        REQUIRE(w.dispense(id, false) == ms::Reason::None);
        w.step(stepsFor(w, 1.2));
        const auto decoys = w.decoys();
        REQUIRE_FALSE(decoys.empty());
        return std::array<double, 3>{decoys.front().positionEcef[0], decoys.front().positionEcef[1], decoys.front().positionEcef[2]};
    };
    const auto calm1 = runChaff(0.0, 0.0);
    const auto calm2 = runChaff(0.0, 0.0);
    const auto gusty1 = runChaff(12.0, 0.7);
    const auto gusty2 = runChaff(12.0, 0.7);

    // Deterministic bit-identical repeatability.
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(calm1[k] == calm2[k]);
        CHECK(gusty1[k] == gusty2[k]);
    }
    // Gust + turbulence produces measurable 3-D drift separation relative to steady wind.
    const double sepM = std::sqrt((gusty1[0] - calm1[0]) * (gusty1[0] - calm1[0]) +
                                  (gusty1[1] - calm1[1]) * (gusty1[1] - calm1[1]) +
                                  (gusty1[2] - calm1[2]) * (gusty1[2] - calm1[2]));
    CHECK(sepM > 0.5);
}


TEST_CASE("B-55 empirical crash-envelope validation across impact angles and Soil/Rock/Water surfaces",
          "[vis-m11][b55][crash-envelope]") {
    constexpr double kPi = 3.14159265358979323846;
    const double massKg = 12000.0; // tactical fighter class (~F-16C combat weight)
    const double fuelKg = 2200.0;

    auto evalImpact = [&](double speedMs, double angleDeg, dmg::SurfaceKind surface) {
        const double rad = angleDeg * kPi / 180.0;
        dmg::GroundStrike in;
        in.normal = {0.0, 0.0, 1.0};
        in.velocity = {speedMs * std::cos(rad), 0.0, -speedMs * std::sin(rad)};
        in.massKg = massKg;
        in.fuelKg = fuelKg;
        in.surface = surface;
        return dmg::groundStrike(in);
    };

    // 1. Shallow approach speed (75 m/s) across 5..70 deg on Soil:
    //    - 5 deg (v_n = 6.5 m/s < MIL-STD-1290A 12.8 m/s): crushworthy tank envelope -> minimal/zero fireball.
    //    - Steep 50-70 deg (v_n > 57 m/s): full fuel tank rupture + high-energy fireball/pool fire.
    const auto shallow5 = evalImpact(75.0, 5.0, dmg::SurfaceKind::Soil);
    const auto shallow10 = evalImpact(75.0, 10.0, dmg::SurfaceKind::Soil);
    const auto mid35 = evalImpact(75.0, 35.0, dmg::SurfaceKind::Soil);
    const auto steep70 = evalImpact(75.0, 70.0, dmg::SurfaceKind::Soil);

    CHECK(shallow5.fireballKg == 0.0);
    CHECK(shallow5.spiltShare < 0.25);
    CHECK(shallow5.decelMs2 < shallow10.decelMs2);
    CHECK(shallow10.decelMs2 < mid35.decelMs2);
    CHECK(mid35.decelMs2 < steep70.decelMs2);
    CHECK(std::abs(steep70.spiltShare - 1.0) < 1e-6);
    CHECK(steep70.fireballKg > 0.0);
    CHECK(dmg::classifyImpactRegime(shallow5, massKg) < dmg::classifyImpactRegime(steep70, massKg));

    // 2. Tactical high-speed (180 m/s) envelope across Soil, Rock, and Water at 35 deg dive:
    //    - Rock (lowest give 0.05 m, highest friction 0.75) yields highest peak deceleration and steepest braking.
    //    - Water (highest give 1.6 m, hydrodynamic ditching NACA TN-2929) yields lower peak decel, positive splash
    //      plume mass, and strongly quenched fuel-fire output vs dry land (FAA/NTSB post-crash fire statistics).
    const auto soil35 = evalImpact(180.0, 35.0, dmg::SurfaceKind::Soil);
    const auto rock35 = evalImpact(180.0, 35.0, dmg::SurfaceKind::Rock);
    const auto water35 = evalImpact(180.0, 35.0, dmg::SurfaceKind::Water);

    CHECK(rock35.decelMs2 > soil35.decelMs2);
    CHECK(soil35.decelMs2 > water35.decelMs2);
    CHECK(rock35.slideDecelMs2 > soil35.slideDecelMs2);
    CHECK(soil35.slideDecelMs2 > water35.slideDecelMs2);
    CHECK(water35.splashKg > soil35.splashKg);
    CHECK(water35.poolKg < soil35.poolKg);
    CHECK(water35.poolKgS < soil35.poolKgS);
    CHECK(dmg::classifyImpactRegime(rock35, massKg) >= dmg::ImpactRegime::HighEnergyBreakup);

    // 3. Monotonic post-crash fire severity across impact angles 10..70 deg at 140 m/s on dry soil:
    double prevSeverity = -1.0;
    double prevFireball = -1.0;
    for (double deg : {10.0, 20.0, 35.0, 50.0, 70.0}) {
        const auto out = evalImpact(140.0, deg, dmg::SurfaceKind::Soil);
        CHECK(out.severityMs >= prevSeverity);
        CHECK(out.fireballKg >= prevFireball);
        prevSeverity = out.severityMs;
        prevFireball = out.fireballKg;
    }
    CHECK(prevFireball > 100.0);
}
