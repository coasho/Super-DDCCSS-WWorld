#pragma once

// Lightweight deterministic 6-DOF tumbling rigid-body debris & crash physics pool (VIS-M11).
// Owned by session::World; uses Jolt Physics (MIT, cross-platform deterministic) for real
// 6-DOF terrain-contact rigid-body collision, tumbling, bouncing, rolling, and sliding of
// aircraft structural sections, Voronoi hull shards, and ground-wreck fuselages without
// spawning heavyweight JSBSim child vehicles.

#include "contracts/world_stream/DebrisLayoutV1.h"
#include "fsim/Carrier.h"
#include "fsim/EnvironmentState.h"
#include "fsim/Rng.h"
#include "simulation/flight/GroundProvider.h"
#include "simulation/mission_systems/damage/Damage.h"
#include "simulation/mission_systems/damage/Destruction.h"
#include "simulation/mission_systems/damage/Impact.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace fsim::session {

struct DebrisBody {
    std::uint32_t id = 0;
    std::uint32_t ownerVehicleId = 0;
    ipc::DebrisArchetypeV1 archetype = ipc::DebrisArchetypeV1::PanelShard;
    ipc::DebrisPartTagV1 partTag = ipc::DebrisPartTagV1::Generic;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double quatBodyToEcef[4] = {0.0, 0.0, 0.0, 1.0}; ///< unit quaternion [x, y, z, w]
    double omegaBodyRadS[3] = {};
    double massKg = 5.0;
    double areaM2 = 0.25;
    double halfExtentsM[3] = {0.5, 0.4, 0.06};
    double temperatureK = 300.0;
    double fuelRemainingKg = 0.0;
    double burnRateKgS = 0.0;
    double smokeIntensity = 0.0;
    double ageS = 0.0;
    double maxAgeS = 35.0;
    double waveWakeTimerS = 0.0;
    double structuralIntegrity = 1.0;    ///< HC-55 detached-body remaining structural integrity [0, 1]
    double secondaryDamageEnergyJ = 0.0; ///< HC-55 cumulative secondary blast/fragment energy absorbed (J)
    std::uint32_t secondaryHits = 0;     ///< HC-55 cumulative secondary warhead fragment strikes
    std::uint32_t joltBodyId = 0xFFFFFFFFu;
    /// Internal ACES II / MIL-S-9479 ejection seat rail/STAPAC thrust unit vector in ECEF and mode state (non-wire).
    double ejectThrustDirEcef[3] = {0.0, 0.0, 0.0};
    double mainDeployAgeS = -1.0;        ///< >= 0 once main recovery parachute deployment begins
    std::uint8_t ejectionMode = 0;       ///< 1: <250 KEAS & <15k ft; 2: >=250 KEAS & <15k ft; 3: >=15k ft MSL
    /// Moving 6-DOF carrier flight-deck coupling (internal simulation state; frozen 104-byte wire contract unchanged).
    effects::CarrierId attachedCarrierId = effects::kNoCarrier;
    double shipLocalPosM[3] = {};
    double shipLocalVelMs[3] = {};
    double shipLocalQuat[4] = {0.0, 0.0, 0.0, 1.0};
    bool onCarrierDeck = false;
    bool burning = false;
    bool grounded = false;
    bool inWater = false;
    bool shattered = false;              ///< HC-55 true once structural chunk underwent secondary shatter
    bool alive = false;
};

struct SectionBreakupSpawn {
    std::uint32_t ownerVehicleId = 0;
    ipc::DebrisPartTagV1 partTag = ipc::DebrisPartTagV1::Generic;
    double rootPositionEcef[3] = {};
    double sectionPositionEcef[3] = {};
    double sectionVelocityEcef[3] = {};
    double rotationBodyToEcef[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double angularRateBodyRadS[3] = {};
    double sectionMassKg = 200.0;
    double fuelKg = 0.0;
    double spanM = 3.0;
    double sizeScale = 1.0;
    ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
    bool isWing = false;
    bool burning = false;
    bool spawnPrimaryChunk = true; ///< true in LightweightDebris mode (replaces jsbsim:<piece>); false spawns fracture shards only
};

struct CatastrophicSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double rotationBodyToEcef[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double angularRateBodyRadS[3] = {};
    double airframeMassKg = 8000.0;
    double remainingFuelKg = 1000.0;
    double explosionTntKg = 15.0;
    double radiusM = 7.0;
    double sizeScale = 1.0;
    double massScale = 1.0;
    /// Actual aircraft section offsets in body axes [nose, centre, left-wing, right-wing, tail] (m).
    /// Zero-initialized falls back to representative fighter proportions.
    double sectionOffsetsBodyM[5][3] = {};
    double sectionHalfExtentsM[5][3] = {};
    bool hasSectionOffsets = false;
    bool hasSectionHalfExtents = false;
    /// Bitmask of sections actually present in the aircraft GLB (0 for unsectioned rotorcraft/multirotors).
    std::uint8_t availableSectionsMask = 0x1Fu;
    /// Bitmask of sections already detached earlier in Grade 3 StructuralBreakup (never duplicated!):
    /// bit 0=nose, 1=centre, 2=left wing, 3=right wing, 4=tail.
    std::uint8_t alreadySeparatedMask = 0;
};

struct HitBurstSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double exitDirEcef[3] = {0.0, 0.0, 1.0};
    double sizeScale = 1.0;
    int fragmentsStriking = 1;
    int panelsTorn = 0;
    ms::damage::DamageGrade grade = ms::damage::DamageGrade::LightPerforation;
    bool fiery = false;
    bool isGunHit = false;
};

struct DamageEmberSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double intensity = 1.0; ///< 0..1 scaled by active fire rate
    double sizeScale = 1.0;
};

struct ImpactCloudSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double afterVelocityEcef[3] = {};
    double incomingVelocityEcef[3] = {};
    double normalEcef[3] = {0.0, 0.0, 1.0};
    double rotationBodyToEcef[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double sectionOffsetsBodyM[5][3] = {};
    double sectionHalfExtentsM[5][3] = {};
    bool hasSectionOffsets = false;
    bool hasSectionHalfExtents = false;
    std::uint8_t availableSectionsMask = 0x1Fu;
    double massKg = 8000.0;
    double fireballKg = 0.0;
    double poolKg = 0.0;
    double sizeScale = 1.0;
    double massScale = 1.0;
    ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
    const effects::CarrierState* carrier = nullptr; ///< non-null when impact occurs on a moving carrier steel structure
    bool isSteelDeck = false;                       ///< HY-100 steel flight deck: zero soil/rock dust, deck-coupled scorch & fire cores
    bool hullDisintegrated = false;
    bool deformOnly = false;
    /// Bitmask of sections already spawned via separated(): bit 0=nose, 1=centre, 2=left-wing, 3=right-wing, 4=tail.
    std::uint8_t alreadySeparatedMask = 0;
};

struct GroundWreckSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double normalEcef[3] = {0.0, 0.0, 0.0}; ///< terrain surface normal in ECEF (zero falls back to local zenith)
    double rotationBodyToEcef[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double halfExtentsM[3] = {5.5, 1.35, 1.35}; ///< fuselage collider box resting ON TOP OF terrain
    double massKg = 8500.0;
    double bankKickDeg = 18.0; ///< initial asymmetric crash roll/yaw tumble kick
    ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
};

struct SlideSparkSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double normalEcef[3] = {0.0, 0.0, 1.0};
    double sizeScale = 1.0;
    double massKg = 8500.0;
    ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
    const effects::CarrierState* carrier = nullptr; ///< non-null when sliding on a moving carrier deck
    bool isSteelDeck = false;
    bool suppressSparks = false;
    bool burning = false;
};

struct ScrapeSparkSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double normalEcef[3] = {0.0, 0.0, 1.0};
    double frictionPowerW = 0.0;  ///< Instantaneous metallic friction power (mu * F_N * v_t) or collision energy scale
    double tangentSpeedMs = 0.0;
    double sizeScale = 1.0;
    bool wetSurface = false;
    bool spawnMetalFlakes = false; ///< True on severe wingtip/tailstrike or mid-air metal-on-metal shear
};

struct MunitionCraterSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double normalEcef[3] = {0.0, 0.0, 1.0};
    double incomingVelocityEcef[3] = {};
    double tntKg = 89.0;
    ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
};

struct PilotEjectionSpawn {
    std::uint32_t ownerVehicleId = 0;
    double positionEcef[3] = {};
    double velocityEcef[3] = {};
    double rotationBodyToEcef[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double cockpitOffsetBodyM[3] = {2.5, 0.0, -0.5};
};

/// HC-55 Detached-Body Secondary Damage Contract input:
/// deterministic secondary blast wave + fragment interception on live solid
/// structural bodies in DebrisField, without touching attached parent airframes.
struct DebrisSecondaryDetonationInput {
    double positionEcef[3] = {};
    double tntKg = 0.0;
    double explosiveKg = 0.0;
    int fragmentCount = 0;
    double fragmentMassKg = 0.0;
    double fragmentAreaM2 = 0.0;
    double fragmentSpeedMs = 0.0;
    double ambientPa = 101325.0;
    double ambientK = 288.15;
    std::uint32_t maxBodyId = 0; ///< If nonzero, only bodies with id <= maxBodyId (pre-existing) are eligible.
};

struct DebrisSecondaryDetonationResult {
    std::uint32_t bodiesAffected = 0;
    std::uint32_t bodiesIgnited = 0;
    std::uint32_t bodiesShattered = 0;
    std::uint32_t totalFragmentHits = 0;
    double totalImpulseNs = 0.0;
    double totalEnergyDepositedJ = 0.0;
};

class DebrisField {
public:
    static constexpr std::size_t kMaxBodies = ipc::kMaxDebrisV1;

    DebrisField();
    ~DebrisField();
    DebrisField(const DebrisField&) = delete;
    DebrisField& operator=(const DebrisField&) = delete;

    void clear() noexcept;
    std::size_t activeCount() const noexcept { return activeCount_; }
    std::uint32_t lastAllocatedId() const noexcept { return nextId_ > 1 ? nextId_ - 1 : 0; }
    const std::array<DebrisBody, kMaxBodies>& slots() const noexcept { return bodies_; }

    /// Spawn a departing structural assembly + ragged fracture shards at a section break.
    void spawnSectionBreakup(const SectionBreakupSpawn& in, Rng& rng);

    /// Spawn a catastrophic mid-air disintegration cloud conserving total linear momentum.
    void spawnCatastrophicKill(const CatastrophicSpawn& in, Rng& rng);

    /// Spawn ground-impact debris/dust/sparks or water-impact hydrodynamic geyser, foam wake & skipping wreckage.
    void spawnImpactCloud(const ImpactCloudSpawn& in, Rng& rng);

    /// Spawn continuous scrape sparks, billowing dust clouds, and charred ground skid marks during belly-slide.
    void spawnSlideSparks(const SlideSparkSpawn& in, Rng& rng);

    /// Spawn directional metallic sparks and optional sheared aluminum flakes for tailstrike, wingtip scrape, or mid-air collision.
    void spawnScrapeSparks(const ScrapeSparkSpawn& in, Rng& rng);

    /// Spawn a localized burst of metallic skin-perforation sparks & tiny aluminium flakes on non-catastrophic hits (Grade 1-3).
    void spawnHitBurst(const HitBurstSpawn& in, Rng& rng);

    /// Spawn periodic glowing embers trailing behind an in-flight burning engine or fuel bay (Grade 2-3).
    void spawnDamageEmbers(const DamageEmberSpawn& in, Rng& rng);

    /// Spawn a persistent terrain blast crater, ballistic soil/rock/casing ejecta & residual burning crater core
    /// (or hydrodynamic water geyser + expanding seafoam collar over water) for a surface-detonating munition (B-59).
    void spawnMunitionCrater(const MunitionCraterSpawn& in, Rng& rng);

    /// Spawn a 3-body pilot ejection sequence (jettisoned canopy, rocket-boosted ejection seat, and drogue->main
    /// parachute + pilot descending at ~5.5 m/s) for a manned aircraft suffering midair destruction (VIS-M11).
    void spawnPilotEjection(const PilotEjectionSpawn& in, Rng& rng);

    /// Apply secondary warhead blast impulse, THOR fragment interception, fuel ignition, and
    /// mass/momentum-conserving secondary shatter to live detached rigid-body debris (HC-55).
    DebrisSecondaryDetonationResult applySecondaryDetonation(const DebrisSecondaryDetonationInput& in, Rng& rng);

    /// Register a real JoltPhysics 6-DOF dynamic rigid body for a surviving ground-wreck fuselage resting on terrain.
    /// Returns an opaque handle (0 on failure) queried each step via queryGroundWreck().
    std::uint32_t spawnGroundWreck(const GroundWreckSpawn& in, const sim::GroundProvider* ground, Rng& rng);

    /// Query the live JoltPhysics pose & velocity of a registered ground-wreck fuselage in ECEF/body axes.
    bool queryGroundWreck(std::uint32_t handle, double posEcef[3], double velEcef[3], double rotBodyToEcef[9],
                          double eulerRad[3]) const noexcept;

    /// Spawn a hydrodynamic ocean splash geyser & seafoam collar when a carrier wreck plunges overboard into the sea.
    void spawnWaterPlungeSplash(std::uint32_t ownerVehicleId, const double posEcef[3], const double velEcef[3],
                                double massKg, double sizeScale, Rng& rng);

    /// Advance all active rigid-body chunks and ground wrecks deterministically by `dt` seconds via JoltPhysics.
    /// Pass `carriers` (and pure ocean/DEM `ground` without carrier elevation) for dynamic 6-DOF moving-deck coupling.
    void step(double dt, const sim::GroundProvider* ground, const sim::EnvironmentState& env, double simTime,
              const effects::ICarrierQuery* carriers = nullptr);

    /// Populate wire output vector for live IPC sidecar and companion .debris recording.
    void fillWire(std::vector<ipc::DebrisBodyWireV1>& out) const;

    /// Total mass and momentum of live bodies belonging to `ownerVehicleId` (conservation verification).
    double totalMassKg(std::uint32_t ownerVehicleId = 0) const noexcept;
    ms::damage::V3 totalMomentumEcef(std::uint32_t ownerVehicleId = 0) const noexcept;

private:
    struct JoltWorld;

    DebrisBody& allocate(ipc::DebrisArchetypeV1 archetype) noexcept;
    void retire(DebrisBody& b) noexcept;
    void ensureJolt(const double originEcef[3], const sim::GroundProvider* ground);
    void registerJoltBody(DebrisBody& b);
    void unregisterJoltBody(DebrisBody& b) noexcept;

    std::array<DebrisBody, kMaxBodies> bodies_{};
    std::size_t activeCount_ = 0;
    std::uint32_t nextId_ = 1;
    std::unique_ptr<JoltWorld> jolt_;
};

} // namespace fsim::session
