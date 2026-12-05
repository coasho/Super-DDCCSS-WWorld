#pragma once

// A vehicle striking the ground (MS-7g's damage chain, its last link): what the strike does to it, from how it came in.
// The same aircraft at the same speed leaves a crater under a column of fire when it dives in, and a burning trail of
// wreckage a kilometre long when it flies into level ground: what decides is the split of its velocity across and
// along the surface, and the forces that stopping it takes.
//
// - Across the surface it is stopped within what it has to crush - its body's depth and the ground's give: its mean
//   deceleration v_n^2 / (2 d), for 2 d / v_n. That is the load its structure carries (session::World hands it to the
//   damage model as an accelerometer's reading: a section whose root cannot hold its own weight that many times over
//   breaks off, as one does under a flight load).
// - Along the surface the ground can only drag it: Coulomb's impulse, mu (1 + e) m v_n against its motion - all of it
//   only when it comes in steeply. What leaves the strike has that tangential velocity and e v_n of rebound: a dive's
//   wreckage stays where it struck, a shallow strike's goes on along its track.
// - Its fuel: tanks burst once the strike is beyond what a crashworthy fuel system is built for (MIL-STD-1290's design
//   vertical impact, 12.8 m/s), all of them well beyond it; of what is spilt a share is thrown out as mist and burns
//   at once - the fireball, moving with the wreckage - and the rest burns on where it lies.
//
// Estimates, each said where it is: the crush depth from the mass alone, the ground's friction and restitution, the
// mist's share. None is fitted to a crash; they are the measured ranges' middles.

#include "simulation/mission_systems/damage/Damage.h"

namespace fsim::ms::damage {

/// One rigid body at a captured contact epoch. Every vector and the symmetric
/// inertia tensor use the same Cartesian frame; arm is contact point minus CG.
/// This is a frictionless, perfectly inelastic point-contact model, not a
/// ballistic penetration, fracture-energy or equipment lethality model.
struct ContactBody {
    double massKg = 0;
    double inertia[9] = {};
    V3 velocity, angularVelocity, arm;
};
struct BodyContactOutcome {
    bool valid = false, approaching = false;
    V3 impulseA, impulseB, angularImpulseA, angularImpulseB;
    double closingMs = 0, effectiveMassKg = 0, dissipatedJ = 0;
};
/// normal points from B towards A. Equal/opposite impulses remove only closing
/// normal point velocity. Separating/tangent contact transfers no impulse.
BodyContactOutcome inelasticBodyContact(const ContactBody& a, const ContactBody& b, V3 normal) noexcept;

/// 3-D rigid-body collision impulse outcome with normal restitution and Coulomb tangential friction.
struct RigidCollisionOutcome {
    bool valid = false;
    bool approaching = false;
    V3 impulseA;         ///< Total linear impulse applied to body A (N*s)
    V3 impulseB;         ///< Total linear impulse applied to body B (-impulseA)
    V3 angularImpulseA;  ///< Angular impulse applied to body A (r_A x impulseA)
    V3 angularImpulseB;  ///< Angular impulse applied to body B (r_B x impulseB)
    V3 normalImpulseA;   ///< Normal component of impulseA
    V3 tangentImpulseA;  ///< Coulomb friction tangential component of impulseA
    double closingMs = 0.0;
    double tangentSpeedMs = 0.0;
    double effectiveMassKg = 0.0;
    double dissipatedJ = 0.0; ///< Exact 6-DOF kinetic energy dissipated (>= 0)
};

/// Solve 3-D rigid-body collision impulse with normal restitution e in [0, 1] and
/// Coulomb tangential friction mu >= 0. `normal` points from B toward A. Conserves
/// total linear and angular momentum using the full 3x3 inertia tensors.
RigidCollisionOutcome solveRigidBodyCollision(const ContactBody& a, const ContactBody& b, V3 normal,
                                              double restitution = 0.12, double friction = 0.35) noexcept;

/// Conservative non-warhead carrier traversal inputs at an armed direct-contact
/// TOI. Uses exact TOI weapon mass and post-contact-impulse velocity so neither
/// warhead mass (charge + case + hardware) nor rigid contact impulse is
/// double-counted.
struct CarrierTraversalInputV1 {
    V3 contactPointEcef;
    V3 contactNormalEcef;
    V3 weaponVelocityEcef;
    V3 victimVelocityEcef;
    V3 weaponAxisEcef;
    V3 weaponImpulseEcef;
    double weaponMassToiKg = 0.0;
    double warheadTotalKg = 0.0;
    double bodyDiameterM = 0.0;
    double entrySkinThicknessM = 0.0; ///< Authored victim skin thickness at TOI (>0 gates perforation via THOR)
    double bodyCd = 1.3;
};
/// Build a single-body, blast-free residual carrier field at TOI. Returns an
/// invalid field if residual mass <= 0, post-contact velocity is not closing
/// into the surface, THOR does not perforate entrySkinThicknessM, or any input
/// is nonfinite/nonpositive.
FragmentFieldV1 buildContactCarrierFieldV1(const CarrierTraversalInputV1& input) noexcept;

constexpr double kBulkDensityKgM3 = 120.0; ///< an aircraft's mass over its body's volume (an estimate: 80 - 160)
constexpr double kCrushShare = 0.25;       ///< of its body's size (m / rho)^(1/3): about half its depth
constexpr double kGroundGiveM = 0.3;       ///< what soil gives under it (an estimate; rock none, water more)
constexpr double kGroundFriction = 0.6;    ///< an airframe ploughing soil (an estimate: sliding metal on soil 0.4 - 0.8)
constexpr double kRestitution = 0.1;       ///< a crumpling airframe's (an estimate: 0.05 - 0.2)
constexpr double kWaterGiveM = 1.6;        ///< hydrodynamic water entry deceleration distance (NACA TN-2929 ditching)
constexpr double kWaterFriction = 0.22;    ///< hydrodynamic planing/skimming drag ratio along water surface
constexpr double kWaterRestitution = 0.04; ///< inelastic water-entry rebound share
constexpr double kWaterPoolScale = 0.35;   ///< fraction of spilt fuel that sustains a surface slick fire on water
constexpr double kWaterSplashShare = 0.85; ///< displaced water plume scaling factor relative to aircraft mass
constexpr double kRockGiveM = 0.05;        ///< rigid rock surface compliance
constexpr double kRockFriction = 0.75;     ///< metal scraping rock
constexpr double kRockRestitution = 0.12;  ///< rigid surface rebound
constexpr double kGearMaxSinkMs = 6.5;     ///< hard-landing gear collapse threshold (MIL-A-8863C / fighter limit ~4.5-6.5 m/s)
constexpr double kBellyScrapeDepthM = 0.05;///< structural belly contact depth threshold (B-54, replaces 1.0 m wait)
constexpr double kTankSafeMs = 12.8;       ///< MIL-STD-1290A's vertical design impact (42 ft/s): tanks hold to here
constexpr double kTankBurstMs = 45.0;      ///< every tank burst (an estimate: some 3.5 times the design impact)
constexpr double kSlideShare = 0.15;       ///< what a metre a second along the ground counts against one into it (an
                                           ///< estimate: a wheels-up landing at 70 m/s holds its fuel, a strike at 200 does not)
constexpr double kMistMost = 0.4;          ///< of the spilt fuel, at most, that burns at once as the fireball (an estimate)
constexpr double kMistMinMs = 24.0;        ///< minimum impact severity for shock-atomized explosive fuel vapour fireball
constexpr double kMistFullMs = 100.0;      ///< the severity at which that much does
constexpr double kPoolBurnS = 90.0;        ///< what is left burns on this long at least (an estimate: a pool fire's minutes)

enum class SurfaceKind : std::uint8_t { Soil = 0, Water = 1, Rock = 2 };

/// Physical impact-energy & momentum damage regime (FAA / MIL-STD-1290A / NACA TN-2929):
///   DeformOnly               — low speed or low momentum: plastic airframe crumpling & dust/spray ONLY, zero fire/explosion.
///   HeavyDeformOrLocalFire   — medium impact: heavy crumpling, localized leak/pool fire on dry land, no explosive fireball.
///   HighEnergyBreakup        — high energy: major section breakup, aerosolized fireball, crater scorch & pool fire.
///   CatastrophicDisintegrate — extreme dive/cliff or high-speed water entry: full disintegration into tumbling sections.
enum class ImpactRegime : std::uint8_t {
    DeformOnly = 0,
    HeavyDeformOrLocalFire = 1,
    HighEnergyBreakup = 2,
    CatastrophicDisintegrate = 3,
};

/// How it came in: its velocity as it struck and the ground's unit normal (any one frame), its mass and its fuel.
struct GroundStrike {
    V3 velocity, normal;
    double massKg = 0.0, fuelKg = 0.0;
    SurfaceKind surface = SurfaceKind::Soil; ///< B-55 surface-specific compliance, friction & quench model (default Soil preserves legacy results)
};

struct StrikeOutcome {
    double speedMs = 0.0, normalMs = 0.0, tangentMs = 0.0;
    double angleRad = 0.0;        ///< its path below the surface: 0 along it, pi/2 straight in
    double energyJ = 0.0, normalEnergyJ = 0.0;
    double crushM = 0.0, stopS = 0.0;
    double decelMs2 = 0.0;        ///< across the surface, the mean over the crush
    V3 specificForce;             ///< what an accelerometer in it reads through the crush (the strike's frame): the ground's
                                  ///< push up the normal and its drag against the motion
    V3 after;                     ///< the velocity of what leaves the strike
    double severityMs = 0.0;      ///< its speed into the ground and its slide's share (what its tanks are held to)
    double spiltShare = 0.0;      ///< of its fuel: the tanks that burst
    double fireballKg = 0.0;      ///< burning at once, as mist
    double poolKg = 0.0, poolKgS = 0.0; ///< what burns on where it lies, and how fast
    SurfaceKind surface = SurfaceKind::Soil;
    double splashKg = 0.0;        ///< displaced water/dust plume mass proxy (B-55)
    double slideDecelMs2 = 0.0;   ///< Coulomb surface deceleration mu * g for post-impact wreck slide (B-54)
};

/// What the strike does. A velocity leaving the ground (a touch, a bounce) is no strike: all zero but its speeds.
StrikeOutcome groundStrike(const GroundStrike& in) noexcept;

/// Classify a ground/water strike into its physical speed & momentum damage regime.
ImpactRegime classifyImpactRegime(const StrikeOutcome& outcome, double massKg) noexcept;

/// B-54 early gear-overload / belly-scrape contact trigger (fires before 1.0 m terrain penetration).
bool exceedsGearOrBellyContact(double verticalSinkMs, double bellyDepthM, double tangentMs) noexcept;

/// Graded physical ground/deck contact severity replacing binary 5 cm instant crash.
enum class GroundContactGrade : std::uint8_t {
    None = 0,
    NormalGearTouchdown = 1, ///< Within landing gear strut design limit; zero structural scrape
    ExtremityScrape = 2,     ///< Shallow tailstrike / wingtip / ventral pod scrape (restoring force/torque + sparks + abrasion)
    GearOverloadDamage = 3,  ///< Hard landing exceeding strut design limit but below catastrophic breakup (tire burst / strut collapse)
    CatastrophicImpact = 4,  ///< Extreme vertical sink, deep hull crush, steep nose-down dive, or high-energy belly/water slam
};

struct GradedContactInput {
    double verticalSinkMs = 0.0;     ///< Downward closing speed into surface (> 0 descending)
    double tangentMs = 0.0;          ///< Tangential ground/deck speed
    double gearDesignSinkMs = 4.2;   ///< Rated gear strut design vertical limit (m/s)
    double gearCollapseSinkMs = 9.5; ///< Catastrophic vertical impact speed even with gear extended (m/s)
    double extremityDepthM = 0.0;    ///< Maximum penetration of non-gear airframe extremity (m)
    double extremityCrushM = 0.45;   ///< Penetration depth beyond which structural crush becomes catastrophic (m)
    double bellyDepthM = 0.0;        ///< Fuselage belly penetration depth (m)
    bool gearContact = false;        ///< True if any landing gear bogey has weight on wheels / deck
    bool gearExtended = true;        ///< True if landing gear is extended
    bool onWater = false;            ///< True if contacting open water
    bool noseDownDive = false;       ///< True if steep nose-in or inverted impact attitude
};

/// Classify ground/deck contact into physically graded regimes while preserving catastrophic crash arrest.
GroundContactGrade classifyGroundContact(const GradedContactInput& in) noexcept;

} // namespace fsim::ms::damage
