#pragma once

// Physically grounded takeoff/landing wheel rotational spin-up, frictional tire
// smoke / wet spray / unpaved dust plumes, moving-deck contact seam, and graded
// airframe extremity scrape & landing-gear overload mechanics (Req #2).

#include "contracts/world_stream/CombatVfxLayoutV1.h"
#include "fsim/VehicleState.h"
#include "simulation/mission_systems/damage/Impact.h"

#include <array>
#include <cstdint>
#include <memory>

namespace fsim::session {

/// Physical contact surface classification for tire traction, spray/dust plumes,
/// and metallic scrape spark generation.
enum class ContactSurfaceKind : std::uint8_t {
    PavedRunway = 0,
    CarrierDeck = 1,
    UnpavedSoil = 2,
    Rock = 3,
    Water = 4,
};

/// Authoritative moving-deck contact sample returned by a DeckContactProvider
/// (e.g. a 6-DOF pitching/rolling/heaving aircraft carrier flight deck).
struct DeckContactSample {
    bool onDeck = false;                          ///< True when pointEcefM lies horizontally inside the deck
    double deckHeightMslM = 0.0;                  ///< Deck surface height above WGS-84 ellipsoid at this point (m)
    double signedClearanceM = 0.0;                ///< Signed height above deck along deckNormalEcef (< 0 penetrating)
    double deckNormalEcef[3] = {0.0, 0.0, 1.0};   ///< Unit outward deck surface normal in ECEF
    double deckVelocityEcef[3] = {0.0, 0.0, 0.0}; ///< Local deck surface velocity (ship translation + omega x r) in ECEF (m/s)
    double frictionScale = 1.0;                   ///< Deck surface friction multiplier (e.g. 1.05 dry non-skid, 0.65 wet)
    bool wet = false;                             ///< True when deck is wet (rain or sea spray)
    std::uint32_t carrierId = 0;                  ///< Owning carrier vehicle/entity ID (0 if unattached)
};

/// Pluggable moving flight-deck contact hook for World ground-contact physics.
/// Integrator binds the moving 6-DOF Carrier flight deck sampler here so carrier
/// touchdowns, bolters, braking, and tailstrikes share the exact same wheel
/// spin-up smoke, spray, and elastic-plastic scrape physics as land runways.
class DeckContactProvider {
public:
    virtual ~DeckContactProvider() = default;
    /// Query deck contact geometry and surface velocity at `pointEcefM` (m) and `simTimeS`.
    /// Returns true (with `out.onDeck == true`) when `pointEcefM` projects onto a flight deck.
    virtual bool sampleDeckContact(const double pointEcefM[3], double simTimeS,
                                   DeckContactSample& out) const noexcept = 0;
};

/// Per-wheel rotational & contact-patch thermal state integrated every world step.
struct WheelSpinState {
    double radiusM = 0.34;             ///< Effective rolling tire radius (m)
    double inertiaKgM2 = 2.4;          ///< Wheel + tire + brake stack moment of inertia (kg*m^2)
    double omegaRadS = 0.0;            ///< Angular velocity (rad/s)
    double rimSpeedMs = 0.0;           ///< omega * R tangential rim speed (m/s)
    double groundSpeedLongMs = 0.0;    ///< Relative ground velocity along wheel rolling axis (m/s)
    double groundSpeedLatMs = 0.0;     ///< Relative ground velocity perpendicular to wheel axis (m/s)
    double slipSpeedMs = 0.0;          ///< sqrt((v_x - omega*R)^2 + v_y^2) (m/s)
    double normalForceN = 0.0;         ///< Instantaneous vertical/normal load on this wheel (N)
    double frictionForceN = 0.0;       ///< Instantaneous Coulomb/kinetic friction force magnitude (N)
    double slipPowerW = 0.0;           ///< Instantaneous frictional dissipation power mu_eff * F_N * v_slip (W)
    double treadTempK = 288.15;        ///< Sacrificial contact-patch rubber flash temperature (K)
    double peakSlipPowerW = 0.0;       ///< Peak frictional slip power observed on this wheel since reset (W)
    double peakTreadTempK = 288.15;    ///< Peak contact-patch temperature observed since reset (K)
    double brakeTempK = 288.15;        ///< Brake rotor/stator heat-sink bulk temperature (K; FAA TSO-C135a)
    double peakBrakeTempK = 288.15;    ///< Peak brake heat-sink temperature observed since reset (K)
    double brakeEnergyJ = 0.0;         ///< Cumulative kinetic energy absorbed by this wheel brake (J)
    double brakeFadeFactor = 1.0;      ///< High-temperature brake friction multiplier in [0.42, 1.0]
    double plumeCooldownS = 0.035;     ///< Emission cadence accumulator (s; ready immediately on first contact)
    bool inContact = false;            ///< True when wheel carries positive normal load
    bool tireBurst = false;            ///< True after hard-landing strut/tire overload burst or fuse-plug melt
    bool fusePlugMelted = false;       ///< True after TSO-C135a thermal fuse plug melted from extreme RTO brake heat
    bool strutCollapsed = false;       ///< True after severe hard-landing strut collapse (non-catastrophic)
    bool initialized = false;          ///< True once wheel geometry and initial spin have been seeded
};

/// Authored airframe extremity probe checked against terrain/deck for graded scrape mechanics.
enum class AirframeExtremityKind : std::uint8_t {
    TailBumper = 0,
    LeftWingtip = 1,
    RightWingtip = 2,
    Belly = 3,
    Nose = 4,
};

struct AirframeExtremityProbe {
    AirframeExtremityKind kind = AirframeExtremityKind::Belly;
    int sectionIndex = -1;
    int panelIndex = -1;
    double pointFromOriginBodyM[3] = {}; ///< Body axes (x fwd, y right, z down) from model origin (m)
    double sparkCooldownS = 0.04;      ///< Emission cadence accumulator (s; ready immediately on first contact)
    double pendingAbrasionAreaM2 = 0.0;
    bool scraping = false;
};

/// Public read-only ground/deck contact telemetry snapshot for one vehicle.
struct VehicleGroundContactState {
    static constexpr int kMaxWheels = sim::VehicleState::kMaxWheels;

    int wheelCount = 0;
    std::array<WheelSpinState, kMaxWheels> wheels{};
    ContactSurfaceKind surface = ContactSurfaceKind::PavedRunway;
    ms::damage::GroundContactGrade lastGrade = ms::damage::GroundContactGrade::None;
    ms::damage::GroundContactGrade worstGrade = ms::damage::GroundContactGrade::None;
    bool onDeck = false;
    std::uint32_t carrierId = 0;
    bool anyTireBurst = false;
    bool anyStrutCollapsed = false;
    bool scraping = false;
    double maxExtremityDepthM = 0.0;
    double maxSinkSpeedMs = 0.0;
    double totalSlipEnergyJ = 0.0;
    double totalBrakeEnergyJ = 0.0;
    double maxBrakeTempK = 288.15;
    double totalAbrasionEnergyJ = 0.0;
    double totalAbrasionHoleM2 = 0.0;
    std::uint32_t drySmokeEvents = 0;
    std::uint32_t wetSprayEvents = 0;
    std::uint32_t dustPlumeEvents = 0;
    std::uint32_t scrapeSparkEvents = 0;
    std::uint32_t gearOverloadEvents = 0;
    ipc::TirePlumeKindV1 lastPlumeKind = ipc::TirePlumeKindV1::DryRubberSmoke;
    /// Persistent asymmetric drag force/torque (body axes) applied in World::preStep when a tire bursts or strut collapses.
    double faultDragForceBodyN[3] = {};
    double faultDragMomentBodyNm[3] = {};
};

} // namespace fsim::session
