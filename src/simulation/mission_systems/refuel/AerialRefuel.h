#pragma once

// Aerial refueling tanker payload model (KC-135R flying boom, KC-46A boom + centerline drogue).
//
// Implements:
//  - Factual per-aircraft refueling hardware table for all 35 fleet aircraft
//    (ReceptacleKind::{None, FlyingBoomUarrsi, ProbeAndDrogue}) with meter-accurate
//    body-frame coordinates verified against Hangar .glb geometry.
//  - Strict hardware compatibility enforcement (refuses Boom-to-Probe, Drogue-to-UARRSI,
//    and non-AAR aircraft with explicit native RefuelRefusalReason telemetry).
//  - Physical flying-boom actuators (azimuth, elevation, telescoping extension with rate
//    limits <= 12 deg/s and <= 1.2 m/s, mechanical envelope stops, <= 0.35 m nozzle capture
//    and <= 0.8 m/s closure latch, and mechanical breakaway when receiver drifts past stops).
//  - Physical flexible hose-and-drogue dynamics (1.5 m/s reel payout/retraction, dynamic-pressure
//    catenary sag dz(q_inf), aerodynamic forebody bow-wave basket deflection, 0.45 m basket
//    capture cone, and coupled hose push-in slack loop with mechanical disconnect on taut pull).
//  - Live JSBSim mass- and CG-conserving fuel transfer executed by WorldRefuelRelay.

#include "fsim/RefuelV1.h"
#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/Model.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace fsim::ms::refuel {

/// Receiver airframe aerial-refueling hardware class (factual per-airframe capability).
enum class ReceptacleKind : std::uint8_t {
    None = 0,             ///< No aerial refueling hardware fitted
    FlyingBoomUarrsi = 1, ///< USAF Universal Aerial Refueling Receptacle Slipway Installation (boom)
    ProbeAndDrogue = 2,   ///< Fixed or retractable refueling probe (hose & drogue basket)
};

const char* receptacleKindName(ReceptacleKind kind) noexcept;

/// Explicit native refusal / non-contact diagnostic reason reported in Agent-safe telemetry.
enum class RefuelRefusalReason : std::uint8_t {
    None = 0,
    NoReceiverHardware = 1,       ///< Approaching aircraft has ReceptacleKind::None
    IncompatibleBoomToProbe = 2,  ///< Tanker FlyingBoom vs receiver ProbeAndDrogue
    IncompatibleDrogueToBoom = 3, ///< Tanker ProbeAndDrogue vs receiver FlyingBoomUarrsi
    OutOfMechanicalEnvelope = 4,  ///< Outside boom az/el/ext or hose-drogue mechanical limits
    ExcessClosureRate = 5,        ///< Relative speed exceeds safe latch / contact threshold
    HeadingMismatch = 6,          ///< Receiver heading/attitude misaligned with tanker
    TipNotAligned = 7,            ///< Physical boom nozzle / drogue basket not yet within capture radius
    ProbeRetracted = 8,           ///< Receiver refueling probe or UARRSI slipway door is stowed/damaged
};

const char* refuelRefusalReasonName(RefuelRefusalReason reason) noexcept;

/// Factual per-airframe aerial refueling hardware specification (coordinates from model origin / empty CG).
struct AircraftRefuelHardware {
    const char* aircraftId = "";
    ReceptacleKind kind = ReceptacleKind::None;
    /// Exact receptacle slipway or extended probe-tip position in airframe model-origin body frame
    /// (m: +x forward, +y starboard/right, +z down), verified against Hangar .glb geometry.
    double portFromOriginBodyM[3] = {0.0, 0.0, 0.0};
    double maxAcceptRateKgS = 0.0; ///< Maximum receiver manifold acceptance rate (kg/s)
    double noseRadiusM = 0.65;     ///< Effective forebody nose radius for drogue bow-wave aerodynamics (m)
    double wingspanM = 10.0;       ///< Reference wingspan (m)
    const char* notes = "";
};

/// Look up factual aerial refueling hardware for an aircraft ID or type string (e.g. "f35a", "jsbsim:fa18c").
/// Returns nullptr for unknown airframes (fail-closed: treated as ReceptacleKind::None).
const AircraftRefuelHardware* lookupRefuelHardware(std::string_view aircraftOrType) noexcept;

/// Read-only access to the complete 35-aircraft fleet refueling hardware table.
const AircraftRefuelHardware* fleetRefuelHardwareTable() noexcept;
std::size_t fleetRefuelHardwareCount() noexcept;

/// Check strict physical tanker-method to receiver-hardware compatibility.
bool refuelHardwareCompatible(RefuelMethodV1 tankerMethod, ReceptacleKind receiverKind) noexcept;

/// Classify explicit refusal reason for a tanker-method / receiver-hardware pairing (None if compatible).
RefuelRefusalReason classifyHardwareCompatibility(RefuelMethodV1 tankerMethod, ReceptacleKind receiverKind) noexcept;

/// Canonical tanker boom/drogue ventral tailcone pivot in tanker model-origin body frame (m),
/// verified flush against Hangar .glb geometry (kc135r / kc46a).
void tankerPivotFromOriginBodyM(std::string_view tankerAircraftOrType,
                                const RefuelEnvelopeV1& fallbackEnv,
                                double outBodyM[3]) noexcept;

/// Return true if an aircraft carries a permanently fixed external refueling probe (e.g. J-10A, Mirage 2000, Rafale).
bool aircraftHasFixedRefuelProbe(std::string_view aircraftOrType) noexcept;

/// Live World-side vehicle binding keyed by the immutable StableArray VehicleState pointer.
struct VehicleRefuelBinding {
    std::uint32_t entityId = 0;
    std::string aircraftId;
    double cgFromOriginBodyM[3] = {0.0, 0.0, 0.0}; ///< Live CG minus model origin in body axes (m)
    double massKg = 0.0;
    double probePosition01 = 0.0;                  ///< Live hydraulic probe / UARRSI slipway door extension [0..1]
    bool probeExplicit = false;                    ///< True once probe/door has been explicitly commanded
    bool probeDamaged = false;                     ///< True if refueling probe was sheared/jammed by rim/boom strike
    double turbulence01 = 0.0;                     ///< Ambient atmospheric turbulence intensity [0..1]
};

/// Register/update or unregister a live vehicle's airframe identity and CG offset for honest refuel geometry.
void registerVehicleRefuelBinding(const sim::VehicleState* statePtr, const VehicleRefuelBinding& binding);
void unregisterVehicleRefuelBinding(const sim::VehicleState* statePtr) noexcept;
bool lookupVehicleRefuelBinding(const sim::VehicleState* statePtr, VehicleRefuelBinding& out);

/// Extract physical aerial refueling envelope parameters from a Family::Refuel payload card.
RefuelEnvelopeV1 envelopeOf(const Card& card) noexcept;

/// Evaluate 3-D tanker-tail contact geometry using exact per-aircraft hardware coordinates,
/// live CG offsets, and strict compatibility verification.
RefuelGeometryEvalV1 evaluateRefuelContact(const RefuelEnvelopeV1& envelope,
                                           RefuelMethodV1 method,
                                           const sim::VehicleState& tanker,
                                           const sim::VehicleState& receiver,
                                           const AircraftRefuelHardware& receiverHw,
                                           const double tankerPivotFromOriginBodyM[3],
                                           const double tankerCgFromOriginBodyM[3],
                                           const double receiverCgFromOriginBodyM[3],
                                           RefuelRefusalReason* refusalOut = nullptr) noexcept;

/// Backward-compatible analytic geometry evaluation overload (preserves existing C++ callers).
/// `receptacleFwdM` places a generic test receptacle forward of the receiver CG along body +x.
RefuelGeometryEvalV1 evaluateRefuelContact(const RefuelEnvelopeV1& envelope,
                                           RefuelMethodV1 method,
                                           const sim::VehicleState& tanker,
                                           const sim::VehicleState& receiver,
                                           double receptacleFwdM = 2.0) noexcept;

/// Aerodynamic catenary & bow-wave solution for a trailing flexible hose-and-drogue assembly.
struct HoseDrogueSolution {
    double dynamicPressurePa = 0.0;
    double trailAngleRad = 0.0;
    double dropZM = 0.0;
    double aftXM = 0.0;
    double catenarySagM = 0.0;
    double tensionN = 0.0;
};

/// Solve equilibrium catenary trail position and mid-span sag for a trailing hose of `payoutM`
/// at tanker altitude `altitudeMslM` and true airspeed `airspeedMs` (ISA standard sea-level density).
HoseDrogueSolution solveHoseCatenary(double payoutM, double altitudeMslM, double airspeedMs) noexcept;

/// Non-standard atmosphere overload accounting for sea-level temperature (K) and pressure (Pa).
HoseDrogueSolution solveHoseCatenary(double payoutM, double altitudeMslM, double airspeedMs,
                                     double seaLevelTempK, double seaLevelPressurePa) noexcept;

/// Tanker trailing-vortex downwash and roll-gradient perturbation at a receiver position
/// relative to an airborne heavy tanker (Biot-Savart Hallock-Burnham vortex pair + jetwash).
struct TankerWakeSample {
    bool active = false;
    double downwashBodyMs = 0.0;    ///< +z downwash velocity in tanker body frame (m/s)
    double sidewashBodyMs = 0.0;    ///< +y sidewash velocity in tanker body frame (m/s)
    double jetwashAftMs = 0.0;      ///< aft jetwash velocity along tanker -x (m/s)
    double rollGradientRadS = 0.0;  ///< effective vortex-induced roll rate perturbation dw/dy (rad/s)
    double downwashNedMs[3] = {};   ///< net induced airmass velocity in local NED (m/s)
};

/// Evaluate physical Biot-Savart trailing-vortex downwash & jetwash behind a heavy aircraft
/// (active for 0.45..6.2 wingspans aft, zero outside; ISA standard sea-level atmosphere).
TankerWakeSample evaluateTankerWake(const sim::VehicleState& tanker,
                                    double tankerMassKg,
                                    double tankerWingspanM,
                                    const sim::VehicleState& receiver) noexcept;

/// Non-standard atmosphere overload incorporating live sea-level temperature (K) and pressure (Pa).
TankerWakeSample evaluateTankerWake(const sim::VehicleState& tanker,
                                    double tankerMassKg,
                                    double tankerWingspanM,
                                    const sim::VehicleState& receiver,
                                    double seaLevelTempK,
                                    double seaLevelPressurePa) noexcept;

/// Physical mechanical coupling force & moment arm exchanged between a coupled tanker boom/drogue
/// and its receiver aircraft during Contact (Newton's 3rd law, keyed strictly per World state pointer).
struct RefuelCouplingForce {
    bool active = false;
    const sim::VehicleState* receiverState = nullptr;
    double forceEcefN[3] = {0.0, 0.0, 0.0};         ///< Mechanical reaction force applied ON receiver (N, ECEF)
    double armBodyM[3] = {0.0, 0.0, 0.0};           ///< Receptacle / probe moment arm from receiver CG (m, body)
    double tankerArmBodyM[3] = {0.0, 0.0, 0.0};     ///< Boom/HDU pivot moment arm from tanker CG (m, body)
    double tankerDragForceEcefN[3] = {0.0, 0.0, 0.0}; ///< Deployed boom/paradrogue aerodynamic drag ON tanker (N, ECEF)
    double tensionN = 0.0;                          ///< Scalar hose/boom tension magnitude (N)
};

/// Physical boom-tube collision or drogue basket rim-strike event drained by WorldVehicleCollision.
struct RefuelImpactEvent {
    const sim::VehicleState* tankerState = nullptr;
    const sim::VehicleState* receiverState = nullptr;
    double contactEcef[3] = {0.0, 0.0, 0.0};
    double normalEcef[3] = {0.0, 0.0, 0.0};
    double receiverImpulseEcefNs[3] = {0.0, 0.0, 0.0}; ///< Impact impulse on receiver (equal & opposite on tanker)
    double receiverArmBodyM[3] = {0.0, 0.0, 0.0};
    double closingSpeedMs = 0.0;
    bool isBoomStrike = false;   ///< True: airframe struck rigid boom barrel; false: probe struck basket outer rim
    bool probeSheared = false;   ///< True: high-energy strike damaged/jammed receiver refueling probe
};

/// Live physical rig geometry snapshot published by active tankers for cockpit optical visual-cue sensing.
struct RefuelRigVisualSnapshot {
    bool active = false;
    RefuelMethodV1 method = RefuelMethodV1::FlyingBoom;
    RefuelStateV1 state = RefuelStateV1::Stowed;
    double pivotEcef[3] = {0.0, 0.0, 0.0};
    double tipEcef[3] = {0.0, 0.0, 0.0};
    double tankerHeadingRad = 0.0;
    int pdlUpDown = 0;
    int pdlFwdAft = 0;
    bool whipActive = false;
};

/// Publish, clear, or sum active mechanical refueling coupling forces (episode-isolated by VehicleState*).
void registerRefuelCouplingForce(const sim::VehicleState* tankerState, const RefuelCouplingForce& force);
void unregisterRefuelCouplingByTanker(const sim::VehicleState* tankerState) noexcept;
bool sumRefuelCouplingForReceiver(const sim::VehicleState* receiverState, RefuelCouplingForce& out) noexcept;
bool lookupRefuelCouplingForTanker(const sim::VehicleState* tankerState, RefuelCouplingForce& out) noexcept;

/// Enqueue or drain physical rim-strike / boom-tube collision events keyed by tanker state pointer.
void pushRefuelImpactEvent(const RefuelImpactEvent& ev);
void drainRefuelImpactEventsForTanker(const sim::VehicleState* tankerState, std::vector<RefuelImpactEvent>& out);

/// Register/query active tanker rig visual geometry for legal cockpit optical sensing.
void registerRefuelRigVisual(const sim::VehicleState* tankerState, const RefuelRigVisualSnapshot& snap);
void unregisterRefuelRigVisual(const sim::VehicleState* tankerState) noexcept;
bool lookupRefuelRigVisual(const sim::VehicleState* tankerState, RefuelRigVisualSnapshot& out) noexcept;

/// Construct an AerialRefuelModel for a Family::Refuel payload card (nullptr if not Family::Refuel).
std::unique_ptr<Model> makeAerialRefuel(const Card& card, std::uint16_t count);

} // namespace fsim::ms::refuel
