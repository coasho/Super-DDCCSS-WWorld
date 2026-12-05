#pragma once

// A-GRA Vehicle Interface Carrier Operations (fsim.guidance.launch/carrier_{catapult,proceed,join_up},
// fsim.guidance.recovery/{carrier,carrier_delta,carrier_calls,arrester_hook,carrier_overrides}):
//  - Per-world ICarrierQuery binding (no cross-module dependency on fsim_effects)
//  - LSO optical glideslope & lineup grading / calls (carrier_calls)
//  - Commanded carrier recovery overrides (carrier_overrides) and arrester hook state (arrester_hook)
//  - Carrier catapult launch, Case I/III proceed & join-up, Case I/III Delta hold,
//    and optical glideslope carrier recovery with trap, Bolter go-around, and Wave-Off.

#include "fsim/Carrier.h"
#include "fsim/Control.h"
#include "fsim/VehicleState.h"

#include <cstdint>
#include <string>

namespace fsim::control {

class LaunchBehavior;
class RecoveryBehavior;

// ============================================================================
// Per-world carrier query binding & per-vehicle hook / override channels
// ============================================================================

/// Bind a live carrier query (e.g. CarrierFleet) to a WorldView (and optionally as default fallback).
void bindCarrierQuery(const WorldView* world, const effects::ICarrierQuery* query, bool makeDefault = true) noexcept;
/// Unbind a WorldView on World destruction.
void unbindCarrierQuery(const WorldView* world) noexcept;
/// Lookup the active carrier query for `world` (falls back to default if `world` is unbound).
const effects::ICarrierQuery* carrierQueryFor(const WorldView* world) noexcept;

/// Carrier launch sub-mode selected via LaunchBehavior params ("carrier_mode").
enum class CarrierLaunchMode : std::uint8_t {
    Runway = 0,
    Catapult = 1,   ///< fsim.guidance.launch/carrier_catapult
    Proceed = 2,    ///< fsim.guidance.launch/carrier_proceed (Case I/III departure)
    JoinUp = 3      ///< fsim.guidance.launch/carrier_join_up (Case I/III rendezvous)
};

/// Carrier recovery sub-mode selected via RecoveryBehavior params ("carrier_mode").
enum class CarrierRecoveryMode : std::uint8_t {
    Runway = 0,
    Carrier = 1,    ///< fsim.guidance.recovery/carrier (Case I/III approach, trap, bolter, wave-off)
    Delta = 2       ///< fsim.guidance.recovery/carrier_delta (overhead holding pattern)
};

/// Canonical LSO (Landing Signal Officer) calls (fsim.guidance.recovery/carrier_calls).
enum class LsoCallKind : std::uint8_t {
    None = 0,
    OnGlideslope,       ///< "ON GLIDESLOPE"
    High,               ///< "HIGH"
    Low,                ///< "LOW"
    Power,              ///< "POWER"
    Fast,               ///< "EASY WITH IT"
    LeftForLineup,      ///< "LEFT FOR LINEUP"
    RightForLineup,     ///< "RIGHT FOR LINEUP"
    RampCaution,        ///< "RAMP CAUTION"
    Bolter,             ///< "BOLTER"
    WaveOff             ///< "WAVE OFF"
};

const char* lsoCallText(LsoCallKind call) noexcept;

/// Live LSO optical glideslope, lineup, deck motion, and pass evaluation.
struct LsoReport {
    effects::CarrierId carrierId = effects::kNoCarrier;
    LsoCallKind call = LsoCallKind::None;
    const char* text = "";
    double rangeToTouchdownM = 0.0;  ///< horizontal distance aft of Wire #3 aim point (+ aft)
    double heightAboveDeckM = 0.0;   ///< aircraft CG height above tilted/heaved flight deck
    double idealGlideslopeHeightM = 0.0;
    double glideslopeErrorDeg = 0.0; ///< + high, - low relative to 3.5 deg IFLOLS datum
    double lineupErrorM = 0.0;       ///< + starboard, - port relative to angled deck centerline
    double meatballNorm = 0.0;       ///< -1 full low .. 0 centered .. +1 full high
    double deckPitchDeg = 0.0;
    double deckRollDeg = 0.0;
    bool deckMotionExcessive = false;
    bool rampClearanceCaution = false;
    bool waveOffMandatory = false;
};

/// Evaluate live LSO call and IFLOLS optical meatball state for an approaching aircraft.
LsoReport evaluateLsoCall(const sim::VehicleState& ac, const effects::CarrierState& carrier,
                          double targetApproachCasMs = 69.0, double hookToEyeM = 2.05) noexcept;

/// Commanded carrier recovery overrides (fsim.guidance.recovery/carrier_overrides).
enum class CarrierOverrideKind : std::uint8_t {
    None = 0,
    WaveOff = 1,         ///< Mandatory immediate wave-off climb-out
    BolterGoAround = 2,  ///< Immediate full-power bolter go-around
    DeltaHold = 3,       ///< Climb and enter overhead Case I/III Delta holding pattern
    ClearDeck = 4,       ///< Clear active wave-off / foul-deck override
    FoulDeck = 5,        ///< Mark landing area fouled -> forces wave-off
    HookBypass = 6       ///< Touch-and-go / hook stowed practice pass
};

/// Set or query commanded carrier override for one vehicle (thread-safe).
void setCarrierOverride(const WorldView* world, std::uint32_t vehicleId, CarrierOverrideKind overrideKind) noexcept;
CarrierOverrideKind carrierOverride(const WorldView* world, std::uint32_t vehicleId) noexcept;
void clearCarrierOverrides(const WorldView* world) noexcept;

/// Set or query commanded arrester hook deployment (fsim.guidance.recovery/arrester_hook).
void setArresterHookCommand(const WorldView* world, std::uint32_t vehicleId, bool deploy) noexcept;
bool arresterHookCommand(const WorldView* world, std::uint32_t vehicleId) noexcept;

/// Read the latest LSO report computed by CarrierRecoveryBehavior for a vehicle.
bool lastLsoReport(const WorldView* world, std::uint32_t vehicleId, LsoReport& out) noexcept;

// ============================================================================
// Standalone Carrier Flight Behaviors (also delegated from Launch / Recovery)
// ============================================================================

/// Catapult launch behavior (fsim.guidance.launch/carrier_catapult).
class CarrierCatapultBehavior final : public Behavior {
public:
    enum class Phase : std::uint8_t { Tension, Stroke, BowClearance, Climb, Done };

    const char* id() const noexcept override { return "carrier_catapult"; }
    void start(const ControlContext& ctx, const BehaviorCommand& command) override;
    Command update(const ControlContext& ctx, const Command& in) override;
    void reset() override;
    bool finished() const noexcept override { return phase_ == Phase::Done; }
    bool configures() const noexcept override { return true; }
    void configure(ActuatorCommand& out) const noexcept override;
    bool progress(ActivityProgress& out) const noexcept override;

    Phase phase() const noexcept { return phase_; }
    double minBowClearanceMslM() const noexcept { return minBowMslM_; }
    bool isStobar() const noexcept { return isStobar_; }

private:
    Phase phase_ = Phase::Tension;
    effects::CarrierId carrierId_ = effects::kNoCarrier;
    int catapultIdx_ = 0;
    bool isStobar_ = false;
    double launchHeadingRad_ = 0.0;
    double deckHeightM_ = 20.1;
    double lipHeightM_ = 20.1;
    double climbAltM_ = 152.4;      ///< 500 ft clearing altitude
    double targetSpeedMs_ = 150.0;
    double minBowMslM_ = 1e9;
    double lastS_ = -1.0;
    double pitchIntegral_ = 0.0;
    bool gearUp_ = false;
    bool flapsUp_ = false;
};

/// Case I / Case III Carrier Departure behavior (fsim.guidance.launch/carrier_proceed).
class CarrierProceedBehavior final : public Behavior {
public:
    const char* id() const noexcept override { return "carrier_proceed"; }
    void start(const ControlContext& ctx, const BehaviorCommand& command) override;
    Command update(const ControlContext& ctx, const Command& in) override;
    void reset() override;
    bool finished() const noexcept override { return done_; }
    bool progress(ActivityProgress& out) const noexcept override;

private:
    effects::CarrierId carrierId_ = effects::kNoCarrier;
    int caseMode_ = 1;               ///< 1 = Case I clearing turn at 500 ft; 3 = Case III radial climb
    double radialRad_ = kHold;       ///< departure radial (default BRC)
    double clearingAltM_ = 152.4;    ///< 500 ft Case I clearing altitude
    double departureAltM_ = 1500.0;  ///< final departure altitude (m MSL)
    double speedMs_ = 154.0;         ///< 300 kt departure speed
    double clearRangeM_ = 12964.0;   ///< 7 nm departure distance
    double distFromCarrierM_ = 0.0;
    bool done_ = false;
};

/// Carrier Departure Join-Up / Rendezvous behavior (fsim.guidance.launch/carrier_join_up).
class CarrierJoinUpBehavior final : public Behavior {
public:
    const char* id() const noexcept override { return "carrier_join_up"; }
    void start(const ControlContext& ctx, const BehaviorCommand& command) override;
    Command update(const ControlContext& ctx, const Command& in) override;
    void reset() override;
    bool finished() const noexcept override { return joined_; }
    bool progress(ActivityProgress& out) const noexcept override;

private:
    effects::CarrierId carrierId_ = effects::kNoCarrier;
    std::uint32_t leadTarget_ = 0;
    double orbitRadiusM_ = 4500.0;
    double altitudeM_ = 762.0;       ///< 2,500 ft Case I rendezvous altitude
    double speedMs_ = 135.0;
    double settledS_ = 0.0;
    double lastS_ = -1.0;
    double distErrM_ = 1e9;
    bool joined_ = false;
};

/// Case I / Case III Overhead Delta Holding Pattern (fsim.guidance.recovery/carrier_delta).
class CarrierDeltaBehavior final : public Behavior {
public:
    const char* id() const noexcept override { return "carrier_delta"; }
    void start(const ControlContext& ctx, const BehaviorCommand& command) override;
    Command update(const ControlContext& ctx, const Command& in) override;
    void reset() override;
    bool progress(ActivityProgress& out) const noexcept override;

private:
    effects::CarrierId carrierId_ = effects::kNoCarrier;
    double altitudeM_ = 610.0;       ///< Angels 2 (2,000 ft) + stack slot
    double radiusM_ = 3700.0;        ///< 2 nm port-side overhead orbit
    double speedMs_ = 128.0;         ///< 250 kt holding speed
    bool clockwise_ = false;         ///< Navy Case I/III Delta is left-hand turns
    double lastCourseRad_ = 0.0;
};

/// Optical Glideslope Carrier Recovery Behavior (fsim.guidance.recovery/carrier):
/// flies 3.5 deg IFLOLS glideslope to moving Wire #3 aim point, no flare, MIL power at touchdown,
/// completes on arrested trap, or executes full-power Bolter go-around / LSO Wave-Off!
class CarrierRecoveryBehavior final : public Behavior {
public:
    enum class Phase : std::uint8_t { Final, TouchdownTrap, Trapped, Bolter, WaveOff, DeltaHold };

    const char* id() const noexcept override { return "carrier_recovery"; }
    void start(const ControlContext& ctx, const BehaviorCommand& command) override;
    Command update(const ControlContext& ctx, const Command& in) override;
    void reset() override;
    bool finished() const noexcept override { return phase_ == Phase::Trapped; }
    bool configures() const noexcept override { return true; }
    void configure(ActuatorCommand& out) const noexcept override;
    double speedbrake() const noexcept override { return 0.0; }
    bool progress(ActivityProgress& out) const noexcept override;

    Phase phase() const noexcept { return phase_; }
    const LsoReport& lsoReport() const noexcept { return lastLso_; }
    bool hookDown() const noexcept { return hookDown_; }
    bool bolterTriggered() const noexcept { return bolterCount_ > 0; }
    bool waveOffTriggered() const noexcept { return waveOffCount_ > 0; }

private:
    Phase phase_ = Phase::Final;
    effects::CarrierId carrierId_ = effects::kNoCarrier;
    double approachCasMs_ = 69.0;    ///< ~134 kt on-speed F/A-18C approach
    double glideslopeRad_ = 3.5 * (3.14159265358979323846 / 180.0);
    double bolterAltM_ = 366.0;      ///< 1,200 ft pattern altitude
    double bolterSpeedMs_ = 118.0;
    double hookToEyeM_ = 2.05;
    bool hookDown_ = true;
    bool gearUp_ = false;
    bool wireCaughtSeen_ = false;
    double lastS_ = -1.0;
    double lastRelSpeedMs_ = 0.0;
    double relAccelMs2_ = 0.0;
    double stoppedS_ = 0.0;
    double touchdownS_ = -1.0;
    double waveOffStartS_ = -1.0;
    std::uint32_t bolterCount_ = 0;
    std::uint32_t waveOffCount_ = 0;
    LsoReport lastLso_{};
    CarrierDeltaBehavior delta_{};
};

// ============================================================================
// Zero-ABI-change dispatch hooks used by LaunchBehavior & RecoveryBehavior
// ============================================================================

namespace detail {

void attachCarrierLaunch(const LaunchBehavior* owner, CarrierLaunchMode mode,
                         const ControlContext& ctx, const BehaviorCommand& command);
bool updateCarrierLaunch(const LaunchBehavior* owner, const ControlContext& ctx,
                         const Command& in, Command& out);
bool finishedCarrierLaunch(const LaunchBehavior* owner) noexcept;
bool progressCarrierLaunch(const LaunchBehavior* owner, ActivityProgress& out) noexcept;
void configureCarrierLaunch(const LaunchBehavior* owner, ActuatorCommand& out) noexcept;
void releaseCarrierLaunch(const LaunchBehavior* owner) noexcept;

void attachCarrierRecovery(const RecoveryBehavior* owner, CarrierRecoveryMode mode,
                           const ControlContext& ctx, const BehaviorCommand& command);
bool updateCarrierRecovery(const RecoveryBehavior* owner, const ControlContext& ctx,
                           const Command& in, Command& out);
bool finishedCarrierRecovery(const RecoveryBehavior* owner) noexcept;
bool progressCarrierRecovery(const RecoveryBehavior* owner, ActivityProgress& out) noexcept;
void configureCarrierRecovery(const RecoveryBehavior* owner, ActuatorCommand& out) noexcept;
void releaseCarrierRecovery(const RecoveryBehavior* owner) noexcept;

} // namespace detail

} // namespace fsim::control
