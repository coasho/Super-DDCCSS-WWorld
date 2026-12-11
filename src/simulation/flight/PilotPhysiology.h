#pragma once

// Physiological pilot G-tolerance, anti-G straining maneuver (AGSM) fatigue,
// push-pull baroreceptor effect (Banks 1994/1995), greyout / blackout / redout,
// and G-induced Loss of Consciousness (G-LOC) absolute + relative incapacitation
// aligned with Stoll (1956), Burton (1988), and Whinnery USAF centrifuge curves.

#include <cstdint>

namespace fsim::sim {

/// Physiological parameters for a manned cockpit crew member.
struct PilotPhysiologySpec {
    double restingToleranceG = 4.5;     ///< Relaxed +Gz hydrostatic arterial limit (G)
    double gSuitBonusG = 1.5;           ///< Pneumatic anti-G trouser protection (0 for non-tactical aircraft)
    double agsmMaxBonusG = 1.5;         ///< Fresh AGSM straining maneuver protection (scales with stamina)
    double negGToleranceG = -2.5;       ///< Negative -Gz redout threshold (G)
    double onsetRatePenaltyGain = 0.15; ///< Baroreflex lag penalty (G per G/s above 3 G/s, capped at 0.8 G)
    double staminaDrainPerGs = 0.032;   ///< Anaerobic AGSM stamina drain rate per (G - restingToleranceG) / s
    double staminaRecoveryPerS = 0.075; ///< AGSM recovery rate when |Gz| <= 2.5 G (1/s)
    double perfusionReserveS = 5.5;     ///< Cerebral oxygen reserve time constant at excess +Gz (s)
    double recoveryPerfusionPerS = 0.38;///< Retinal/cerebral reperfusion rate once Gz drops below tolerance (1/s)
    double glocIncapacitationS = 12.5;  ///< Mean absolute unconsciousness window after G relaxes (Whinnery: ~12-14 s)
    double glocRecoveryRampS = 12.0;    ///< Post-GLOC relative incapacitation / cognitive confusion window (Whinnery: ~12-15 s)
    double pushPullMaxPenaltyG = 1.8;   ///< Max +Gz tolerance drop after preceding 0 G / -Gz push (Banks 1994/1995: 1-2 G)
    double gSuitInflateTauS = 1.1;      ///< MIL-V-87255 / CSU-13B/P pneumatic bladder inflation time constant (Burton: ~1-2 s)
    double gSuitDeflateTauS = 0.6;      ///< Anti-G valve exhaust deflation time constant (s)
};

/// Live physiological telemetry of the pilot.
struct PilotPhysiologyState {
    bool manned = false;
    double loadFactorG = 1.0;          ///< Latest vertical load factor +Gz experienced
    double bloodSupply = 1.0;          ///< Cerebral/retinal perfusion reserve in [0, 1]
    double stamina = 1.0;              ///< AGSM anaerobic stamina reserve in [0, 1]
    double effectiveToleranceG = 7.5;  ///< Instantaneous +Gz tolerance (resting + G-suit + AGSM - onset lag)
    double controlAuthority = 1.0;     ///< Pilot stick/rudder control authority in [0, 1] (0 during G-LOC)
    bool greyout = false;              ///< Peripheral vision loss (bloodSupply < 0.55)
    bool blackout = false;             ///< Complete vision loss while still conscious (bloodSupply < 0.25)
    bool gloc = false;                 ///< Unconscious (G-induced Loss of Consciousness)
    bool redout = false;               ///< Negative-G venous congestion (bloodSupply < 0.55 under -Gz)
    double incapacitationRemainingS = 0.0;
    std::uint32_t glocEvents = 0;
};

/// Stateful per-vehicle pilot G-LOC & visual/control degradation model.
class PilotPhysiology {
public:
    PilotPhysiology() = default;

    void configure(bool manned, bool hasGSuit, std::uint64_t seed = 0, double seatReclineDeg = 13.0) noexcept;
    void reset() noexcept;

    /// Advance physiological state by `dtS` seconds under normal load factor `loadFactorG` (+Gz).
    /// Returns true if G-LOC state transitioned (entered or exited G-LOC) on this step.
    bool step(double loadFactorG, double dtS) noexcept;

    bool manned() const noexcept { return state_.manned; }
    const PilotPhysiologySpec& spec() const noexcept { return spec_; }
    const PilotPhysiologyState& state() const noexcept { return state_; }

private:
    PilotPhysiologySpec spec_{};
    PilotPhysiologyState state_{};
    double prevLoadFactorG_ = 1.0;
    double recoveryRampRemainingS_ = 0.0;
    double negReserve_ = 1.0;
    double pushPullDebtG_ = 0.0;
    double gSuitInflation01_ = 0.0;
    double glocDurationJitterS_ = 0.0;
};

} // namespace fsim::sim
