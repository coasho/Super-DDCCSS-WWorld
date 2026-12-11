#pragma once

// Physiological pilot G-tolerance, anti-G straining maneuver (AGSM) fatigue,
// push-pull baroreceptor effect (Banks 1994/1995), greyout / blackout / redout,
// G-induced Loss of Consciousness (G-LOC) aligned with Stoll (1956), Burton (1988),
// and Whinnery USAF centrifuge curves, plus high-altitude cabin pressurization
// (MIL-STD-3050 / MIL-E-18927E), alveolar O2 / Severinghaus (1979) SaO2 dissociation,
// and USAF AFI 11-403 / FAA AC 61-107B Time of Useful Consciousness (TUC) hypoxia.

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
    // Cabin pressurization & oxygen system (MIL-STD-3050 / MIL-E-18927E / FAR 25.841)
    bool pressurized = true;            ///< Cockpit/cabin pressurization fitted
    double maxCabinDiffPa = 34473.8;    ///< Max structural differential pressure (5.0 psi fighter / 8.6 psi transport)
    double cabinIsobaricPa = 75262.0;   ///< Isobaric schedule floor (8,000 ft ISA = 75.26 kPa)
    bool hasOxygenMask = true;          ///< OBOGS / diluter-demand oxygen mask with emergency pressure-breathing
    bool hasPressureSuit = false;       ///< Full pressure suit (e.g. U-2S S1034, ~3.5 psi minimum suit pressure)
};

/// Live physiological telemetry of the pilot.
struct PilotPhysiologyState {
    bool manned = false;
    double loadFactorG = 1.0;          ///< Latest vertical load factor +Gz experienced
    double bloodSupply = 1.0;          ///< Cerebral/retinal perfusion reserve in [0, 1]
    double stamina = 1.0;              ///< AGSM anaerobic stamina reserve in [0, 1]
    double effectiveToleranceG = 7.5;  ///< Instantaneous +Gz tolerance (resting + G-suit + AGSM - onset lag)
    double controlAuthority = 1.0;     ///< Pilot stick/rudder control authority in [0, 1] (0 during G-LOC / hypoxia LOC)
    bool greyout = false;              ///< Peripheral vision loss (bloodSupply < 0.55)
    bool blackout = false;             ///< Complete vision loss while still conscious (bloodSupply < 0.25)
    bool gloc = false;                 ///< Unconscious (G-induced Loss of Consciousness)
    bool redout = false;               ///< Negative-G venous congestion (bloodSupply < 0.55 under -Gz)
    double incapacitationRemainingS = 0.0;
    std::uint32_t glocEvents = 0;
    // High-altitude cabin pressurization & hypoxia state (Pass 22)
    double cabinPressurePa = 101325.0;  ///< Live cockpit/cabin static pressure (Pa)
    double alveolarPo2MmHg = 101.9;     ///< Alveolar oxygen partial pressure P_AO2 (mmHg)
    double bloodO2Saturation = 0.976;   ///< Arterial oxyhemoglobin saturation SaO2 in [0, 1] (Severinghaus 1979)
    double oxygenReserve = 1.0;         ///< Useful-consciousness oxygen reserve in [0, 1] (USAF AFI 11-403 TUC)
    bool cabinDepressurized = false;    ///< True when cabin lost differential pressure (breach / decompression)
    bool hypoxia = false;               ///< Hypoxic cognitive/motor degradation active (oxygenReserve < 0.60)
    bool hypoxicIncapacitation = false; ///< Unconscious due to high-altitude hypoxia (oxygenReserve <= 0)
    std::uint32_t hypoxiaEvents = 0;
};

/// Stateful per-vehicle pilot G-LOC, hypoxia & visual/control degradation model.
class PilotPhysiology {
public:
    PilotPhysiology() = default;

    void configure(bool manned, bool hasGSuit, std::uint64_t seed = 0, double seatReclineDeg = 13.0) noexcept;
    void configurePressurization(bool pressurized, double maxCabinDiffPa, bool hasOxygenMask,
                                 bool hasPressureSuit = false) noexcept;
    void reset() noexcept;

    /// Advance physiological state by `dtS` seconds under normal load factor `loadFactorG` (+Gz) at sea-level intact cabin.
    /// Returns true if consciousness state transitioned on this step.
    bool step(double loadFactorG, double dtS) noexcept;

    /// Full physiological step with ambient barometric pressure (Pa), cabin hull breach flag, and oxygen supply state.
    /// Returns true if consciousness state (G-LOC or hypoxic incapacitation) transitioned on this step.
    bool step(double loadFactorG, double dtS, double ambientPressurePa,
              bool cabinBreached, bool oxygenSupplied = true) noexcept;

    bool manned() const noexcept { return state_.manned; }
    const PilotPhysiologySpec& spec() const noexcept { return spec_; }
    const PilotPhysiologyState& state() const noexcept { return state_; }

    /// ICAO ISA barometric pressure (Pa) at altitude MSL (m) given sea-level temperature (K) & pressure (Pa).
    static double isaPressurePa(double altitudeMslM, double seaLevelTempK = 288.15,
                                double seaLevelPressurePa = 101325.0) noexcept;
    /// Inverse ICAO ISA pressure altitude (m) corresponding to barometric pressure (Pa).
    static double pressureAltitudeM(double pressurePa) noexcept;
    /// Equilibrium cabin static pressure (Pa) under MIL-STD-3050 / FAR 25.841 schedule.
    static double targetCabinPressurePa(double ambientPa, bool pressurized, double maxCabinDiffPa,
                                        double cabinIsobaricPa, bool breached) noexcept;
    /// Alveolar Gas Equation P_AO2 (mmHg) with water vapor (47 mmHg) and hypoxic hyperventilation P_ACO2/R.
    static double alveolarPo2MmHg(double cabinPressurePa, double fio2, double positivePressureMmHg = 0.0) noexcept;
    /// Severinghaus (1979) arterial oxyhemoglobin dissociation curve SaO2 in [0, 1] from PO2 (mmHg).
    static double severinghausSao2(double po2MmHg) noexcept;
    /// USAF AFI 11-403 / FAA AC 61-107B Time of Useful Consciousness (s) for air-equivalent altitude (m).
    static double tucSeconds(double equivalentAltM, bool rapidDecompression = false) noexcept;

private:
    PilotPhysiologySpec spec_{};
    PilotPhysiologyState state_{};
    double prevLoadFactorG_ = 1.0;
    double recoveryRampRemainingS_ = 0.0;
    double negReserve_ = 1.0;
    double pushPullDebtG_ = 0.0;
    double gSuitInflation01_ = 0.0;
    double glocDurationJitterS_ = 0.0;
    bool rapidDecompressionLatch_ = false;
};

} // namespace fsim::sim
