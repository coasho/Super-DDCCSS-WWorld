#pragma once

// Jet turbine inlet-distortion compressor stall / surge, high-altitude low-pressure
// combustor flameout, and MIL-E-5007D / NATOPS windmill airstart relight envelope.
// Aligned with SAE ARP1420 (inlet total-pressure distortion DC(60) from high AoA,
// asymmetric sideslip, and rapid slam-throttle transients) and F100/F110/F404/CFM56
// flight manual airstart envelopes.

namespace fsim::sim {

enum class TurbineClass {
    Disabled = 0,       ///< Electric UAV, piston GA, turboprop, helicopter, surface unit
    AgileFighter = 1,   ///< Supersonic/LEX high-AoA tactical fighter inlet + FADEC
    SubsonicTransport = 2, ///< High-bypass subsonic podded turbofan (transport/tanker/bomber)
    HighAltRecon = 3,   ///< Ultra-high-altitude subsonic turbofan (U-2S F118-GE-101)
};

struct TurbineStallSpec {
    bool enabled = false;
    TurbineClass turbineClass = TurbineClass::Disabled;
    double alphaOnsetRad = 0.5585053606381855; ///< ~32 deg AoA inlet lip separation onset (rad)
    double betaDeadbandRad = 0.13962634015954636; ///< ~8 deg sideslip deadband (rad)
    double sideslipWeight = 1.8;               ///< Asymmetric inlet sideslip distortion multiplier
    double flameoutPressurePa = 3800.0;        ///< Ambient static pressure combustor extinction floor (Pa)
    double relightCeilingM = 9200.0;           ///< Max windmill airstart altitude (m MSL, ~30,000 ft)
    double relightCasMinMs = 115.0;            ///< Min windmill core-spinup KCAS (~225 kt)
    double relightCasMaxMs = 240.0;            ///< Max windmill flame-stabilization KCAS (~465 kt)
    double relightTimeS = 5.5;                 ///< Sustained in-envelope spool-up & ignition time (s)
};

struct TurbineStallState {
    double surgeMargin = 1.0;        ///< Normalized compressor surge margin [0, 1]
    double distortionIndex = 0.0;    ///< Effective inlet distortion severity (>= 0)
    double thrustScale = 1.0;        ///< Multiplicative commanded-throttle scale [0, 1]
    double stallExposureS = 0.0;     ///< Cumulative unrecovered surge dwell time (s)
    double relightProgress = 0.0;    ///< Windmill airstart spool/ignition progress [0, 1]
    bool stalled = false;            ///< Active pulsating compressor stall / surge
    bool flamedOut = false;          ///< Combustor extinguished; requires windmill relight
};

struct TurbineStallEnv {
    double alphaRad = 0.0;
    double betaRad = 0.0;
    double airspeedTrueMs = 0.0;
    double airspeedCalibratedMs = 0.0;
    double altitudeMslM = 0.0;
    double airPressurePa = 101325.0;
    double throttle = 0.0;           ///< Mean commanded throttle [0, 1]
    bool onGround = false;
    double rainRateMmH = 0.0;        ///< Ambient liquid rain rate (mm/h) for FAA 14 CFR 33.78 water ingestion
};

/// Stateful per-aircraft turbine inlet-distortion compressor stall & windmill relight model.
class TurbineStallModel {
public:
    TurbineStallModel() = default;

    void configure(TurbineClass cls) noexcept;
    void reset() noexcept;

    /// Advance compressor surge margin, stall/flameout transitions, and windmill relight by `dtS` seconds.
    void step(const TurbineStallEnv& env, double dtS) noexcept;

    /// Record baseline throttle during O(1) normal-flight fast-path skips so slam-rate stays accurate.
    void trackNominalThrottle(double throttle) noexcept;

    /// Inject oxygen-depleted hot cannon propellant gun gas ahead of engine inlets (A-10 / F-14A / F-86).
    /// Distortion scales with propellant mass flux diluted by ambient air density and ram airspeed.
    void injectGunGas(double propellantMassKg, double airDensityKgM3, double airspeedTrueMs) noexcept;

    bool active() const noexcept {
        return state_.stalled || state_.flamedOut || state_.surgeMargin < 0.9999 ||
               state_.stallExposureS > 0.0 || altFlameoutAccumS_ > 0.0 ||
               waterFlameoutAccumS_ > 0.0 || gunGasDistortion_ > 1e-4;
    }

    const TurbineStallSpec& spec() const noexcept { return spec_; }
    const TurbineStallState& state() const noexcept { return state_; }

private:
    TurbineStallSpec spec_{};
    TurbineStallState state_{};
    double prevThrottle_ = 0.65;
    bool hasPrevThrottle_ = false;
    double stallPhaseS_ = 0.0;
    double stallClearAccumS_ = 0.0;
    double altFlameoutAccumS_ = 0.0;
    double waterFlameoutAccumS_ = 0.0;
    double gunGasDistortion_ = 0.0;
};

} // namespace fsim::sim
