#pragma once

// Structural airframe in-flight icing accretion, recovery-temperature aerodynamic heating
// cutoff, anti-ice / de-ice protection classes, and Bragg, Broeren & Blumenthal (2005)
// iced-airfoil drag surge & lift degradation aligned with FAA 14 CFR Part 25 Appendix C.

namespace fsim::sim {

enum class IceProtectionClass {
    None = 0,          ///< Unprotected airframe (e.g. light GA, small UAVs)
    DeIceBoots = 1,    ///< Pneumatic/cyclic de-ice boots (sheds above threshold to residual roughness)
    BleedThermal = 2,  ///< Hot engine bleed-air / thermal anti-ice (evaporates light-to-moderate LWC)
};

struct AirframeIcingSpec {
    IceProtectionClass protection = IceProtectionClass::BleedThermal;
    double refWingAreaM2 = 28.0;     ///< Reference wing area S (m^2) for aero force scaling
    double maxThicknessM = 0.045;    ///< Saturation leading-edge ice thickness (m)
    double collectionEfficiency = 0.45; ///< Mean NACA airfoil droplet impingement efficiency E_c
    double maxDeltaCd = 0.045;       ///< Severe glaze-horn parasitic drag increment (Bragg 2005)
    double maxLiftLossFrac = 0.35;   ///< Severe glaze-horn lift/CL_max degradation fraction (Bragg 2005)
};

struct AirframeIcingState {
    double iceThicknessM = 0.0;      ///< Equivalent leading-edge ice accretion thickness (m)
    double severity01 = 0.0;         ///< Normalized aerodynamic icing severity [0, 1]
    double lwcGm3 = 0.0;             ///< Live ambient supercooled liquid water content (g/m^3)
    double recoveryTempK = 288.15;   ///< Turbulent leading-edge recovery temperature T_rec (K)
    double deltaCd = 0.0;            ///< Active parasitic drag coefficient increment
    double liftLossFrac = 0.0;       ///< Active fractional lift reduction [0, maxLiftLossFrac]
    bool icingActive = false;        ///< True when actively accreting supercooled water
    bool glazeRegime = false;        ///< True when in high-penalty glaze-horn temperature band (-8..0 C)
    // Pitot-static probe icing blockage & compressible air-data corruption (FAA AC 91-74 / SAE AS8020 / BEA AF447)
    double pitotIce01 = 0.0;         ///< Normalized Pitot probe orifice ice accretion [0, 1]
    double pitotTrappedTotalPa = 0.0; ///< Latched total pressure P_t (Pa) when ram+drain freeze shut (Stage 2)
    bool pitotRamBlocked = false;    ///< Stage 1+: ram inlet plugged (drain open -> q_c vents to 0)
    bool pitotDrainBlocked = false;  ///< Stage 2: both ram & drain frozen shut (Pitot acts as altimeter)
    bool pitotHeatActive = true;     ///< Effective Pitot heater availability on last step
    bool airDataCorrupted = false;   ///< True whenever Pitot blockage invalidates indicated CAS/TAS/Mach
    // HP compressor thermal anti-ice bleed-air thrust lapse (Mattingly Ch. 8 / FAR 25 / NATOPS)
    double bleedThrustScale = 1.0;   ///< Multiplicative thrust scale [0.925, 1.0] when BleedThermal anti-ice draws HP air
    bool bleedAntiIceOn = false;     ///< True while BleedThermal engine/wing anti-ice valves are actively drawing bleed
};

struct AirframeIcingEnv {
    double altitudeMslM = 0.0;
    double airspeedTrueMs = 0.0;
    double mach = 0.0;
    double seaLevelTempK = 288.15;
    double cloudCover = 0.0;         ///< [0, 1]
    double cloudBaseM = 2000.0;
    double precipitation = 0.0;      ///< [0, 1]
    bool onGround = false;
    bool antiIceActive = true;       ///< Bleed/boot system operative (false if engine/system failed)
    double ambientPressurePa = 101325.0; ///< Live ambient static pressure P_s (Pa) for Pitot P_t trapping
    bool pitotHeatActive = true;     ///< Pitot electric heater operative (false on electrical/engine failure)
};

/// Stateful per-aircraft airframe structural icing model.
class AirframeIcing {
public:
    AirframeIcing() = default;

    void configure(IceProtectionClass protection, double refWingAreaM2) noexcept;
    void reset() noexcept;

    /// Advance ice accretion/melting by `dtS` seconds under current flight & atmospheric state.
    void step(const AirframeIcingEnv& env, double dtS) noexcept;

    bool hasIce() const noexcept { return state_.iceThicknessM > 1e-6; }
    bool hasPitotIce() const noexcept { return state_.pitotIce01 > 1e-6; }
    const AirframeIcingSpec& spec() const noexcept { return spec_; }
    const AirframeIcingState& state() const noexcept { return state_; }

    /// ICAO ISA static ambient air temperature (K) at altitude MSL (m).
    static double staticTemperatureK(double altitudeMslM, double seaLevelTempK = 288.15) noexcept;
    /// Turbulent boundary-layer recovery temperature T_rec = T_s * (1 + 0.89 * 0.2 * M^2) (K).
    static double recoveryTemperatureK(double staticTempK, double mach) noexcept;
    /// FAA 14 CFR Part 25 Appendix C supercooled liquid water content LWC (g/m^3).
    static double supercooledLwcGm3(double altitudeMslM, double staticTempK,
                                    double cloudCover, double cloudBaseM, double precipitation) noexcept;
    /// FAA 14 CFR Part 25 Appendix D high-altitude glaciated convective ice-crystal content IWC (g/m^3).
    static double iceCrystalContentGm3(double altitudeMslM, double staticTempK,
                                       double cloudCover, double precipitation) noexcept;
    /// Exact ICAO Doc 7488 / NASA RP-1046 compressible Pitot indicated airspeed & Mach when blocked.
    /// Stage 1 (drainBlocked == false): Pitot vents to ambient static pressure -> CAS = TAS = Mach = 0.
    /// Stage 2 (drainBlocked == true): trapped P_t vs live ambient P_s yields Pitot-as-altimeter readout.
    static void computeBlockedAirData(bool drainBlocked, double trappedTotalPa,
                                      double ambientPressurePa, double staticTempK,
                                      double& outCasMs, double& outTasMs, double& outMach) noexcept;

private:
    AirframeIcingSpec spec_{};
    AirframeIcingState state_{};
    double glazeShare_ = 0.0; ///< Running glaze-fraction weight [0=rime, 1=glaze] of accumulated ice
};

} // namespace fsim::sim
