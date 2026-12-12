#pragma once

// Built-in effects (design 9.5). Small and explicit; researchers add their
// own by subclassing effects::Effect.

#include "fsim/Effects.h"
#include "fsim/Export.h"

#include <deque>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fsim::effects {

/// Additive white noise on the sensed state (sigmas; 0 = untouched).
class FSIM_API GaussianSensorNoise final : public Effect {
public:
    const char* id() const noexcept override { return "gaussian_sensor_noise"; }
    void apply(EffectContext& ctx) override;

    double positionSigmaM = 3.0;
    double altitudeSigmaM = 2.0;
    double velocitySigmaMs = 0.3;
    double attitudeSigmaRad = 0.005;
    double rateSigmaRadS = 0.01;
    double airspeedSigmaMs = 0.5;
};

/// Sensors report the state as it was `delaySteps` FDM steps ago.
class FSIM_API SensorLatency final : public Effect {
public:
    explicit SensorLatency(unsigned delaySteps = 6) : delaySteps_(delaySteps) {}
    const char* id() const noexcept override { return "sensor_latency"; }
    void apply(EffectContext& ctx) override;
    void onReset() override { history_.clear(); }

private:
    unsigned delaySteps_;
    std::deque<sim::VehicleState> history_;
};

/// A constant body-frame force and moment (e.g. a towed load, damage asymmetry).
class FSIM_API ConstantForce final : public Effect {
public:
    const char* id() const noexcept override { return "constant_force"; }
    void apply(EffectContext& ctx) override { ctx.addForceBody(forceN[0], forceN[1], forceN[2]); ctx.addMomentBody(momentNm[0], momentNm[1], momentNm[2]); }
    double forceN[3] = {0, 0, 0};
    double momentNm[3] = {0, 0, 0};
};

/// Random discrete gusts on top of the global wind: each gust ramps up, holds
/// and fades (1 - cosine), with random direction and strength.
class FSIM_API WindGusts final : public Effect {
public:
    const char* id() const noexcept override { return "wind_gusts"; }
    void apply(EffectContext& ctx) override;
    void onReset() override { active_ = false; nextAt_ = -1.0; }

    double meanIntervalS = 20.0;
    double peakMs = 6.0;      ///< maximum gust magnitude
    double durationS = 4.0;

private:
    bool active_ = false;
    double nextAt_ = -1.0, startAt_ = 0.0, magnitude_ = 0.0, direction_[3] = {1, 0, 0};
};

/// GNSS degradation: with `lossProbabilityPerS` the fix drops for `outageS`;
/// while valid, a slow random-walk position bias up to `driftM`.
class FSIM_API GnssDegradation final : public Effect {
public:
    const char* id() const noexcept override { return "gnss_degradation"; }
    void apply(EffectContext& ctx) override;
    void onReset() override { outageUntil_ = -1.0; bias_[0] = bias_[1] = 0.0; }

    double lossProbabilityPerS = 0.01;
    double outageS = 5.0;
    double driftM = 10.0;

private:
    double outageUntil_ = -1.0;
    double bias_[2] = {0, 0};
};

/// Altitude-layered atmospheric wind shear profile combining a logarithmic surface
/// boundary layer with Ekman veering and an upper-tropospheric Gaussian jet stream core.
class FSIM_API WindShearProfile final : public Effect {
public:
    const char* id() const noexcept override { return "wind_shear"; }
    void apply(EffectContext& ctx) override;

    double surfaceWindMs = 6.0;      ///< 10 m AGL reference surface wind speed (m/s)
    double surfaceFromDeg = 220.0;   ///< Surface wind FROM direction (deg true)
    double surfaceRoughnessM = 0.03; ///< Aerodynamic roughness length z0 (m)
    double ekmanVeerDeg = 25.0;      ///< Boundary-layer Ekman veering across 0..1000 m AGL (deg)
    double jetAltitudeM = 10500.0;   ///< Jet stream core altitude (m MSL)
    double jetHalfWidthM = 2500.0;   ///< Jet stream vertical Gaussian standard deviation (m)
    double jetSpeedMs = 45.0;        ///< Peak jet stream wind speed (m/s)
    double jetFromDeg = 270.0;       ///< Jet stream wind FROM direction (deg true)
};

/// Continuous deterministic MIL-F-8785C / MIL-HDBK-1797 Dryden atmospheric turbulence
/// with altitude-scheduled integral scale lengths and exact discrete-time covariance.
class FSIM_API DrydenTurbulence final : public Effect {
public:
    const char* id() const noexcept override { return "dryden_turbulence"; }
    void apply(EffectContext& ctx) override;
    void onReset() override {
        ug_ = 0.0;
        vx1_ = vx2_ = 0.0;
        wx1_ = wx2_ = 0.0;
    }

    double wind20ftMs = 7.7;       ///< W20 reference wind at 20 ft AGL (7.7 light, 15.4 moderate, 23.1 severe)
    double scaleMultiplier = 1.0;  ///< Optional dimensionless intensity multiplier

private:
    double ug_ = 0.0;
    double vx1_ = 0.0, vx2_ = 0.0;
    double wx1_ = 0.0, wx2_ = 0.0;
};

/// 3-D axisymmetric divergence-free convective microburst downburst model based on
/// Oseguera & Bowles (1988, NASA TM-100632) and Vicroy (1991, NASA TM-104053):
///   V_r(r, z) = (U_max / p_max) * (r / R) * exp((1 - (r/R)^2) / 2) * (exp(c1 * z/z_m) - exp(c2 * z/z_m))
///   V_z_down(r, z) = (U_max / (R * p_max)) * (2 - (r/R)^2) * exp((1 - (r/R)^2) / 2) * Q(z)
/// where c1 = -0.15, c2 = -3.2175, Q(z) = int_0^z (exp(c1*z'/z_m) - exp(c2*z'/z_m)) dz',
/// guaranteeing exact mass conservation (div V == 0) and zero slip / zero vertical flow at ground z = 0.
class FSIM_API Microburst final : public Effect {
public:
    const char* id() const noexcept override { return "microburst"; }
    void apply(EffectContext& ctx) override;

    /// Pure analytical evaluation of local NED wind velocity (north, east, down in m/s)
    /// at horizontal offset (northM, eastM) from core center and height `altAglM` >= 0.
    static void evaluateLocalNed(double northM, double eastM, double altAglM,
                                 double peakOutflowMs, double coreRadiusM, double peakOutflowHeightM,
                                 double& outNorthMs, double& outEastMs, double& outDownMs) noexcept;

    double centerLatitudeDeg = 0.0;   ///< Downburst core center latitude (deg)
    double centerLongitudeDeg = 0.0;  ///< Downburst core center longitude (deg)
    double coreRadiusM = 900.0;       ///< Radius R of peak horizontal outflow (m; JAWS typical 600..1500 m)
    double peakOutflowMs = 20.0;      ///< Maximum radial outflow speed U_max at (r=R, z=z_max) (m/s)
    double peakOutflowHeightM = 50.0; ///< Height z_max of peak outflow (m AGL; NASA TM-104053 typical 30..80 m)
    double startTimeS = 0.0;          ///< Optional lifecycle start time (s)
    double durationS = 0.0;           ///< Optional lifecycle duration (s; <= 0 means steady / always active)
};

/// Create a built-in effect by id with named parameters (the public fields,
/// snake_case: "position_sigma_m", "delay_steps", "force_n_x", ...). Null if unknown.
FSIM_API std::unique_ptr<Effect> createBuiltinEffect(std::string_view id, const std::vector<std::pair<std::string, double>>& params = {});

} // namespace fsim::effects
