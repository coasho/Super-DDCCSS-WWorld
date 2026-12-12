#include "simulation/environment/Builtin.h"

#include "foundation/core/Geodesy.h"
#include "foundation/core/Log.h"
#include "foundation/core/Units.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace fsim::effects {

void GaussianSensorNoise::apply(EffectContext& ctx) {
    auto& s = ctx.sensed.state;
    Rng& rng = ctx.rng;
    if (positionSigmaM > 0.0) {
        const double north = rng.normal() * positionSigmaM, east = rng.normal() * positionSigmaM;
        geo::offsetLatLon(s.latitudeRad, s.longitudeRad, north, east, s.latitudeRad, s.longitudeRad);
        ctx.sensed.positionErrorM = std::hypot(north, east);
    }
    if (altitudeSigmaM > 0.0) {
        const double dz = rng.normal() * altitudeSigmaM;
        s.altitudeMslM += dz;
        s.altitudeAglM += dz;
    }
    if (velocitySigmaMs > 0.0)
        for (double& v : s.velocityNedMs) v += rng.normal() * velocitySigmaMs;
    if (attitudeSigmaRad > 0.0)
        for (double& e : s.eulerRad) e += rng.normal() * attitudeSigmaRad;
    if (rateSigmaRadS > 0.0)
        for (double& r : s.angularRateBodyRadS) r += rng.normal() * rateSigmaRadS;
    if (airspeedSigmaMs > 0.0) s.airspeedTrueMs = std::max(0.0, s.airspeedTrueMs + rng.normal() * airspeedSigmaMs);
}

void SensorLatency::apply(EffectContext& ctx) {
    history_.push_back(ctx.state);
    while (history_.size() > delaySteps_ + 1) history_.pop_front();
    ctx.sensed.state = history_.front();
}

void WindGusts::apply(EffectContext& ctx) {
    const double t = ctx.simTime;
    if (nextAt_ < 0.0) nextAt_ = t + ctx.rng.uniform(0.0, meanIntervalS);
    if (!active_ && t >= nextAt_) {
        active_ = true;
        startAt_ = t;
        magnitude_ = ctx.rng.uniform(0.3, 1.0) * peakMs;
        const double az = ctx.rng.uniform(0.0, 2.0 * units::kPi), el = ctx.rng.uniform(-0.3, 0.3);
        direction_[0] = std::cos(el) * std::cos(az);
        direction_[1] = std::cos(el) * std::sin(az);
        direction_[2] = std::sin(el);
        nextAt_ = t + durationS + ctx.rng.uniform(0.5, 1.5) * meanIntervalS;
    }
    if (!active_) return;
    const double phase = (t - startAt_) / durationS;
    if (phase >= 1.0) {
        active_ = false;
        return;
    }
    const double g = magnitude_ * 0.5 * (1.0 - std::cos(2.0 * units::kPi * phase)); // 1 - cosine envelope
    ctx.addWindNed(g * direction_[0], g * direction_[1], g * direction_[2]);
}

void GnssDegradation::apply(EffectContext& ctx) {
    const double t = ctx.simTime;
    if (t < outageUntil_) {
        ctx.sensed.gnssValid = false;
        return;
    }
    if (ctx.rng.uniform() < lossProbabilityPerS * ctx.dt) {
        outageUntil_ = t + outageS;
        ctx.sensed.gnssValid = false;
        return;
    }
    // Bounded random walk of the fix.
    const double step = driftM * 0.05 * std::sqrt(std::max(ctx.dt, 1e-6));
    for (double& b : bias_) b = std::clamp(b + ctx.rng.normal() * step, -driftM, driftM);
    auto& s = ctx.sensed.state;
    geo::offsetLatLon(s.latitudeRad, s.longitudeRad, bias_[0], bias_[1], s.latitudeRad, s.longitudeRad);
    ctx.sensed.positionErrorM = std::hypot(bias_[0], bias_[1]);
}

void WindShearProfile::apply(EffectContext& ctx) {
    const double altMsl = std::max(0.0, std::isfinite(ctx.state.altitudeMslM) ? ctx.state.altitudeMslM : 0.0);
    const double altAgl = std::max(0.0, std::isfinite(ctx.state.altitudeAglM) ? ctx.state.altitudeAglM : altMsl);

    // 1. Logarithmic surface boundary layer with hemisphere-aware Ekman veering (0..1000 m AGL).
    double wNorth = 0.0;
    double wEast = 0.0;
    if (surfaceWindMs > 0.0) {
        const double z0 = std::clamp(surfaceRoughnessM, 1e-4, 2.0);
        const double zEff = std::clamp(altAgl, std::max(1.0, z0 * 2.0), 1000.0);
        const double logScale = std::log(zEff / z0) / std::max(std::log(10.0 / z0), 0.2);
        const double speed = surfaceWindMs * std::clamp(logScale, 0.25, 2.2);
        const double hemiSign = (ctx.state.latitudeRad < 0.0) ? -1.0 : 1.0;
        const double ekmanFrac = std::clamp(altAgl / 1000.0, 0.0, 1.0);
        const double fromRad = (surfaceFromDeg + hemiSign * ekmanVeerDeg * ekmanFrac) * units::kDegreesToRadians;
        // Meteorological FROM direction -> wind blows TOWARD (fromRad + pi).
        wNorth += -speed * std::cos(fromRad);
        wEast += -speed * std::sin(fromRad);
    }

    // 2. Upper-tropospheric Gaussian Jet Stream core centered at jetAltitudeM.
    if (jetSpeedMs > 0.0 && jetHalfWidthM > 10.0) {
        const double dz = (altMsl - jetAltitudeM) / jetHalfWidthM;
        const double jetFrac = std::exp(-0.5 * dz * dz);
        // Taper jet contribution smoothly to zero near the ground (< 500 m AGL).
        const double aglMask = std::clamp(altAgl / 500.0, 0.0, 1.0);
        const double speed = jetSpeedMs * jetFrac * aglMask;
        const double fromRad = jetFromDeg * units::kDegreesToRadians;
        wNorth += -speed * std::cos(fromRad);
        wEast += -speed * std::sin(fromRad);
    }

    // World::preStep adds the flat global environment wind (-env.windSpeedMs * [cos, sin]) whenever
    // !ctx.windOverride(). When this profile explicitly specifies a surface boundary layer (surfaceWindMs > 0),
    // subtract that flat ambient vector so total wind equals the exact Ekman + jet-stream profile instead of
    // double-counting surface wind, while still allowing DrydenTurbulence & WindGusts to add in any order!
    if (surfaceWindMs > 0.0 && std::isfinite(ctx.environment.windSpeedMs) && ctx.environment.windSpeedMs > 0.0) {
        const double envFromRad = ctx.environment.windDirectionDeg * units::kDegreesToRadians;
        wNorth -= -ctx.environment.windSpeedMs * std::cos(envFromRad);
        wEast -= -ctx.environment.windSpeedMs * std::sin(envFromRad);
    }

    ctx.addWindNed(wNorth, wEast, 0.0);
}

namespace {

/// Advance exact critically damped 2nd-order MIL-F-8785C Dryden transverse state (x1, x2)
/// using exact matrix exponential exp(A*dt) and exact Lyapunov steady-state covariance Cholesky,
/// guaranteeing Var(output) == sigma^2 at any dt with unconditional numerical stability.
double stepDrydenTransverse(double& x1, double& x2, double omega, double dt, double sigma, Rng& rng) noexcept {
    if (!(sigma > 0.0) || !(omega > 0.0) || !(dt > 0.0)) return 0.0;
    const double u = omega * dt;
    const double e = std::exp(-u);
    const double f00 = e * (1.0 + u);
    const double f01 = e * dt;
    const double f10 = -e * omega * u;
    const double f11 = e * (1.0 - u);

    // Steady-state covariance P_inf = diag(0.5, 0.5 * omega^2).
    // Discrete noise covariance Q = P_inf - F * P_inf * F^T.
    const double p1 = 0.5;
    const double p2 = 0.5 * omega * omega;
    const double q00 = std::max(0.0, p1 - (f00 * f00 * p1 + f01 * f01 * p2));
    const double q01 = -(f00 * f10 * p1 + f01 * f11 * p2);
    const double q11 = std::max(0.0, p2 - (f10 * f10 * p1 + f11 * f11 * p2));

    const double l00 = std::sqrt(q00);
    const double l10 = (l00 > 1e-12) ? (q01 / l00) : 0.0;
    const double l11 = std::sqrt(std::max(0.0, q11 - l10 * l10));

    const double n1 = rng.normal();
    const double n2 = rng.normal();
    const double nextX1 = f00 * x1 + f01 * x2 + l00 * n1;
    const double nextX2 = f10 * x1 + f11 * x2 + l10 * n1 + l11 * n2;
    x1 = nextX1;
    x2 = nextX2;

    // Exact transverse output: y = sigma * (x1 / sqrt(2) + sqrt(3/2) * x2 / omega)
    constexpr double kInvSqrt2 = 0.7071067811865475244;
    constexpr double kSqrtThreeHalves = 1.2247448713915890491;
    return sigma * (kInvSqrt2 * x1 + kSqrtThreeHalves * (x2 / omega));
}

// Exact digitized MIL-F-8785C Figure 7 (p. 49) high-altitude turbulence intensity table
// matching NASA/JSBSim FGWinds::POE_Table (rows: POE index 1..7 = 10^-1..10^-7; cols: altitude ft; values: sigma ft/s).
constexpr double kMil8785AltFt[12] = {
    500.0, 1750.0, 3750.0, 7500.0, 15000.0, 25000.0, 35000.0, 45000.0, 55000.0, 65000.0, 75000.0, 80000.0
};
constexpr double kMil8785PoeSigmaFtS[8][12] = {
    { 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0}, // idx 0 (calm)
    { 3.2,  2.2,  1.5,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0}, // idx 1 (10^-1)
    { 4.2,  3.6,  3.3,  1.6,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0}, // idx 2 (10^-2)
    { 6.6,  6.9,  7.4,  6.7,  4.6,  2.7,  0.4,  0.0,  0.0,  0.0,  0.0,  0.0}, // idx 3 (10^-3, Light)
    { 8.6,  9.6, 10.6, 10.1,  8.0,  6.6,  5.0,  4.2,  2.7,  0.0,  0.0,  0.0}, // idx 4 (10^-4, Moderate)
    {11.8, 13.0, 16.0, 15.1, 11.6,  9.7,  8.1,  8.2,  7.9,  4.9,  3.2,  2.1}, // idx 5 (10^-5)
    {15.6, 17.6, 23.0, 23.6, 22.1, 20.0, 16.0, 15.1, 12.1,  7.9,  6.2,  5.1}, // idx 6 (10^-6, Severe)
    {18.7, 21.5, 28.4, 30.2, 30.7, 31.0, 25.2, 23.1, 17.5, 10.7,  8.4,  7.2}, // idx 7 (10^-7, Extreme)
};

// Bilinear interpolation of MIL-F-8785C Fig. 7 sigma (converted to m/s) from W20 (m/s) and altitude (m MSL).
// Maps MIL-F-8785C / JSBSim standard W20 anchors: 0 -> idx 0, 15 kt (7.717 m/s, Light) -> idx 3,
// 30 kt (15.433 m/s, Moderate) -> idx 4, 45 kt (23.150 m/s, Severe) -> idx 6, 60 kt (30.867 m/s) -> idx 7.
double mil8785HighAltSigmaMs(double wind20ftMs, double altMslM) noexcept {
    if (!(wind20ftMs > 0.0)) return 0.0;
    const double wKt = wind20ftMs / 0.5144444444444445;
    double poeIdx = 0.0;
    if (wKt <= 15.0) {
        poeIdx = (wKt / 15.0) * 3.0;
    } else if (wKt <= 30.0) {
        poeIdx = 3.0 + ((wKt - 15.0) / 15.0) * 1.0;
    } else if (wKt <= 45.0) {
        poeIdx = 4.0 + ((wKt - 30.0) / 15.0) * 2.0;
    } else {
        poeIdx = std::min(7.0, 6.0 + ((wKt - 45.0) / 15.0) * 1.0);
    }

    const int r0 = std::clamp(static_cast<int>(std::floor(poeIdx)), 0, 6);
    const int r1 = r0 + 1;
    const double rf = std::clamp(poeIdx - static_cast<double>(r0), 0.0, 1.0);

    const double altFt = std::clamp(altMslM / 0.3048, kMil8785AltFt[0], kMil8785AltFt[11]);
    int c0 = 0;
    while (c0 < 10 && altFt > kMil8785AltFt[c0 + 1]) ++c0;
    const int c1 = c0 + 1;
    const double cf = std::clamp((altFt - kMil8785AltFt[c0]) / (kMil8785AltFt[c1] - kMil8785AltFt[c0]), 0.0, 1.0);

    const double v0 = kMil8785PoeSigmaFtS[r0][c0] + (kMil8785PoeSigmaFtS[r0][c1] - kMil8785PoeSigmaFtS[r0][c0]) * cf;
    const double v1 = kMil8785PoeSigmaFtS[r1][c0] + (kMil8785PoeSigmaFtS[r1][c1] - kMil8785PoeSigmaFtS[r1][c0]) * cf;
    return (v0 + (v1 - v0) * rf) * 0.3048;
}

} // namespace

void DrydenTurbulence::apply(EffectContext& ctx) {
    const double dt = ctx.dt;
    if (!(dt > 0.0) || !(wind20ftMs > 0.0) || !(scaleMultiplier > 0.0)) return;

    const double hAgl = std::max(3.0, std::isfinite(ctx.state.altitudeAglM) ? ctx.state.altitudeAglM : 300.0);
    const double hMsl = std::max(0.0, std::isfinite(ctx.state.altitudeMslM) ? ctx.state.altitudeMslM : hAgl);
    const double speed = std::max(15.0, std::isfinite(ctx.state.airspeedTrueMs) ? ctx.state.airspeedTrueMs : 100.0);

    // MIL-F-8785C low-altitude (< 1000 ft = 304.8 m AGL, Figs. 10-11) vs medium/high-altitude (>= 2000 ft = 609.6 m, Fig. 7).
    const double hLow = std::clamp(hAgl, 3.0, 304.8);
    const double denom = 0.177 + 0.00270013 * hLow; // 0.000823 ft^-1 converted to m^-1
    const double luLow = hLow / std::pow(denom, 1.2);
    const double lwLow = hLow;
    const double swLow = 0.1 * wind20ftMs;
    const double suLow = swLow / std::pow(denom, 0.4);

    // Medium/high-altitude isotropic regime (MIL-F-8785C Sec. 3.7.2.1 L = 1750 ft = 533.4 m; Fig. 7 sigma(POE, h)).
    constexpr double kLHigh = 533.4;
    const double sHigh = mil8785HighAltSigmaMs(wind20ftMs, hMsl);

    const double blend = std::clamp((hAgl - 304.8) / (609.6 - 304.8), 0.0, 1.0);
    const double lu = std::max(3.0, luLow + (kLHigh - luLow) * blend);
    const double lv = lu;
    const double lw = std::max(3.0, lwLow + (kLHigh - lwLow) * blend);
    const double su = (suLow + (sHigh - suLow) * blend) * scaleMultiplier;
    const double sv = su;
    const double sw = (swLow + (sHigh - swLow) * blend) * scaleMultiplier;

    // 1. Longitudinal gust u_g (exact 1st-order Gauss-Markov)
    const double alphaU = std::exp(-dt * speed / lu);
    ug_ = alphaU * ug_ + su * std::sqrt(std::max(0.0, 1.0 - alphaU * alphaU)) * ctx.rng.normal();

    // 2. Lateral v_g & vertical w_g gusts (exact 2nd-order MIL-F-8785C transverse Dryden filters)
    const double vg = stepDrydenTransverse(vx1_, vx2_, speed / lv, dt, sv, ctx.rng);
    const double wg = stepDrydenTransverse(wx1_, wx2_, speed / lw, dt, sw, ctx.rng);

    // Rotate along-track / cross-track gusts into NED via vehicle heading.
    const double psi = std::isfinite(ctx.state.eulerRad[2]) ? ctx.state.eulerRad[2] : 0.0;
    const double c = std::cos(psi), s = std::sin(psi);
    const double wN = ug_ * c - vg * s;
    const double wE = ug_ * s + vg * c;
    ctx.addWindNed(wN, wE, wg);
}

void Microburst::evaluateLocalNed(double northM, double eastM, double altAglM,
                                  double peakOutflowMs, double coreRadiusM, double peakOutflowHeightM,
                                  double& outNorthMs, double& outEastMs, double& outDownMs) noexcept {
    outNorthMs = outEastMs = outDownMs = 0.0;
    if (!std::isfinite(northM) || !std::isfinite(eastM) || !std::isfinite(altAglM) ||
        !std::isfinite(peakOutflowMs) || !std::isfinite(coreRadiusM) || !std::isfinite(peakOutflowHeightM)) {
        return;
    }
    if (!(peakOutflowMs > 0.0) || !(coreRadiusM > 10.0) || !(peakOutflowHeightM > 1.0) || !(altAglM > 0.0)) {
        return;
    }
    const double rSq = northM * northM + eastM * eastM;
    const double invR = 1.0 / coreRadiusM;
    const double u = rSq * invR * invR; // (r / R)^2
    // Fast O(1) cutoff outside 4.5*R (exp((1 - 20.25)/2) < 6.6e-5) or above storm shaft top (2500 m AGL).
    if (u > 20.25 || altAglM > 2500.0) return;

    // NASA TM-104053 (Vicroy 1991) boundary-layer shaping constants: peak of p(z) lies at z / z_max ~= 1.000.
    constexpr double kC1 = -0.15;
    constexpr double kC2 = -3.2175;
    // Exact analytical maximum of p(zeta) = exp(c1*zeta) - exp(c2*zeta) at zeta_pk = ln(c2/c1) / (c1 - c2).
    constexpr double kPMax = 0.8206533638699313;

    const double zeta = altAglM / peakOutflowHeightM;
    const double e1 = std::exp(kC1 * zeta);
    const double e2 = std::exp(kC2 * zeta);
    const double pZ = e1 - e2;
    const double qZ = peakOutflowHeightM * ((e1 - 1.0) / kC1 - (e2 - 1.0) / kC2);

    const double radialEnv = std::exp(0.5 * (1.0 - u));
    const double scale = peakOutflowMs / (coreRadiusM * kPMax);
    // Upper-shaft taper only above 1500 m AGL so the entire 0..1500 m approach/takeoff hazard zone is
    // strictly divergence-free (div V == 0 to machine precision).
    double topTaper = 1.0;
    if (altAglM > 1500.0) {
        const double t = std::clamp((altAglM - 1500.0) / 1000.0, 0.0, 1.0);
        topTaper = 0.5 * (1.0 + std::cos(units::kPi * t));
    }

    // V_r / r = scale * radialEnv * p(z) (analytic, singularity-free at r == 0).
    const double vrOverR = scale * radialEnv * pZ * topTaper;
    outNorthMs = vrOverR * northM;
    outEastMs = vrOverR * eastM;
    // Positive NED Down = downdraft inside r < sqrt(2)*R, weak toroidal-vortex updraft ring outside r > sqrt(2)*R.
    outDownMs = scale * (2.0 - u) * radialEnv * qZ * topTaper;
}

void Microburst::apply(EffectContext& ctx) {
    if (!(peakOutflowMs > 0.0) || !(coreRadiusM > 10.0) || !(peakOutflowHeightM > 1.0)) return;
    double lifeGain = 1.0;
    if (durationS > 0.0) {
        const double elapsed = ctx.simTime - startTimeS;
        if (elapsed <= 0.0 || elapsed >= durationS) return;
        const double phase = elapsed / durationS;
        lifeGain = 0.5 * (1.0 - std::cos(2.0 * units::kPi * phase));
    }
    const double altAgl = std::isfinite(ctx.state.altitudeAglM) ? ctx.state.altitudeAglM : ctx.state.altitudeMslM;
    if (!(altAgl > 0.0) || altAgl > 2500.0) return;

    const double cLatRad = centerLatitudeDeg * units::kDegreesToRadians;
    const double cLonRad = centerLongitudeDeg * units::kDegreesToRadians;
    double northM = 0.0, eastM = 0.0;
    geo::localNorthEastM(cLatRad, cLonRad, ctx.state.latitudeRad, ctx.state.longitudeRad, northM, eastM);

    double wN = 0.0, wE = 0.0, wD = 0.0;
    evaluateLocalNed(northM, eastM, altAgl, peakOutflowMs * lifeGain, coreRadiusM, peakOutflowHeightM, wN, wE, wD);
    if (wN != 0.0 || wE != 0.0 || wD != 0.0) {
        ctx.addWindNed(wN, wE, wD);
    }
}

std::unique_ptr<Effect> createBuiltinEffect(std::string_view id, const std::vector<std::pair<std::string, double>>& params) {
    std::vector<bool> matched(params.size(), false);
    auto get = [&](const char* name, double& target) {
        for (std::size_t i = 0; i < params.size(); ++i) {
            if (params[i].first == name) {
                target = params[i].second;
                matched[i] = true;
            }
        }
    };
    auto warnUnmatched = [&]() {
        for (std::size_t i = 0; i < params.size(); ++i) {
            if (!matched[i]) {
                LOG_WARN("effects") << "builtin effect '" << id << "' ignored unknown parameter '"
                                    << params[i].first << "' (check canonical parameter names)";
            }
        }
    };
    if (id == "gaussian_sensor_noise") {
        auto e = std::make_unique<GaussianSensorNoise>();
        get("position_sigma_m", e->positionSigmaM); get("altitude_sigma_m", e->altitudeSigmaM); get("velocity_sigma_ms", e->velocitySigmaMs);
        get("attitude_sigma_rad", e->attitudeSigmaRad); get("rate_sigma_rad_s", e->rateSigmaRadS); get("airspeed_sigma_ms", e->airspeedSigmaMs);
        warnUnmatched();
        return e;
    }
    if (id == "sensor_latency") {
        double steps = 6.0;
        get("delay_steps", steps);
        warnUnmatched();
        return std::make_unique<SensorLatency>(static_cast<unsigned>(std::max(0.0, steps)));
    }
    if (id == "constant_force") {
        auto e = std::make_unique<ConstantForce>();
        get("force_n_x", e->forceN[0]); get("force_n_y", e->forceN[1]); get("force_n_z", e->forceN[2]);
        get("moment_nm_l", e->momentNm[0]); get("moment_nm_m", e->momentNm[1]); get("moment_nm_n", e->momentNm[2]);
        warnUnmatched();
        return e;
    }
    if (id == "wind_gusts") {
        auto e = std::make_unique<WindGusts>();
        get("mean_interval_s", e->meanIntervalS); get("peak_ms", e->peakMs); get("duration_s", e->durationS);
        warnUnmatched();
        return e;
    }
    if (id == "gnss_degradation") {
        auto e = std::make_unique<GnssDegradation>();
        get("loss_probability_per_s", e->lossProbabilityPerS); get("outage_s", e->outageS); get("drift_m", e->driftM);
        warnUnmatched();
        return e;
    }
    if (id == "wind_shear") {
        auto e = std::make_unique<WindShearProfile>();
        get("surface_wind_ms", e->surfaceWindMs); get("surface_from_deg", e->surfaceFromDeg);
        get("surface_roughness_m", e->surfaceRoughnessM); get("ekman_veer_deg", e->ekmanVeerDeg);
        get("jet_altitude_m", e->jetAltitudeM); get("jet_half_width_m", e->jetHalfWidthM);
        get("jet_speed_ms", e->jetSpeedMs); get("jet_from_deg", e->jetFromDeg);
        warnUnmatched();
        return e;
    }
    if (id == "dryden_turbulence") {
        auto e = std::make_unique<DrydenTurbulence>();
        get("wind_20ft_ms", e->wind20ftMs); get("scale_multiplier", e->scaleMultiplier);
        warnUnmatched();
        return e;
    }
    if (id == "microburst") {
        auto e = std::make_unique<Microburst>();
        get("center_latitude_deg", e->centerLatitudeDeg); get("center_longitude_deg", e->centerLongitudeDeg);
        get("core_radius_m", e->coreRadiusM); get("peak_outflow_ms", e->peakOutflowMs);
        get("peak_outflow_height_m", e->peakOutflowHeightM);
        get("start_time_s", e->startTimeS); get("duration_s", e->durationS);
        warnUnmatched();
        return e;
    }
    return nullptr;
}

} // namespace fsim::effects
