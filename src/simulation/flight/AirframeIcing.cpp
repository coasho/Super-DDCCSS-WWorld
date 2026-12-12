#include "simulation/flight/AirframeIcing.h"

#include <algorithm>
#include <cmath>

namespace fsim::sim {

namespace {
constexpr double kFreezeK = 273.15;
constexpr double kIceDensityKgM3 = 850.0; // Mixed rime/glaze leading-edge ice density (kg/m^3)
constexpr double kSeaLevelPa = 101325.0;
constexpr double kGammaAir = 1.4;
constexpr double kGasConstAir = 287.053;
constexpr double kSeaLevelSoundSpeed = 340.2940650819523;

/// Compressible Pitot impact pressure ratio q_c / P_static (ICAO Doc 7488 / NASA RP-1046).
double pitotImpactPressureRatio(double mach) noexcept {
    if (!std::isfinite(mach) || !(mach > 0.0)) return 0.0;
    const double m2 = mach * mach;
    if (mach <= 1.0) {
        return std::pow(1.0 + 0.2 * m2, 3.5) - 1.0;
    }
    constexpr double kRayleighCoeff = 166.92158009316826;
    const double m4 = m2 * m2;
    const double m7 = m4 * m2 * mach;
    const double d = 7.0 * m2 - 1.0;
    return kRayleighCoeff * m7 / (d * d * std::sqrt(d)) - 1.0;
}

/// Exact inverse of pitotImpactPressureRatio(M): Mach from q_c / P_static.
double pitotMachFromImpactRatio(double qcOverP) noexcept {
    if (!std::isfinite(qcOverP) || !(qcOverP > 0.0)) return 0.0;
    constexpr double kSonicQcOverP = 0.8929291587378541;
    if (qcOverP <= kSonicQcOverP) {
        return std::sqrt(5.0 * (std::pow(qcOverP + 1.0, 2.0 / 7.0) - 1.0));
    }
    constexpr double kRayleighCoeff = 166.92158009316826;
    constexpr double kAsymptoticScale = 1.287559732756452;
    const double targetRatio = qcOverP + 1.0;
    const double logTarget = std::log(targetRatio);
    const double logC = std::log(kRayleighCoeff);
    double m = std::max(1.001, std::sqrt(targetRatio / kAsymptoticScale));
    for (int it = 0; it < 6; ++it) {
        const double m2 = m * m;
        const double d = 7.0 * m2 - 1.0;
        const double g = logC + 7.0 * std::log(m) - 2.5 * std::log(d) - logTarget;
        const double mGp = 7.0 * (2.0 * m2 - 1.0) / d;
        m *= std::exp(-g / mGp);
        if (m < 1.0) m = 1.0;
    }
    return m;
}
} // namespace

double AirframeIcing::staticTemperatureK(double altitudeMslM, double seaLevelTempK) noexcept {
    const double h = std::clamp(std::isfinite(altitudeMslM) ? altitudeMslM : 0.0, -500.0, 32000.0);
    const double t0 = std::clamp(std::isfinite(seaLevelTempK) ? seaLevelTempK : 288.15, 220.0, 330.0);
    if (h <= 11000.0) return std::max(180.0, t0 - 0.0065 * h);
    const double t11 = std::max(180.0, t0 - 0.0065 * 11000.0);
    if (h <= 20000.0) return t11;
    return t11 + 0.001 * (h - 20000.0);
}

double AirframeIcing::recoveryTemperatureK(double staticTempK, double mach) noexcept {
    const double ts = std::max(150.0, std::isfinite(staticTempK) ? staticTempK : 288.15);
    const double m = std::clamp(std::isfinite(mach) ? mach : 0.0, 0.0, 8.0);
    // Turbulent flat-plate/wing recovery factor r = Pr^(1/3) ~= 0.89, (gamma-1)/2 = 0.2 -> 0.178 * M^2
    return ts * (1.0 + 0.178 * m * m);
}

double AirframeIcing::supercooledLwcGm3(double altitudeMslM, double staticTempK,
                                        double cloudCover, double cloudBaseM, double precipitation) noexcept {
    if (!std::isfinite(staticTempK) || staticTempK >= kFreezeK || staticTempK <= 233.15) {
        return 0.0; // Above 0 C: liquid (non-freezing); below -40 C: homogeneous glaciation (dry ice crystals)
    }
    const double cc = std::isfinite(cloudCover) ? std::clamp(cloudCover, 0.0, 1.0) : 0.0;
    const double pr = std::isfinite(precipitation) ? std::clamp(precipitation, 0.0, 1.0) : 0.0;
    if (!(cc > 0.0) && !(pr > 0.0)) return 0.0;

    const double cb = std::isfinite(cloudBaseM) ? std::max(0.0, cloudBaseM) : 2000.0;
    const double h = std::isfinite(altitudeMslM) ? altitudeMslM : 0.0;

    // FAA 14 CFR Part 25 Appendix C temperature scaling: peak supercooled LWC near -2..-10 C,
    // decaying steadily through mixed-phase -15..-30 C to zero by -40 C.
    const double tC = staticTempK - kFreezeK; // in (-40, 0)
    double tempScale = 1.0;
    if (tC < -5.0) {
        tempScale = std::clamp(std::exp((tC + 5.0) / 16.0), 0.0, 1.0);
        if (tC < -30.0) {
            tempScale *= std::clamp((tC + 40.0) / 10.0, 0.0, 1.0);
        }
    }

    double lwc = 0.0;
    if (cc > 0.0) {
        const double thickM = 800.0 + 2200.0 * cc;
        const double cloudTopM = cb + thickM;
        if (h >= cb && h <= cloudTopM) {
            // Peak cloud LWC up to 0.80 g/m^3 for dense overcast/cumuliform clouds (Part 25 App C Continuous Max)
            const double baseCloudLwc = 0.15 * cc + 0.65 * cc * cc;
            lwc += baseCloudLwc * tempScale;
        }
    }
    if (pr > 0.0) {
        const double rainTopM = std::clamp(cb + 1500.0, 1000.0, 8000.0);
        if (h <= rainTopM) {
            // Supercooled freezing rain / drizzle (SLD) envelope below cloud top
            const double sldTempScale = std::clamp(1.0 + tC / 18.0, 0.15, 1.0);
            lwc += 0.60 * std::pow(pr, 1.2) * sldTempScale;
        }
    }
    return std::clamp(lwc, 0.0, 1.6);
}

double AirframeIcing::iceCrystalContentGm3(double altitudeMslM, double staticTempK,
                                           double cloudCover, double precipitation) noexcept {
    // FAA 14 CFR Part 25 Appendix D / BEA AF447 high-altitude glaciated ice-crystal icing (ICI):
    // Dense deep-convective storm anvils/cores (heavy cloud cover + precipitation) between -50 C and -10 C
    // at 6..13.5 km carry high total ice water content (up to ~1.8 g/m^3) that can overwhelm Pitot heaters.
    const double cc = std::isfinite(cloudCover) ? std::clamp(cloudCover, 0.0, 1.0) : 0.0;
    const double pr = std::isfinite(precipitation) ? std::clamp(precipitation, 0.0, 1.0) : 0.0;
    if (cc < 0.75 || pr < 0.55) return 0.0;
    const double h = std::isfinite(altitudeMslM) ? altitudeMslM : 0.0;
    if (h < 5500.0 || h > 14000.0) return 0.0;
    const double tC = (std::isfinite(staticTempK) ? staticTempK : 288.15) - kFreezeK;
    if (tC > -10.0 || tC < -55.0) return 0.0;
    const double convStrength = std::clamp((cc - 0.75) / 0.25, 0.0, 1.0) * std::clamp((pr - 0.55) / 0.45, 0.0, 1.0);
    // Peak ICI between -38 C and -18 C
    double tempWeight = 1.0;
    if (tC > -18.0) tempWeight = std::clamp((-10.0 - tC) / 8.0, 0.0, 1.0);
    else if (tC < -38.0) tempWeight = std::clamp((tC + 55.0) / 17.0, 0.0, 1.0);
    return std::clamp(1.8 * convStrength * tempWeight, 0.0, 1.8);
}

void AirframeIcing::computeBlockedAirData(bool drainBlocked, double trappedTotalPa,
                                          double ambientPressurePa, double staticTempK,
                                          double& outCasMs, double& outTasMs, double& outMach) noexcept {
    if (!drainBlocked) {
        // Stage 1: Ram orifice plugged, drain hole open -> Pitot line equalizes with static pressure (q_c = 0).
        outCasMs = 0.0;
        outTasMs = 0.0;
        outMach = 0.0;
        return;
    }
    const double pAmb = (std::isfinite(ambientPressurePa) && ambientPressurePa > 100.0) ? ambientPressurePa : kSeaLevelPa;
    const double pTrap = (std::isfinite(trappedTotalPa) && trappedTotalPa > 0.0) ? trappedTotalPa : pAmb;
    const double qc = std::max(0.0, pTrap - pAmb);
    if (!(qc > 0.0)) {
        outCasMs = 0.0;
        outTasMs = 0.0;
        outMach = 0.0;
        return;
    }
    const double indMach = pitotMachFromImpactRatio(qc / pAmb);
    const double indCas = kSeaLevelSoundSpeed * pitotMachFromImpactRatio(qc / kSeaLevelPa);
    const double ts = std::clamp(std::isfinite(staticTempK) ? staticTempK : 288.15, 150.0, 350.0);
    const double aLocal = std::sqrt(kGammaAir * kGasConstAir * ts);
    outMach = indMach;
    outCasMs = indCas;
    outTasMs = indMach * aLocal;
}

void AirframeIcing::configure(IceProtectionClass protection, double refWingAreaM2) noexcept {
    spec_ = AirframeIcingSpec{};
    spec_.protection = protection;
    spec_.refWingAreaM2 = std::clamp(std::isfinite(refWingAreaM2) ? refWingAreaM2 : 28.0, 1.0, 600.0);
    reset();
}

void AirframeIcing::reset() noexcept {
    state_ = AirframeIcingState{};
    glazeShare_ = 0.0;
}

void AirframeIcing::step(const AirframeIcingEnv& env, double dtS) noexcept {
    if (!std::isfinite(dtS) || !(dtS > 0.0)) return;
    // Exact O(1) fast-path when clear air and both wing & Pitot are ice-free: zero overhead on clear missions.
    if (!(env.cloudCover > 0.0) && !(env.precipitation > 0.0) && !hasIce() && !hasPitotIce()) {
        state_.lwcGm3 = 0.0;
        state_.icingActive = false;
        state_.glazeRegime = false;
        state_.deltaCd = 0.0;
        state_.liftLossFrac = 0.0;
        state_.severity01 = 0.0;
        state_.pitotIce01 = 0.0;
        state_.pitotRamBlocked = false;
        state_.pitotDrainBlocked = false;
        state_.pitotTrappedTotalPa = 0.0;
        state_.airDataCorrupted = false;
        state_.bleedThrustScale = 1.0;
        state_.bleedAntiIceOn = false;
        return;
    }

    const double ts = staticTemperatureK(env.altitudeMslM, env.seaLevelTempK);
    const double tRec = recoveryTemperatureK(ts, env.mach);
    state_.recoveryTempK = tRec;

    const double lwc = supercooledLwcGm3(env.altitudeMslM, ts, env.cloudCover, env.cloudBaseM, env.precipitation);
    const double ici = iceCrystalContentGm3(env.altitudeMslM, ts, env.cloudCover, env.precipitation);
    state_.lwcGm3 = lwc;

    const double tas = std::max(0.0, std::isfinite(env.airspeedTrueMs) ? env.airspeedTrueMs : 0.0);
    const double pAmb = (std::isfinite(env.ambientPressurePa) && env.ambientPressurePa > 100.0) ? env.ambientPressurePa : kSeaLevelPa;
    state_.icingActive = false;
    state_.glazeRegime = false;
    state_.bleedThrustScale = 1.0;
    state_.bleedAntiIceOn = false;

    // HP compressor bleed-air extraction penalty (Mattingly Ch. 8 / FAR Part 25 / NATOPS):
    // Engine cowl + wing leading-edge thermal anti-ice draws ~2-5% HP core mass flow while
    // actively evaporating supercooled moisture or shedding leading-edge ice, reducing net thrust by 3.5%-7.5%.
    if (!env.onGround && env.antiIceActive && spec_.protection == IceProtectionClass::BleedThermal &&
        tRec <= kFreezeK && (lwc > 0.0 || hasIce())) {
        const double evapLoad01 = std::clamp(lwc / 0.45, 0.0, 1.0);
        state_.bleedAntiIceOn = true;
        state_.bleedThrustScale = 1.0 - (0.035 + 0.040 * evapLoad01);
    }

    if (tRec > kFreezeK) {
        // Warm ambient air or high-Mach ram aerodynamic heating melts/sheds accumulated ice.
        if (state_.iceThicknessM > 0.0) {
            const double excessK = tRec - kFreezeK;
            // ~0.15 mm/s per 10 K above freezing plus airflow shear shedding at high airspeed
            const double meltRateMs = (1.5e-5 * excessK) * (1.0 + 0.004 * tas);
            state_.iceThicknessM = std::max(0.0, state_.iceThicknessM - meltRateMs * dtS);
            if (state_.iceThicknessM <= 1e-6) {
                state_.iceThicknessM = 0.0;
                glazeShare_ = 0.0;
            }
        }
    } else if (!env.onGround && lwc > 0.0 && tas > 5.0) {
        // Compute effective LWC after anti-ice thermal evaporation (BleedThermal evaporates up to 0.45 g/m^3).
        double effLwc = lwc;
        if (env.antiIceActive && spec_.protection == IceProtectionClass::BleedThermal) {
            effLwc = std::max(0.0, lwc - 0.45);
        }
        if (effLwc > 0.0) {
            const double lwcKgM3 = effLwc * 1e-3;
            const double rateMs = (spec_.collectionEfficiency * lwcKgM3 * tas) / kIceDensityKgM3;
            const double prevThick = state_.iceThicknessM;
            double nextThick = std::min(spec_.maxThicknessM, prevThick + rateMs * dtS);

            // Pneumatic de-ice boots cycle when accretion reaches 6 mm, shedding down to 2.5 mm residual roughness.
            if (env.antiIceActive && spec_.protection == IceProtectionClass::DeIceBoots && nextThick > 0.006) {
                nextThick = 0.0025;
            }
            state_.iceThicknessM = nextThick;
            state_.icingActive = true;

            // Glaze ice dominates when leading-edge recovery temperature is between -8 C and 0 C.
            const double tRecC = tRec - kFreezeK;
            const double instantGlaze = std::clamp((tRecC + 12.0) / 8.0, 0.0, 1.0);
            state_.glazeRegime = (instantGlaze > 0.5);
            const double added = std::max(0.0, nextThick - prevThick);
            if (nextThick > 1e-9 && added > 0.0) {
                glazeShare_ = (glazeShare_ * prevThick + instantGlaze * added) / nextThick;
            }
        } else if (state_.iceThicknessM > 0.0 && env.antiIceActive &&
                   spec_.protection == IceProtectionClass::BleedThermal && lwc < 0.45) {
            // Surplus hot bleed-air thermal capacity sheds residual leading-edge ice once LWC drops below 0.45 g/m^3.
            const double surplusKgM3 = (0.45 - lwc) * 1e-3;
            const double shedRateMs = (spec_.collectionEfficiency * surplusKgM3 * std::max(tas, 50.0)) / kIceDensityKgM3;
            state_.iceThicknessM = std::max(0.0, state_.iceThicknessM - shedRateMs * dtS);
            if (state_.iceThicknessM <= 1e-6) {
                state_.iceThicknessM = 0.0;
                glazeShare_ = 0.0;
            }
        }
    } else if (!env.onGround && state_.iceThicknessM > 0.0 && env.antiIceActive &&
               spec_.protection == IceProtectionClass::BleedThermal) {
        // Exited supercooled cloud into clear cold air: hot bleed air continues melting residual leading-edge ice.
        const double shedRateMs = (spec_.collectionEfficiency * 0.45e-3 * std::max(tas, 50.0)) / kIceDensityKgM3;
        state_.iceThicknessM = std::max(0.0, state_.iceThicknessM - shedRateMs * dtS);
        if (state_.iceThicknessM <= 1e-6) {
            state_.iceThicknessM = 0.0;
            glazeShare_ = 0.0;
        }
    }

    // Pitot-static probe icing blockage (FAA AC 91-74 / SAE AS8020 / BEA AF447):
    // Narrow probe nose (~4 mm radius) has high Langmuir-Blodgett collection efficiency (~0.90).
    // Active electric Pitot heating on protected aircraft rejects standard cloud LWC (<= 0.95 g/m^3)
    // and moderate ICI (<= 0.70 g/m^3); unprotected/heat-failed probes or severe convective ICI cores plug in ~30-50 s.
    const bool pitotHeated = env.pitotHeatActive && (spec_.protection != IceProtectionClass::None);
    state_.pitotHeatActive = pitotHeated;
    const double lwcReject = pitotHeated ? 0.95 : 0.0;
    const double iciReject = pitotHeated ? 0.70 : 0.0;
    const double effPitotWater = (!env.onGround && tas > 10.0)
                                     ? (std::max(0.0, (tRec <= kFreezeK ? lwc : 0.0) - lwcReject) +
                                        std::max(0.0, ici - iciReject))
                                     : 0.0;
    if (effPitotWater > 0.0) {
        // ~1.7 kg/m^2 bridges a ~4 mm Pitot orifice -> at 0.5 g/m^3 & 100 m/s, rate = 0.045/1.7 = 0.0265/s (~38 s full plug)
        const double accRate = (0.90 * effPitotWater * 1e-3 * tas) / 1.70;
        state_.pitotIce01 = std::min(1.0, state_.pitotIce01 + accRate * dtS);
    } else if (state_.pitotIce01 > 0.0) {
        const double warmMelt = (tRec > kFreezeK) ? (0.015 * (tRec - kFreezeK)) : 0.0;
        const double heatMelt = pitotHeated ? 0.045 : 0.0;
        const double totalMelt = warmMelt + heatMelt;
        if (totalMelt > 0.0) {
            state_.pitotIce01 = std::max(0.0, state_.pitotIce01 - totalMelt * dtS);
            if (state_.pitotIce01 <= 1e-6) state_.pitotIce01 = 0.0;
        }
    }

    // Stage 1 (ram inlet plugged, drain hole open) & Stage 2 (ram + drain both frozen shut, trapping P_t)
    const bool wasDrainBlocked = state_.pitotDrainBlocked;
    if (!state_.pitotRamBlocked && state_.pitotIce01 >= 0.65) {
        state_.pitotRamBlocked = true;
    } else if (state_.pitotRamBlocked && state_.pitotIce01 < 0.45) {
        state_.pitotRamBlocked = false;
    }
    if (!state_.pitotDrainBlocked && state_.pitotIce01 >= 0.92) {
        state_.pitotDrainBlocked = true;
        if (!wasDrainBlocked) {
            const double mach = std::clamp(std::isfinite(env.mach) ? env.mach : 0.0, 0.0, 8.0);
            state_.pitotTrappedTotalPa = pAmb * (1.0 + pitotImpactPressureRatio(mach));
        }
    } else if (state_.pitotDrainBlocked && state_.pitotIce01 < 0.80) {
        state_.pitotDrainBlocked = false;
        state_.pitotTrappedTotalPa = 0.0;
    }
    state_.airDataCorrupted = state_.pitotRamBlocked;

    // Bragg, Broeren & Blumenthal (2005) aerodynamic penalties: glaze horn formations impart up to ~1.4x
    // stronger parasitic drag rise and lift degradation than smoother rime accretion of equal thickness.
    const double glazeMult = 1.0 + 0.40 * std::clamp(glazeShare_, 0.0, 1.0);
    const double rawSeverity = (state_.iceThicknessM / 0.025) * glazeMult;
    state_.severity01 = std::clamp(rawSeverity, 0.0, 1.0);
    state_.deltaCd = spec_.maxDeltaCd * state_.severity01;
    state_.liftLossFrac = spec_.maxLiftLossFrac * state_.severity01;
}

} // namespace fsim::sim
