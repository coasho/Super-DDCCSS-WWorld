#include "simulation/flight/TurbineStallModel.h"

#include <algorithm>
#include <cmath>

namespace fsim::sim {

namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kSeaLevelPa = 101325.0;
} // namespace

void TurbineStallModel::configure(TurbineClass cls) noexcept {
    spec_ = TurbineStallSpec{};
    spec_.turbineClass = cls;
    switch (cls) {
    case TurbineClass::AgileFighter:
        spec_.enabled = true;
        spec_.alphaOnsetRad = 32.0 * kDegToRad;
        spec_.betaDeadbandRad = 8.0 * kDegToRad;
        spec_.sideslipWeight = 1.8;
        spec_.flameoutPressurePa = 3800.0;  // ~22.5 km / 74,000 ft
        spec_.relightCeilingM = 9200.0;     // ~30,000 ft NATOPS windmill airstart envelope
        spec_.relightCasMinMs = 115.0;      // ~225 KCAS
        spec_.relightCasMaxMs = 240.0;      // ~465 KCAS
        spec_.relightTimeS = 5.5;
        break;
    case TurbineClass::SubsonicTransport:
        spec_.enabled = true;
        spec_.alphaOnsetRad = 22.0 * kDegToRad;
        spec_.betaDeadbandRad = 8.0 * kDegToRad;
        spec_.sideslipWeight = 1.6;
        spec_.flameoutPressurePa = 7500.0;  // ~18.0 km / 59,000 ft
        spec_.relightCeilingM = 7600.0;     // ~25,000 ft transport windmill ceiling
        spec_.relightCasMinMs = 110.0;      // ~215 KCAS
        spec_.relightCasMaxMs = 205.0;      // ~400 KCAS
        spec_.relightTimeS = 6.5;
        break;
    case TurbineClass::HighAltRecon:
        spec_.enabled = true;
        spec_.alphaOnsetRad = 22.0 * kDegToRad;
        spec_.betaDeadbandRad = 8.0 * kDegToRad;
        spec_.sideslipWeight = 1.6;
        spec_.flameoutPressurePa = 1800.0;  // ~27.0 km / 88,500 ft (U-2S F118-GE-101)
        spec_.relightCeilingM = 9200.0;
        spec_.relightCasMinMs = 85.0;       // ~165 KCAS low wing loading
        spec_.relightCasMaxMs = 165.0;
        spec_.relightTimeS = 6.0;
        break;
    case TurbineClass::Disabled:
    default:
        spec_.enabled = false;
        break;
    }
    reset();
}

void TurbineStallModel::reset() noexcept {
    state_ = TurbineStallState{};
    prevThrottle_ = 0.65;
    hasPrevThrottle_ = false;
    stallPhaseS_ = 0.0;
    stallClearAccumS_ = 0.0;
    altFlameoutAccumS_ = 0.0;
    waterFlameoutAccumS_ = 0.0;
    gunGasDistortion_ = 0.0;
}

void TurbineStallModel::trackNominalThrottle(double throttle) noexcept {
    if (std::isfinite(throttle)) {
        prevThrottle_ = std::clamp(throttle, 0.0, 1.0);
        hasPrevThrottle_ = true;
    }
}

void TurbineStallModel::injectGunGas(double propellantMassKg, double airDensityKgM3, double airspeedTrueMs) noexcept {
    if (!spec_.enabled || !std::isfinite(propellantMassKg) || !(propellantMassKg > 0.0)) return;
    const double rhoRatio = std::clamp((std::isfinite(airDensityKgM3) && airDensityKgM3 > 0.0) ? (airDensityKgM3 / 1.225) : 1.0,
                                       0.08, 1.25);
    const double tas = std::clamp((std::isfinite(airspeedTrueMs) && airspeedTrueMs > 0.0) ? airspeedTrueMs : 120.0,
                                  65.0, 450.0);
    const double velDilute = 220.0 / tas;
    const double classGain = (spec_.turbineClass == TurbineClass::SubsonicTransport) ? 1.25 : 1.0;
    constexpr double kGunGasGainPerKg = 0.12;
    const double delta = propellantMassKg * (1.0 / rhoRatio) * velDilute * classGain * kGunGasGainPerKg;
    if (std::isfinite(delta) && delta > 0.0) {
        gunGasDistortion_ = std::min(3.0, gunGasDistortion_ + delta);
    }
}

void TurbineStallModel::step(const TurbineStallEnv& env, double dtS) noexcept {
    if (!spec_.enabled || !std::isfinite(dtS) || !(dtS > 0.0)) return;

    const double thr = std::isfinite(env.throttle) ? std::clamp(env.throttle, 0.0, 1.0) : 0.0;
    const double dThrDt = hasPrevThrottle_ ? std::max(0.0, (thr - prevThrottle_) / dtS) : 0.0;
    prevThrottle_ = thr;
    hasPrevThrottle_ = true;

    const double absAlpha = std::isfinite(env.alphaRad) ? std::abs(env.alphaRad) : 0.0;
    const double absBeta = std::isfinite(env.betaRad) ? std::abs(env.betaRad) : 0.0;
    const double pAmb = (std::isfinite(env.airPressurePa) && env.airPressurePa > 100.0) ? env.airPressurePa : kSeaLevelPa;
    const double tas = (std::isfinite(env.airspeedTrueMs) && env.airspeedTrueMs > 0.0) ? env.airspeedTrueMs : 0.0;
    const double cas = (std::isfinite(env.airspeedCalibratedMs) && env.airspeedCalibratedMs > 0.0) ? env.airspeedCalibratedMs : 0.0;
    const double altM = std::isfinite(env.altitudeMslM) ? env.altitudeMslM : 0.0;

    const double excessAlpha = std::max(0.0, absAlpha - spec_.alphaOnsetRad);
    const double excessBeta = std::max(0.0, absBeta - spec_.betaDeadbandRad);
    const bool lowPressureRegime = (pAmb < spec_.flameoutPressurePa * 1.5);
    const double rainRateMmH = (std::isfinite(env.rainRateMmH) && env.rainRateMmH > 0.0) ? env.rainRateMmH : 0.0;
    const bool heavyRainRegime = (!env.onGround && rainRateMmH > 25.0 && tas > 20.0);

    // Exact 0-ULP fast-path in normal incidence, altitude & clear/light-rain flight.
    if (!active() && excessAlpha <= 0.0 && excessBeta <= 0.0 && !lowPressureRegime && !heavyRainRegime) {
        state_.distortionIndex = 0.0;
        state_.thrustScale = 1.0;
        return;
    }

    // FAA 14 CFR 33.78 / NASA TM-106760 / Marshall-Palmer heavy convective rain water-ingestion model:
    // At flight idle (low throttle), spilling inlet streamlines concentrate high-Stokes-number raindrops
    // across the highlight area (inertial scoop effect up to ~5.5x ambient WAR) while combustor primary-zone
    // temperatures are at their leanest minimum, risking surge margin erosion and lean quench flameout.
    double inletWarPct = 0.0;
    double waterQuenchThresholdPct = 0.75 + 5.5 * thr;
    double waterDistortion = 0.0;
    if (heavyRainRegime) {
        const double mRainGm3 = 0.072 * std::pow(std::min(rainRateMmH, 250.0), 0.88);
        const double rhoAir = std::clamp(pAmb / (287.053 * 278.0), 0.15, 1.35);
        const double idleScoop = 1.0 + 4.5 * std::clamp((0.55 - thr) / 0.55, 0.0, 1.0);
        inletWarPct = 100.0 * ((mRainGm3 * 1.0e-3) / rhoAir) * idleScoop;
        if (inletWarPct > 0.60) {
            waterDistortion = 0.35 * (inletWarPct - 0.60);
        }
    }

    // Ram-air purge of ingested cannon propellant gun gas (tau_flush ~= 0.45 s).
    const double liveGunGas = gunGasDistortion_;
    if (gunGasDistortion_ > 0.0) {
        gunGasDistortion_ *= std::exp(-dtS / 0.45);
        if (gunGasDistortion_ < 1e-5) gunGasDistortion_ = 0.0;
    }

    // Windmill airstart / relight state machine when flamed out (MIL-E-5007D / NATOPS).
    if (state_.flamedOut) {
        state_.stalled = false;
        state_.thrustScale = 0.0;
        state_.distortionIndex = (excessAlpha + spec_.sideslipWeight * excessBeta) / 0.22;
        const bool inWindmillEnvelope =
            !env.onGround &&
            altM <= spec_.relightCeilingM &&
            pAmb > spec_.flameoutPressurePa * 1.25 &&
            cas >= spec_.relightCasMinMs &&
            cas <= spec_.relightCasMaxMs &&
            absAlpha <= 16.0 * kDegToRad &&
            absBeta <= 10.0 * kDegToRad &&
            thr >= 0.05 && thr <= 0.45 &&
            !(heavyRainRegime && inletWarPct > waterQuenchThresholdPct);
        if (inWindmillEnvelope) {
            state_.relightProgress = std::min(1.0, state_.relightProgress + dtS / std::max(spec_.relightTimeS, 0.5));
            if (state_.relightProgress >= 1.0) {
                state_.flamedOut = false;
                state_.stalled = false;
                state_.relightProgress = 0.0;
                state_.stallExposureS = 0.0;
                state_.surgeMargin = 0.85;
                state_.thrustScale = 1.0;
                stallPhaseS_ = 0.0;
                stallClearAccumS_ = 0.0;
                altFlameoutAccumS_ = 0.0;
                waterFlameoutAccumS_ = 0.0;
            }
        } else {
            state_.relightProgress = std::max(0.0, state_.relightProgress - 0.5 * dtS / std::max(spec_.relightTimeS, 0.5));
        }
        return;
    }

    // High-altitude low-pressure lean combustor extinction (below minimum flame-stabilization static pressure;
    // idle throttle is even more susceptible to lean blowout than military power).
    if (!env.onGround && pAmb < spec_.flameoutPressurePa) {
        altFlameoutAccumS_ += dtS;
        if (altFlameoutAccumS_ >= 1.5) {
            state_.flamedOut = true;
            state_.stalled = false;
            state_.thrustScale = 0.0;
            state_.relightProgress = 0.0;
            return;
        }
    } else {
        altFlameoutAccumS_ = std::max(0.0, altFlameoutAccumS_ - dtS);
    }

    // Heavy convective rain water-ingestion lean combustor quench at low/idle throttle (FAA 14 CFR 33.78 / TACA 110).
    if (heavyRainRegime && inletWarPct > waterQuenchThresholdPct) {
        const double excessWar = inletWarPct - waterQuenchThresholdPct;
        const double rate = 0.45 + 1.2 * excessWar;
        waterFlameoutAccumS_ += rate * dtS;
        if (waterFlameoutAccumS_ >= 3.5) {
            state_.flamedOut = true;
            state_.stalled = false;
            state_.thrustScale = 0.0;
            state_.relightProgress = 0.0;
            stallPhaseS_ = 0.0;
            stallClearAccumS_ = 0.0;
            return;
        }
    } else if (waterFlameoutAccumS_ > 0.0) {
        waterFlameoutAccumS_ = std::max(0.0, waterFlameoutAccumS_ - 0.8 * dtS);
    }

    // SAE ARP1420 circumferential total-pressure distortion index from high AoA, asymmetric sideslip,
    // low-Reynolds high-altitude pressure erosion, rapid forward slam-throttle excursion,
    // cannon gun-gas ingestion, and heavy convective rain compressor rematching.
    double distortion = waterDistortion;
    if (!env.onGround && tas > 20.0 && thr > 0.15) {
        const double dInlet = (excessAlpha + spec_.sideslipWeight * excessBeta) / 0.22;
        const double deltaP = std::clamp(pAmb / kSeaLevelPa, 0.02, 1.2);
        const double altMarginErosion = 1.0 + 0.50 * std::clamp((0.35 - deltaP) / 0.35, 0.0, 1.0);
        const double slamPenalty = (dInlet > 0.35 && dThrDt > 0.60) ? (0.45 * std::min(dThrDt, 2.5)) : 0.0;
        distortion += dInlet * altMarginErosion + slamPenalty + liveGunGas;
    }
    state_.distortionIndex = distortion;

    const double targetMargin = std::clamp(1.0 - 0.85 * distortion, 0.0, 1.0);
    const double tau = (targetMargin < state_.surgeMargin) ? 0.55 : 1.40;
    const double alpha = 1.0 - std::exp(-dtS / tau);
    state_.surgeMargin = std::clamp(state_.surgeMargin + (targetMargin - state_.surgeMargin) * alpha, 0.0, 1.0);
    if (targetMargin >= 0.9999 && state_.surgeMargin > 0.9995) state_.surgeMargin = 1.0;

    if (!state_.stalled) {
        if (state_.surgeMargin < 0.25 && thr > 0.25) {
            state_.stalled = true;
            stallPhaseS_ = 0.0;
            stallClearAccumS_ = 0.0;
        } else {
            state_.stallExposureS = std::max(0.0, state_.stallExposureS - 0.5 * dtS);
            state_.thrustScale = 1.0;
            return;
        }
    }

    // Active compressor stall / Helmholtz surge pulsation (~4.5 Hz popping thrust loss).
    stallPhaseS_ += dtS;
    state_.thrustScale = 0.28 + 0.14 * std::sin(kTwoPi * 4.5 * stallPhaseS_);

    // Clearing a compressor surge requires BOTH unloading AoA/sideslip AND retarding throttle (NATOPS).
    if (distortion < 0.25 && thr <= 0.55) {
        stallClearAccumS_ += dtS;
        if (stallClearAccumS_ >= 1.2) {
            state_.stalled = false;
            state_.stallExposureS = 0.0;
            state_.surgeMargin = std::max(state_.surgeMargin, 0.70);
            state_.thrustScale = 1.0;
            stallPhaseS_ = 0.0;
            stallClearAccumS_ = 0.0;
            return;
        }
    } else {
        stallClearAccumS_ = std::max(0.0, stallClearAccumS_ - 0.5 * dtS);
        state_.stallExposureS += dtS;
        if (state_.stallExposureS >= 2.5) {
            // Persistent unrecovered surge stalls core airflow and blows out the combustor.
            state_.flamedOut = true;
            state_.stalled = false;
            state_.thrustScale = 0.0;
            state_.relightProgress = 0.0;
            stallPhaseS_ = 0.0;
            stallClearAccumS_ = 0.0;
        }
    }
}

} // namespace fsim::sim
