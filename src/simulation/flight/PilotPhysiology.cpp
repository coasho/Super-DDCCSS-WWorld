#include "simulation/flight/PilotPhysiology.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace fsim::sim {

namespace {

constexpr double kSeaLevelPa = 101325.0;
constexpr double kPaPerMmHg = 133.322387415;
constexpr double kAmbientFio2 = 0.2095;
constexpr double kWaterVaporMmHg = 47.0; // Saturated water vapor at 37 C body temperature
constexpr double kIsaG0OverR = 0.034163195; // g0 / R_air (K/m)
constexpr double kIsaLapse = 0.0065;        // Troposphere lapse rate (K/m)
constexpr double kIsaExpTrop = kIsaG0OverR / kIsaLapse; // 5.2558797

double alveolarCo2TermMmHg(double totalInspiredMmHg) noexcept {
    // Baseline resting P_ACO2 = 38 mmHg (R = 0.8 -> 47.5 mmHg), decreasing smoothly under
    // hypoxic hyperventilation toward ~30 mmHg (P_ACO2/R = 37.5 mmHg) below 450 mmHg cabin pressure.
    const double u = std::clamp((totalInspiredMmHg - 280.0) / (760.0 - 280.0), 0.0, 1.0);
    const double paco2 = 30.0 + 8.0 * u;
    return paco2 / 0.80;
}

} // namespace

double PilotPhysiology::isaPressurePa(double altitudeMslM, double seaLevelTempK, double seaLevelPressurePa) noexcept {
    const double h = std::clamp(std::isfinite(altitudeMslM) ? altitudeMslM : 0.0, -500.0, 32000.0);
    const double t0 = std::clamp(std::isfinite(seaLevelTempK) ? seaLevelTempK : 288.15, 220.0, 330.0);
    const double p0 = std::clamp(std::isfinite(seaLevelPressurePa) ? seaLevelPressurePa : kSeaLevelPa, 85000.0, 108000.0);
    if (h <= 11000.0) {
        const double t = std::max(180.0, t0 - kIsaLapse * h);
        return p0 * std::pow(t / t0, kIsaExpTrop);
    }
    const double t11 = std::max(180.0, t0 - kIsaLapse * 11000.0);
    const double p11 = p0 * std::pow(t11 / t0, kIsaExpTrop);
    if (h <= 20000.0) {
        return p11 * std::exp(-kIsaG0OverR * (h - 11000.0) / t11);
    }
    const double p20 = p11 * std::exp(-kIsaG0OverR * 9000.0 / t11);
    const double t = t11 + 0.001 * (h - 20000.0);
    return p20 * std::pow(t / t11, -kIsaG0OverR / 0.001);
}

double PilotPhysiology::pressureAltitudeM(double pressurePa) noexcept {
    const double p = std::clamp(std::isfinite(pressurePa) ? pressurePa : kSeaLevelPa, 800.0, 110000.0);
    constexpr double kT0 = 288.15;
    constexpr double kT11 = 216.65;
    const double p11 = kSeaLevelPa * std::pow(kT11 / kT0, kIsaExpTrop); // 22632.06 Pa
    const double p20 = p11 * std::exp(-kIsaG0OverR * 9000.0 / kT11);     // 5474.89 Pa
    if (p >= p11) {
        return (kT0 / kIsaLapse) * (1.0 - std::pow(p / kSeaLevelPa, 1.0 / kIsaExpTrop));
    }
    if (p >= p20) {
        return 11000.0 - (kT11 / kIsaG0OverR) * std::log(p / p11);
    }
    const double t = kT11 * std::pow(p / p20, -0.001 / kIsaG0OverR);
    return 20000.0 + (t - kT11) / 0.001;
}

double PilotPhysiology::targetCabinPressurePa(double ambientPa, bool pressurized, double maxCabinDiffPa,
                                              double cabinIsobaricPa, bool breached) noexcept {
    const double pAmb = std::clamp(std::isfinite(ambientPa) ? ambientPa : kSeaLevelPa, 500.0, 110000.0);
    if (!pressurized || breached || !(maxCabinDiffPa > 0.0)) return pAmb;
    // MIL-STD-3050 / MIL-E-18927E / FAR 25.841 schedule:
    // Unpressurized below isobaric floor (8,000 ft), isobaric until delta-P hits maxCabinDiffPa,
    // then constant differential pressure P_amb + maxCabinDiffPa above that ceiling.
    const double iso = std::clamp(std::isfinite(cabinIsobaricPa) ? cabinIsobaricPa : 75262.0, 35000.0, kSeaLevelPa);
    if (pAmb >= iso) return pAmb;
    return std::min(iso, pAmb + maxCabinDiffPa);
}

double PilotPhysiology::alveolarPo2MmHg(double cabinPressurePa, double fio2, double positivePressureMmHg) noexcept {
    const double pCabMmHg = std::max(0.0, (std::isfinite(cabinPressurePa) ? cabinPressurePa : kSeaLevelPa) / kPaPerMmHg);
    const double pPos = std::clamp(std::isfinite(positivePressureMmHg) ? positivePressureMmHg : 0.0, 0.0, 60.0);
    const double f = std::clamp(std::isfinite(fio2) ? fio2 : kAmbientFio2, 0.0, 1.0);
    const double pTotalMmHg = pCabMmHg + pPos;
    const double pDry = std::max(0.0, pTotalMmHg - kWaterVaporMmHg);
    const double co2Term = alveolarCo2TermMmHg(pTotalMmHg);
    return std::max(0.0, f * pDry - co2Term);
}

double PilotPhysiology::severinghausSao2(double po2MmHg) noexcept {
    // Severinghaus (1979) Journal of Applied Physiology 46(3):599-602 exact empirical fit:
    //   SaO2 = (23400 / (PO2^3 + 150 * PO2) + 1)^(-1)
    if (!std::isfinite(po2MmHg) || po2MmHg <= 0.0) return 0.0;
    const double p = std::min(po2MmHg, 700.0);
    const double denom = p * p * p + 150.0 * p;
    if (!(denom > 0.0)) return 0.0;
    return 1.0 / (23400.0 / denom + 1.0);
}

double PilotPhysiology::tucSeconds(double equivalentAltM, bool rapidDecompression) noexcept {
    // USAF AFI 11-403 / FAA AC 61-107B published Time of Useful Consciousness (moderate activity / pilot seated):
    // Altitudes (ft -> m): 15k (4572m) ~45min, 18k (5486m) 25min, 22k (6706m) 7.5min, 25k (7620m) 4min,
    // 28k (8534m) 2.75min, 30k (9144m) 90s, 35k (10668m) 45s, 40k (12192m) 18s, 43k (13106m) 11s, 50k+ (15240m) 9s.
    if (!std::isfinite(equivalentAltM) || equivalentAltM <= 3658.0) {
        return 1e9; // <= 12,000 ft: effectively indefinite useful consciousness
    }
    struct Knot { double altM; double tucS; };
    static constexpr std::array<Knot, 10> kTable = {{
        {3658.0, 7200.0},
        {4572.0, 2700.0},
        {5486.0, 1500.0},
        {6706.0,  450.0},
        {7620.0,  240.0},
        {8534.0,  165.0},
        {9144.0,   90.0},
        {10668.0,  45.0},
        {12192.0,  18.0},
        {13716.0,  10.0},
    }};
    double baseTucS = 9.0;
    if (equivalentAltM < kTable.back().altM) {
        for (std::size_t i = 0; i + 1 < kTable.size(); ++i) {
            if (equivalentAltM <= kTable[i + 1].altM) {
                const double u = (equivalentAltM - kTable[i].altM) / (kTable[i + 1].altM - kTable[i].altM);
                // Log-linear interpolation matches exponential physiological O2 store exhaustion cleanly.
                baseTucS = std::exp(std::log(kTable[i].tucS) * (1.0 - u) + std::log(kTable[i + 1].tucS) * u);
                break;
            }
        }
    }
    // Rapid decompression halves TUC due to rapid alveolar O2 washout, floored at ~9 s lung-to-brain transit time.
    if (rapidDecompression) {
        return std::max(9.0, 0.5 * baseTucS);
    }
    return baseTucS;
}

void PilotPhysiology::configure(bool manned, bool hasGSuit, std::uint64_t seed, double seatReclineDeg) noexcept {
    spec_ = PilotPhysiologySpec{};
    // Hydrostatic heart-to-eye column decreases with seat-back recline angle (Burton 1988; e.g. F-16 30 deg ACES II vs 13 deg upright).
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double reclineClamped = std::clamp(std::isfinite(seatReclineDeg) ? seatReclineDeg : 13.0, 0.0, 45.0);
    if (reclineClamped > 13.5) {
        const double hydrostaticGain = std::cos(13.0 * kDegToRad) / std::max(std::cos(reclineClamped * kDegToRad), 0.70);
        spec_.restingToleranceG = std::clamp(spec_.restingToleranceG * hydrostaticGain, 4.5, 5.6);
    }
    if (!hasGSuit) {
        spec_.gSuitBonusG = 0.0;
        spec_.agsmMaxBonusG = 0.8;
    }
    // Small deterministic individual physiological variance (+/- 1.5 s around 12.5 s Whinnery mean)
    const double u = static_cast<double>(seed % 1000ull) / 999.0; // [0, 1]
    glocDurationJitterS_ = (u * 2.0 - 1.0) * 1.5;
    state_ = PilotPhysiologyState{};
    state_.manned = manned;
    state_.effectiveToleranceG = spec_.restingToleranceG + spec_.gSuitBonusG + spec_.agsmMaxBonusG;
    prevLoadFactorG_ = 1.0;
    recoveryRampRemainingS_ = 0.0;
    negReserve_ = 1.0;
    pushPullDebtG_ = 0.0;
    gSuitInflation01_ = 0.0;
    rapidDecompressionLatch_ = false;
}

void PilotPhysiology::configurePressurization(bool pressurized, double maxCabinDiffPa, bool hasOxygenMask,
                                              bool hasPressureSuit) noexcept {
    spec_.pressurized = pressurized;
    spec_.maxCabinDiffPa = pressurized ? std::clamp(std::isfinite(maxCabinDiffPa) ? maxCabinDiffPa : 34473.8, 0.0, 70000.0) : 0.0;
    spec_.hasOxygenMask = hasOxygenMask;
    spec_.hasPressureSuit = hasPressureSuit;
}

void PilotPhysiology::reset() noexcept {
    const bool m = state_.manned;
    state_ = PilotPhysiologyState{};
    state_.manned = m;
    state_.effectiveToleranceG = spec_.restingToleranceG + spec_.gSuitBonusG + spec_.agsmMaxBonusG;
    prevLoadFactorG_ = 1.0;
    recoveryRampRemainingS_ = 0.0;
    negReserve_ = 1.0;
    pushPullDebtG_ = 0.0;
    gSuitInflation01_ = 0.0;
    rapidDecompressionLatch_ = false;
}

bool PilotPhysiology::step(double loadFactorG, double dtS) noexcept {
    return step(loadFactorG, dtS, kSeaLevelPa, false, true);
}

bool PilotPhysiology::step(double loadFactorG, double dtS, double ambientPressurePa,
                           bool cabinBreached, bool oxygenSupplied) noexcept {
    if (!state_.manned || !std::isfinite(dtS) || !(dtS > 0.0)) return false;
    const double nz = std::isfinite(loadFactorG) ? std::clamp(loadFactorG, -12.0, 20.0) : 1.0;
    const double onsetRateGS = (nz - prevLoadFactorG_) / std::max(dtS, 1e-4);
    prevLoadFactorG_ = nz;
    state_.loadFactorG = nz;

    const bool wasIncapacitated = state_.gloc || state_.hypoxicIncapacitation;

    // 0. Cabin pressurization, alveolar O2 (P_AO2), Severinghaus SaO2 & USAF AFI 11-403 TUC hypoxia dynamics.
    const double pAmb = std::clamp(std::isfinite(ambientPressurePa) ? ambientPressurePa : kSeaLevelPa, 500.0, 110000.0);
    const double targetCabPa = targetCabinPressurePa(pAmb, spec_.pressurized, spec_.maxCabinDiffPa,
                                                     spec_.cabinIsobaricPa, cabinBreached);
    if (cabinBreached && spec_.pressurized && state_.cabinPressurePa > pAmb + 8000.0) {
        rapidDecompressionLatch_ = true;
    }
    const double cabTauS = cabinBreached ? 0.8 : 2.5;
    if (std::abs(state_.cabinPressurePa - targetCabPa) > 1.0) {
        state_.cabinPressurePa += (targetCabPa - state_.cabinPressurePa) * (1.0 - std::exp(-dtS / cabTauS));
    } else {
        state_.cabinPressurePa = targetCabPa;
    }
    state_.cabinDepressurized = cabinBreached && spec_.pressurized;

    const double cabAltM = pressureAltitudeM(state_.cabinPressurePa);
    double effectivePressurePa = state_.cabinPressurePa;
    double fio2 = kAmbientFio2;
    double posPressureMmHg = 0.0;
    if (spec_.hasOxygenMask && oxygenSupplied) {
        // Full pressure suit (U-2S) maintains >= 3.5 psi (~24,132 Pa) on 100% O2 while suit/cockpit is intact.
        if (spec_.hasPressureSuit && !cabinBreached) {
            effectivePressurePa = std::max(effectivePressurePa, 24132.0);
            fio2 = 1.0;
        } else {
            // MIL-STD-3050 diluter-demand OBOGS schedule: ~30% O2 at sea level ramping to 100% O2 by 30,000 ft (9,144 m).
            const double mixFrac = std::clamp((cabAltM - 2438.0) / (9144.0 - 2438.0), 0.0, 1.0);
            fio2 = 0.30 + 0.70 * mixFrac;
            // Emergency positive-pressure breathing above 39,000 ft (11,887 m) up to +30 mmHg safety mask pressure.
            if (cabAltM > 11887.0) {
                posPressureMmHg = std::clamp((cabAltM - 11887.0) / 2500.0 * 30.0, 0.0, 30.0);
            }
        }
    }

    const double pao2 = alveolarPo2MmHg(effectivePressurePa, fio2, posPressureMmHg);
    state_.alveolarPo2MmHg = pao2;
    state_.bloodO2Saturation = severinghausSao2(pao2);

    if (pao2 < 52.0) {
        // Equivalent ambient-air cabin pressure yielding identical inspired O2 partial pressure.
        const double pTotalMmHg = effectivePressurePa / kPaPerMmHg + posPressureMmHg;
        const double pEqMmHg = std::max(5.0, (fio2 * std::max(0.0, pTotalMmHg - kWaterVaporMmHg)) / kAmbientFio2 + kWaterVaporMmHg);
        const double eqAltM = pressureAltitudeM(pEqMmHg * kPaPerMmHg);
        const double tucS = tucSeconds(eqAltM, rapidDecompressionLatch_);
        if (tucS < 1e8) {
            state_.oxygenReserve = std::clamp(state_.oxygenReserve - dtS / tucS, 0.0, 1.0);
        }
    } else if (pao2 >= 55.0) {
        const double recRate = 0.06 * std::clamp((pao2 - 52.0) / 45.0, 0.2, 1.5);
        state_.oxygenReserve = std::clamp(state_.oxygenReserve + recRate * dtS, 0.0, 1.0);
        if (state_.oxygenReserve > 0.5 && !cabinBreached) {
            rapidDecompressionLatch_ = false;
        }
    }

    if (!state_.hypoxicIncapacitation) {
        if (state_.oxygenReserve <= 1e-6) {
            state_.hypoxicIncapacitation = true;
            state_.oxygenReserve = 0.0;
            ++state_.hypoxiaEvents;
        }
    } else if (state_.oxygenReserve >= 0.35 && pao2 >= 55.0) {
        // Regains consciousness once returned to breathable air and arterial O2 reserve rebounds.
        state_.hypoxicIncapacitation = false;
        recoveryRampRemainingS_ = std::max(recoveryRampRemainingS_, 8.0);
    }
    state_.hypoxia = (!state_.hypoxicIncapacitation && state_.oxygenReserve < 0.60);

    // 1. Anaerobic AGSM stamina drain under sustained high +Gz, recovery below 2.5 G
    if (nz > spec_.restingToleranceG) {
        const double drain = spec_.staminaDrainPerGs * (nz - spec_.restingToleranceG) * dtS;
        state_.stamina = std::clamp(state_.stamina - drain, 0.0, 1.0);
    } else if (std::abs(nz) <= 2.5) {
        state_.stamina = std::clamp(state_.stamina + spec_.staminaRecoveryPerS * dtS, 0.0, 1.0);
    }

    // 2. Rapid G-onset baroreflex lag + Banks (1994/1995) Push-Pull carotid baroreceptor vasodilation effect.
    // Preceding 0 G / -Gz exposure (< +0.5 G) triggers peripheral vasodilation and bradycardia that lowers
    // subsequent +Gz tolerance by up to ~1.8 G for ~6-10 s upon immediate pull-up.
    if (nz < 0.5) {
        const double targetDebt = std::min(spec_.pushPullMaxPenaltyG, (0.5 - nz) * 0.72);
        const double alphaBuild = 1.0 - std::exp(-dtS / 1.8);
        if (targetDebt > pushPullDebtG_) {
            pushPullDebtG_ += (targetDebt - pushPullDebtG_) * alphaBuild;
        }
    } else {
        pushPullDebtG_ *= std::exp(-dtS / 6.5);
        if (pushPullDebtG_ < 1e-4) pushPullDebtG_ = 0.0;
    }

    const double rapidOnsetPenalty =
        (onsetRateGS > 3.0) ? std::min(0.8, (onsetRateGS - 3.0) * spec_.onsetRatePenaltyGain) : 0.0;

    // 2b. Pneumatic anti-G suit valve pressurization dynamics (MIL-V-87255 / CSU-13B/P / Burton USAF SAM):
    double suitLagDeficitG = 0.0;
    if (spec_.gSuitBonusG > 0.0) {
        const double suitCmd = std::clamp((nz - 2.0) / 5.0, 0.0, 1.0);
        const double suitTau = (suitCmd >= gSuitInflation01_)
                                   ? std::max(spec_.gSuitInflateTauS, 1e-3)
                                   : std::max(spec_.gSuitDeflateTauS, 1e-3);
        gSuitInflation01_ = std::clamp(
            gSuitInflation01_ + (suitCmd - gSuitInflation01_) * (1.0 - std::exp(-dtS / suitTau)),
            0.0, 1.0);
        if (suitCmd > gSuitInflation01_) {
            suitLagDeficitG = spec_.gSuitBonusG * (suitCmd - gSuitInflation01_);
        }
    } else {
        gSuitInflation01_ = 0.0;
    }

    // Effective instantaneous +Gz tolerance: resting + G-suit (net of pneumatic inflation lag) + stamina-scaled AGSM - rapid-onset lag - push-pull debt
    const double effTol = std::max(
        1.5,
        spec_.restingToleranceG + spec_.gSuitBonusG - suitLagDeficitG + spec_.agsmMaxBonusG * state_.stamina
            - rapidOnsetPenalty - pushPullDebtG_);
    state_.effectiveToleranceG = effTol;

    // 3. Active G-LOC incapacitation countdown (consciousness recovers once G relaxes into (-1.0, +3.0) G)
    if (state_.gloc) {
        const bool gRelaxed = (nz < 3.0 && nz > -1.0);
        if (gRelaxed) {
            state_.incapacitationRemainingS = std::max(0.0, state_.incapacitationRemainingS - dtS);
            state_.bloodSupply = std::clamp(state_.bloodSupply + 0.12 * dtS, 0.0, 0.45);
            negReserve_ = std::clamp(negReserve_ + 0.15 * dtS, 0.0, 0.65);
        } else if (nz >= 3.0) {
            state_.bloodSupply = 0.0;
        } else {
            negReserve_ = 0.0;
        }
        if (state_.incapacitationRemainingS <= 0.0 && gRelaxed) {
            state_.gloc = false;
            recoveryRampRemainingS_ = spec_.glocRecoveryRampS;
            state_.bloodSupply = std::max(state_.bloodSupply, 0.40);
            negReserve_ = std::max(negReserve_, 0.60);
        }
    } else {
        // 4. Positive +Gz retinal/cerebral perfusion reserve (Stoll 1956 / Burton centrifuge excess-G curve,
        //    bounded by Rossen 1943 / Whinnery 1990 complete-circulatory-arrest cerebral O2 reserve floor ~4.2 s).
        if (nz > effTol) {
            const double excess = nz - effTol;
            const double reserveScale = 5.5 / std::max(spec_.perfusionReserveS, 1.0);
            const double rawRate = (0.048 * excess + 0.022 * excess * excess) * reserveScale;
            const double maxAnoxicRate = (1.0 / 4.2) * reserveScale;
            const double rate = std::min(rawRate, maxAnoxicRate);
            state_.bloodSupply = std::clamp(state_.bloodSupply - rate * dtS, 0.0, 1.0);
        } else if (nz >= -0.5) {
            const double headMargin = std::clamp((effTol - nz) / 3.0, 0.15, 1.5);
            state_.bloodSupply = std::clamp(state_.bloodSupply + spec_.recoveryPerfusionPerS * headMargin * dtS, 0.0, 1.0);
        }

        // 5. Negative -Gz venous congestion / redout reserve
        if (nz < spec_.negGToleranceG) {
            const double negExcess = spec_.negGToleranceG - nz;
            const double negDrain = (0.28 * negExcess + 0.12 * negExcess * negExcess) * dtS;
            negReserve_ = std::clamp(negReserve_ - negDrain, 0.0, 1.0);
        } else {
            negReserve_ = std::clamp(negReserve_ + 0.45 * dtS, 0.0, 1.0);
        }

        if (recoveryRampRemainingS_ > 0.0) {
            recoveryRampRemainingS_ = std::max(0.0, recoveryRampRemainingS_ - dtS);
        }

        // 6. Trigger G-LOC when cerebral perfusion drops to zero (or extreme -Gz incapacitation)
        if (state_.bloodSupply <= 1e-6 || negReserve_ <= 1e-6) {
            state_.gloc = true;
            state_.incapacitationRemainingS = std::max(6.0, spec_.glocIncapacitationS + glocDurationJitterS_);
            state_.bloodSupply = 0.0;
            ++state_.glocEvents;
        }
    }

    // 7. Visual & control-authority symptom mapping
    const bool incapacitated = state_.gloc || state_.hypoxicIncapacitation;
    state_.redout = (!incapacitated && negReserve_ < 0.55);
    state_.greyout = (!incapacitated && state_.bloodSupply < 0.55);
    state_.blackout = (!incapacitated && state_.bloodSupply < 0.25);

    if (incapacitated) {
        state_.controlAuthority = 0.0;
    } else {
        double auth = 1.0;
        if (state_.bloodSupply < 0.35) {
            auth = std::min(auth, 0.75 + 0.25 * std::clamp(state_.bloodSupply / 0.35, 0.0, 1.0));
        }
        if (negReserve_ < 0.35) {
            auth = std::min(auth, 0.75 + 0.25 * std::clamp(negReserve_ / 0.35, 0.0, 1.0));
        }
        if (state_.oxygenReserve < 0.60) {
            // Progressive hypoxic psychomotor impairment (confusion, slowed control reaction) down to 0.30 before LOC.
            auth = std::min(auth, 0.30 + 0.70 * std::clamp(state_.oxygenReserve / 0.60, 0.0, 1.0));
        }
        if (recoveryRampRemainingS_ > 0.0 && spec_.glocRecoveryRampS > 0.0) {
            const double rampFrac = 1.0 - std::clamp(recoveryRampRemainingS_ / spec_.glocRecoveryRampS, 0.0, 1.0);
            auth = std::min(auth, 0.15 + 0.85 * rampFrac);
        }
        state_.controlAuthority = std::clamp(auth, 0.0, 1.0);
    }

    return (incapacitated != wasIncapacitated);
}

} // namespace fsim::sim
