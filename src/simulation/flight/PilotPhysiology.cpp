#include "simulation/flight/PilotPhysiology.h"

#include <algorithm>
#include <cmath>

namespace fsim::sim {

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
}

bool PilotPhysiology::step(double loadFactorG, double dtS) noexcept {
    if (!state_.manned || !std::isfinite(dtS) || !(dtS > 0.0)) return false;
    const double nz = std::isfinite(loadFactorG) ? std::clamp(loadFactorG, -12.0, 20.0) : 1.0;
    const double onsetRateGS = (nz - prevLoadFactorG_) / std::max(dtS, 1e-4);
    prevLoadFactorG_ = nz;
    state_.loadFactorG = nz;

    const bool wasGloc = state_.gloc;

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
    // Valve cracks at +2.0 Gz and ramps linearly to full pressure at +7.0 Gz (~1.5 psi/G) with a physical
    // pneumatic fill time constant (~1.1 s). During rapid-onset pulls (>= 6 G/s) bladder inflation lags
    // behind G demand, temporarily denying up to spec_.gSuitBonusG until suit pressure catches up (Whinnery
    // Rapid-Onset G-LOC); during gradual onset or level <= 2 G flight the lag deficit stays ~0.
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
            // Still pulling heavy +G while unconscious prevents cerebral reperfusion.
            state_.bloodSupply = 0.0;
        } else {
            // Still pushing severe -Gz maintains cerebral venous congestion.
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
            // Calibrated to human centrifuge G-LOC times: ~8-10 s at sustained 9.0 G, ~5-7 s at 9.5 G;
            // saturates at complete zero-flow cerebral anoxia metabolic ceiling so rapid-onset G-suit lag
            // cannot exhaust cerebral O2 faster than total carotid arrest (~4.2 s).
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
    state_.redout = (!state_.gloc && negReserve_ < 0.55);
    state_.greyout = (!state_.gloc && state_.bloodSupply < 0.55);
    state_.blackout = (!state_.gloc && state_.bloodSupply < 0.25);

    if (state_.gloc) {
        state_.controlAuthority = 0.0;
    } else {
        double auth = 1.0;
        if (state_.bloodSupply < 0.35) {
            // Conscious pilot retains most stick pull strength through greyout/blackout (down to ~0.75),
            // allowing realistic over-pull right into G-LOC rather than artificially unloading early.
            auth = std::min(auth, 0.75 + 0.25 * std::clamp(state_.bloodSupply / 0.35, 0.0, 1.0));
        }
        if (negReserve_ < 0.35) {
            auth = std::min(auth, 0.75 + 0.25 * std::clamp(negReserve_ / 0.35, 0.0, 1.0));
        }
        if (recoveryRampRemainingS_ > 0.0 && spec_.glocRecoveryRampS > 0.0) {
            const double rampFrac = 1.0 - std::clamp(recoveryRampRemainingS_ / spec_.glocRecoveryRampS, 0.0, 1.0);
            auth = std::min(auth, 0.15 + 0.85 * rampFrac);
        }
        state_.controlAuthority = std::clamp(auth, 0.0, 1.0);
    }

    return (state_.gloc != wasGloc);
}

} // namespace fsim::sim
