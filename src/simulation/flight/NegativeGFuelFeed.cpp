#include "simulation/flight/NegativeGFuelFeed.h"

#include <algorithm>
#include <cmath>

namespace fsim::sim {

void NegativeGFuelFeed::configure(bool enabled, double collectorCapacityKg, double minDrainKgS,
                                  double refillRateKgS) noexcept {
    spec_ = NegativeGFuelSpec{};
    spec_.enabled = enabled;
    spec_.collectorCapacityKg = std::max(0.01, std::isfinite(collectorCapacityKg) ? collectorCapacityKg : 28.0);
    spec_.minDrainKgS = std::max(0.005, std::isfinite(minDrainKgS) ? minDrainKgS : 0.025);
    spec_.refillRateKgS = std::max(0.02, std::isfinite(refillRateKgS) ? refillRateKgS : 14.0);
    reset();
}

void NegativeGFuelFeed::reset() noexcept {
    state_ = NegativeGFuelState{};
    state_.enabled = spec_.enabled;
    state_.collectorFraction = 1.0;
    state_.throttleScale = 1.0;
}

bool NegativeGFuelFeed::step(double nzG, double fuelFlowKgS, double dtS) noexcept {
    if (!spec_.enabled || !std::isfinite(dtS) || !(dtS > 0.0)) return false;
    const double nz = std::isfinite(nzG) ? nzG : 1.0;
    // Exact O(1) fast-path during normal positive-G flight with full collector cell.
    if (nz >= spec_.primeThresholdG && state_.collectorFraction >= 1.0 && !state_.starved && !state_.unported) {
        return false;
    }

    const bool wasStarved = state_.starved;
    const double liveFlow = (std::isfinite(fuelFlowKgS) && fuelFlowKgS > 0.0) ? fuelFlowKgS : 0.0;

    if (nz < spec_.unportThresholdG) {
        state_.unported = true;
        state_.negativeGDurationS += dtS;
        const double drainKgS = std::max(liveFlow, spec_.minDrainKgS);
        const double dFrac = (drainKgS * dtS) / spec_.collectorCapacityKg;
        state_.collectorFraction = std::clamp(state_.collectorFraction - dFrac, 0.0, 1.0);
        if (state_.collectorFraction <= 1e-6) {
            state_.collectorFraction = 0.0;
            state_.starved = true;
        }
    } else if (nz >= spec_.primeThresholdG) {
        state_.unported = false;
        state_.negativeGDurationS = 0.0;
        const double refillFrac = (spec_.refillRateKgS * dtS) / spec_.collectorCapacityKg;
        state_.collectorFraction = std::clamp(state_.collectorFraction + refillFrac, 0.0, 1.0);
        if (state_.starved && state_.collectorFraction >= 0.15) {
            state_.starved = false;
        }
    }
    // Deadband [-0.05, +0.15] G (near-0 G parabolic float): holds current collector level without refilling.

    state_.throttleScale = state_.starved ? 0.0 : 1.0;
    return (state_.starved != wasStarved);
}

} // namespace fsim::sim
