#pragma once

// Negative-G / inverted-flight fuel starvation & baffled collector-tank endurance model
// aligned with MIL-F-17874, USAF/USN NATOPS fighter collector-cell limits (~15-30 s at mil
// power, proportionally shorter at afterburner), transport sump limits (~4 s), and
// gravity-feed GA starvation (~1.5-2 s).

namespace fsim::sim {

struct NegativeGFuelSpec {
    bool enabled = true;               ///< False for electric/battery propulsion (immune to fuel unporting)
    double collectorCapacityKg = 28.0; ///< Baffled negative-G collector/hopper cell usable fuel mass (kg)
    double minDrainKgS = 0.025;        ///< Minimum fuel-line/float-bowl drain rate under -G even at idle (kg/s)
    double refillRateKgS = 14.0;       ///< Boost-pump collector refill rate once positive G returns (kg/s)
    double unportThresholdG = -0.05;   ///< Normal load factor Nz below which main tank pickups unport (G)
    double primeThresholdG = 0.15;     ///< Normal load factor Nz above which boost pumps re-prime collector (G)
};

struct NegativeGFuelState {
    bool enabled = true;
    double collectorFraction = 1.0;    ///< Remaining baffled collector fuel fraction [0, 1]
    double negativeGDurationS = 0.0;   ///< Continuous time spent below unportThresholdG (s)
    bool unported = false;             ///< Main tank pickups currently unported (drawing from collector)
    bool starved = false;              ///< Collector cell exhausted -> engine fuel starvation active
    double throttleScale = 1.0;        ///< Physical fuel-delivery throttle authority [0..1] (0 when starved)
};

/// Stateful per-aircraft negative-G / inverted fuel-feed model.
class NegativeGFuelFeed {
public:
    NegativeGFuelFeed() = default;

    void configure(bool enabled, double collectorCapacityKg, double minDrainKgS, double refillRateKgS) noexcept;
    void reset() noexcept;

    /// Advance collector-tank balance by `dtS` under normal load factor `nzG` and total engine fuel flow `fuelFlowKgS`.
    /// Returns true if starvation state transitioned on this step.
    bool step(double nzG, double fuelFlowKgS, double dtS) noexcept;

    const NegativeGFuelSpec& spec() const noexcept { return spec_; }
    const NegativeGFuelState& state() const noexcept { return state_; }

private:
    NegativeGFuelSpec spec_{};
    NegativeGFuelState state_{};
};

} // namespace fsim::sim
