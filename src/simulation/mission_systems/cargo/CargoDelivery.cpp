#include "simulation/mission_systems/cargo/CargoDelivery.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsim::ms::cargo {

namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

class CargoDeliveryModel final : public Model {
public:
    explicit CargoDeliveryModel(const Card& card) {
        rampOpenS_ = std::max(0.0, card.value("ramp_open_s", 2.0));
        minAglM_ = std::max(0.0, card.value("min_agl_m", 90.0));
        maxAglM_ = std::max(minAglM_ + 100.0, card.value("max_agl_m", 9000.0));
        minAirspeedMs_ = std::max(10.0, card.value("min_airspeed_ms", 55.0));
        maxAirspeedMs_ = std::max(minAirspeedMs_ + 10.0, card.value("max_airspeed_ms", 155.0));
        defaultIntervalS_ = std::max(0.05, card.value("default_interval_s", 0.5));
    }

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::CargoDrop) return Reason::NotSupported;
        if (task.rounds < 1) return Reason::InvalidParameter;
        if (task.chaff < 0 || task.chaff > 2) return Reason::InvalidParameter;
        if (std::isfinite(task.intervalS) && task.intervalS < 0.0) return Reason::InvalidParameter;

        requestedDrops_ = task.rounds;
        dropsReleased_ = 0;
        dropsPendingConfirm_ = 0;
        storeFilter_ = task.chaff; // 0 = any cargo, 1 = cds-a22, 2 = 463l-pallet
        intervalS_ = (std::isfinite(task.intervalS) && task.intervalS > 0.0) ? task.intervalS : defaultIntervalS_;
        rampReadyAt_ = now + rampOpenS_;
        nextDropAt_ = rampReadyAt_;
        state_ = (rampOpenS_ > 0.0) ? CargoRampState::Opening : CargoRampState::Dropping;
        rampPosition_ = (rampOpenS_ > 0.0) ? 0.0 : 1.0;
        pendingRequest_ = false;
        finished_ = Reason::None;
        envelopeOk_ = true;
        return Reason::None;
    }

    void stop(double now) override {
        (void)now;
        pendingRequest_ = false;
        if (state_ != CargoRampState::Complete) {
            state_ = CargoRampState::Closed;
            rampPosition_ = 0.0;
        }
    }

    void idle(double now) override {
        (void)now;
        pendingRequest_ = false;
        state_ = CargoRampState::Closed;
        rampPosition_ = 0.0;
        finished_ = Reason::None;
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (requestedDrops_ <= 0) return kNan;
        return std::clamp(100.0 * static_cast<double>(dropsReleased_) / static_cast<double>(requestedDrops_), 0.0, 100.0);
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        (void)scene;
        (void)rng;
        if (state_ == CargoRampState::Closed || state_ == CargoRampState::Complete || finished_ != Reason::None) {
            return;
        }
        if (own.crashed || own.diverged) {
            finished_ = Reason::PayloadFailed;
            state_ = CargoRampState::Closed;
            return;
        }

        // Check physical airdrop envelope: AGL, calibrated airspeed (dynamic-pressure load on ramp & static line),
        // wings-level bank/pitch attitude limits, and 0.5..1.8 g structural load-factor interlock.
        const double aglM = std::isfinite(own.altitudeAglM) ? own.altitudeAglM : own.altitudeMslM;
        const double altMslM = std::isfinite(own.altitudeMslM) ? std::max(own.altitudeMslM, 0.0) : 0.0;
        const double tasMs = own.airspeedTrueMs;
        double casMs = kNan;
        if (std::isfinite(own.airspeedCalibratedMs) && own.airspeedCalibratedMs > 1.0) {
            casMs = own.airspeedCalibratedMs;
        } else if (std::isfinite(tasMs) && tasMs > 0.0) {
            // Compressible Saint-Venant Pitot CAS fallback (ICAO Doc 7488) when FDM CAS is omitted.
            const double tempK = (altMslM <= 11000.0) ? (288.15 - 0.0065 * altMslM) : 216.65;
            const double delta = geom::densityRatio(altMslM) * (tempK / 288.15);
            const double aLocal = std::sqrt(1.4 * 287.053 * tempK);
            const double mach = std::min(tasMs / aLocal, 1.0);
            const double qcOverP0 = (std::pow(1.0 + 0.2 * mach * mach, 3.5) - 1.0) * delta;
            casMs = 340.2940650819523 * std::sqrt(5.0 * (std::pow(qcOverP0 + 1.0, 2.0 / 7.0) - 1.0));
        }
        const double rollRad = std::isfinite(own.eulerRad[0]) ? own.eulerRad[0] : 0.0;
        const double pitchRad = std::isfinite(own.eulerRad[1]) ? own.eulerRad[1] : 0.0;
        const double loadG = std::isfinite(own.loadFactor) ? own.loadFactor : 1.0;
        constexpr double kMaxBankRad = 20.0 * (geom::kPi / 180.0);
        constexpr double kMaxPitchRad = 18.0 * (geom::kPi / 180.0);
        envelopeOk_ = std::isfinite(aglM) && aglM >= minAglM_ && aglM <= maxAglM_ &&
                      std::isfinite(casMs) && casMs >= minAirspeedMs_ && casMs <= maxAirspeedMs_ &&
                      std::abs(rollRad) <= kMaxBankRad && std::abs(pitchRad) <= kMaxPitchRad &&
                      loadG >= 0.5 && loadG <= 1.8;
        if (!envelopeOk_) {
            finished_ = Reason::OutOfReach;
            state_ = CargoRampState::Closed;
            rampPosition_ = 0.0;
            return;
        }

        if (state_ == CargoRampState::Opening) {
            if (rampOpenS_ > 0.0) {
                const double remaining = std::max(0.0, rampReadyAt_ - now);
                rampPosition_ = std::clamp(1.0 - remaining / rampOpenS_, 0.0, 1.0);
            } else {
                rampPosition_ = 1.0;
            }
            if (now + 1e-9 >= rampReadyAt_) {
                state_ = CargoRampState::Dropping;
                rampPosition_ = 1.0;
                nextDropAt_ = now;
            }
        }

        if (state_ == CargoRampState::Dropping && !pendingRequest_ &&
            (dropsReleased_ + dropsPendingConfirm_) < requestedDrops_ &&
            now + 1e-9 >= nextDropAt_) {
            pendingRequest_ = true;
            ++dropsPendingConfirm_;
            nextDropAt_ = now + intervalS_;
        }
    }

    bool takeCargoDropRequest(CargoDropRequest& out) override {
        if (!pendingRequest_) return false;
        pendingRequest_ = false;
        out.storeFilter = storeFilter_;
        return true;
    }

    void recordCargoDropOutcome(bool released, double droppedMassKg, double now) override {
        (void)now;
        if (dropsPendingConfirm_ > 0) --dropsPendingConfirm_;
        if (!released) {
            finished_ = Reason::Expended;
            state_ = CargoRampState::Closed;
            rampPosition_ = 0.0;
            return;
        }
        ++dropsReleased_;
        ++totalDropsCompleted_;
        if (std::isfinite(droppedMassKg) && droppedMassKg > 0.0) {
            totalDroppedKg_ += droppedMassKg;
        }
        if (dropsReleased_ >= requestedDrops_) {
            state_ = CargoRampState::Complete;
            finished_ = Reason::GoalReached;
        }
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"ramp_state", static_cast<double>(state_), "enum"});
        out.push_back({"ramp_position", rampPosition_, "1"});
        out.push_back({"envelope_ok", envelopeOk_ ? 1.0 : 0.0, "1"});
        out.push_back({"requested_drops", static_cast<double>(requestedDrops_), "1"});
        out.push_back({"drops_released", static_cast<double>(dropsReleased_), "1"});
        out.push_back({"total_drops", static_cast<double>(totalDropsCompleted_), "1"});
        out.push_back({"total_dropped_kg", totalDroppedKg_, "kg"});
        out.push_back({"store_filter", static_cast<double>(storeFilter_), "enum"});
    }

private:
    double rampOpenS_ = 2.0;
    double minAglM_ = 90.0;
    double maxAglM_ = 9000.0;
    double minAirspeedMs_ = 55.0;
    double maxAirspeedMs_ = 155.0;
    double defaultIntervalS_ = 0.5;

    CargoRampState state_ = CargoRampState::Closed;
    double rampPosition_ = 0.0;
    bool envelopeOk_ = true;
    int requestedDrops_ = 0;
    int dropsReleased_ = 0;
    int dropsPendingConfirm_ = 0;
    int totalDropsCompleted_ = 0;
    double totalDroppedKg_ = 0.0;
    int storeFilter_ = 0;
    double intervalS_ = 0.5;
    double rampReadyAt_ = 0.0;
    double nextDropAt_ = 0.0;
    bool pendingRequest_ = false;
    Reason finished_ = Reason::None;
};

} // namespace

std::unique_ptr<Model> makeCargoDelivery(const Card& card, std::uint16_t count) {
    (void)count;
    if (card.family != Family::CargoDelivery) return nullptr;
    return std::make_unique<CargoDeliveryModel>(card);
}

} // namespace fsim::ms::cargo
