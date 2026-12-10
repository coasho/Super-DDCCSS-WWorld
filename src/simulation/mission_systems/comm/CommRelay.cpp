#include "simulation/mission_systems/comm/CommRelay.h"
#include "simulation/mission_systems/ea/Jammer.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsim::ms::comm_payload {

namespace {

constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

class CommRelayModel final : public Model {
public:
    explicit CommRelayModel(const Card& card) {
        hwBandMinHz_ = std::max(1.0e6, card.value("band_min_hz", 225.0e6));
        hwBandMaxHz_ = std::max(hwBandMinHz_ + 1.0e6, card.value("band_max_hz", 1215.0e6));
        txPowerW_ = std::max(1.0, card.value("tx_power_w", 200.0));
        rxGainDbi_ = card.value("rx_gain_dbi", 3.0);
        channelBwHz_ = std::max(1.0e3, card.value("channel_bw_hz", 3.0e6));
        processingGainDb_ = card.value("processing_gain_db", 17.0);
        jamThresholdJToNDb_ = card.value("jam_threshold_j_to_n_db", 25.0);
        hopLatencyS_ = std::max(0.001, card.value("hop_latency_s", 0.015));
        hwMaxRangeM_ = std::max(1000.0, card.value("max_range_m", 450000.0));
        hwMaxHops_ = std::max(1, static_cast<int>(std::lround(card.value("max_hops", 2.0))));

        activeBandMinHz_ = hwBandMinHz_;
        activeBandMaxHz_ = hwBandMaxHz_;
        maxRangeM_ = hwMaxRangeM_;
        maxHops_ = hwMaxHops_;
    }

    Reason begin(const PayloadTask& task, double now) override {
        (void)now;
        if (task.kind != TaskKind::Relay) return Reason::NotSupported;
        if (task.rounds < 0 || task.rounds > 1) return Reason::InvalidParameter;

        const bool wantEnable = (task.rounds != 0);
        double reqMin = hwBandMinHz_;
        double reqMax = hwBandMaxHz_;
        if (std::isfinite(task.frequencyHz)) {
            if (!(task.frequencyHz > 0.0)) return Reason::InvalidParameter;
            const double bw = (std::isfinite(task.bandwidthHz) && task.bandwidthHz > 0.0)
                                  ? task.bandwidthHz
                                  : channelBwHz_;
            if (std::isfinite(task.bandwidthHz) && !(task.bandwidthHz > 0.0)) return Reason::InvalidParameter;
            reqMin = task.frequencyHz - 0.5 * bw;
            reqMax = task.frequencyHz + 0.5 * bw;
            if (reqMax < hwBandMinHz_ || reqMin > hwBandMaxHz_) return Reason::OutOfReach;
            reqMin = std::max(reqMin, hwBandMinHz_);
            reqMax = std::min(reqMax, hwBandMaxHz_);
            if (!(reqMax > reqMin)) return Reason::InvalidParameter;
        }
        int reqHops = hwMaxHops_;
        if (task.salvos > 0) {
            if (task.salvos > hwMaxHops_) return Reason::InvalidParameter;
            reqHops = task.salvos;
        }
        double reqRange = hwMaxRangeM_;
        if (std::isfinite(task.rangeScaleM)) {
            if (!(task.rangeScaleM > 0.0)) return Reason::InvalidParameter;
            reqRange = std::min(task.rangeScaleM, hwMaxRangeM_);
        }

        enabled_ = wantEnable;
        activeBandMinHz_ = reqMin;
        activeBandMaxHz_ = reqMax;
        maxHops_ = reqHops;
        maxRangeM_ = reqRange;
        if (!enabled_) {
            active_ = false;
            selfEnded_ = true;
            finished_ = Reason::GoalReached;
        } else {
            selfEnded_ = false;
            finished_ = Reason::None;
        }
        return Reason::None;
    }

    void stop(double now) override {
        (void)now;
        if (selfEnded_) {
            selfEnded_ = false;
            return;
        }
        // Cancelling a relay task restores default standby/disabled forwarding until re-enabled.
        enabled_ = false;
        active_ = false;
        finished_ = Reason::None;
    }

    void idle(double now) override {
        (void)now;
        active_ = false;
        jammed_ = false;
        selfEnded_ = false;
        finished_ = Reason::None;
        jamPowerDbm_ = -std::numeric_limits<double>::infinity();
        effJToNDb_ = -std::numeric_limits<double>::infinity();
        // Restore default enabled-on-operate behavior when payload is cycled off and back on.
        enabled_ = true;
        activeBandMinHz_ = hwBandMinHz_;
        activeBandMaxHz_ = hwBandMaxHz_;
        maxHops_ = hwMaxHops_;
        maxRangeM_ = hwMaxRangeM_;
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        return active_ ? 100.0 : 0.0;
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        (void)now;
        (void)rng;
        if (!enabled_ || own.crashed || own.diverged) {
            active_ = false;
            jammed_ = false;
            return;
        }
        active_ = true;

        // Textbook FHSS / spread-spectrum RF jamming link budget:
        // Compute exact in-band received jammer power P_J_in = P_rx * (overlapHz / B_J) across the active
        // relay tuning band, evaluate instantaneous jammer PSD across max(channelBwHz_, overlapHz) (so
        // narrowband spot jammers are not artificially diluted by the entire 990 MHz tuning span and
        // wideband barrage jammers dilute physically by B_J), then subtract FHSS processingGainDb_ once.
        double totalJamPowerW = 0.0;
        double totalJ0WHz = 0.0;
        const double effChannelBwHz = std::max(1.0e5, channelBwHz_);
        for (const Emission& e : scene.emissions()) {
            if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                e.state->crashed || e.state->diverged ||
                e.deceptionMode != EaDeceptionModeV1::Noise) {
                continue;
            }
            const double jBwHz = std::max(1.0, e.bandwidthHz);
            const double jLo = e.frequencyHz - 0.5 * jBwHz;
            const double jHi = e.frequencyHz + 0.5 * jBwHz;
            const double ovLo = std::max(jLo, activeBandMinHz_);
            const double ovHi = std::min(jHi, activeBandMaxHz_);
            const double ovHz = ovHi - ovLo;
            if (!(ovHz > 0.0)) continue;

            const double txGain = e.gainTowardsDbi(own.positionEcef);
            const double evalFreqHz = 0.5 * (ovLo + ovHi);
            const double lossDb = scene.pathLossDb(e.entity, evalFreqHz);
            const double rxTotalW = e.powerW * std::pow(10.0, (txGain + rxGainDbi_ - lossDb) / 10.0);
            const double rxInBandW = rxTotalW * std::clamp(ovHz / jBwHz, 0.0, 1.0);
            if (!(rxInBandW > 0.0) || !std::isfinite(rxInBandW)) continue;

            totalJamPowerW += rxInBandW;
            totalJ0WHz += rxInBandW / std::max(effChannelBwHz, ovHz);
        }
        const double n0 = kBoltzmannT0 * std::pow(10.0, 5.0 / 10.0);
        jamPowerDbm_ = (totalJamPowerW > 0.0)
                           ? (10.0 * std::log10(totalJamPowerW * 1000.0))
                           : -std::numeric_limits<double>::infinity();
        const double rawJToNDb = (totalJ0WHz > 0.0)
                                     ? (10.0 * std::log10(totalJ0WHz / n0))
                                     : -std::numeric_limits<double>::infinity();
        effJToNDb_ = std::isfinite(rawJToNDb)
                         ? (rawJToNDb - processingGainDb_)
                         : -std::numeric_limits<double>::infinity();
        jammed_ = std::isfinite(effJToNDb_) && (effJToNDb_ > jamThresholdJToNDb_);
    }

    bool commRelayParams(CommRelayParams& out) const override {
        if (!active_) return false;
        out.active = active_;
        out.jammed = jammed_;
        out.bandMinHz = activeBandMinHz_;
        out.bandMaxHz = activeBandMaxHz_;
        out.txPowerW = txPowerW_;
        out.rxGainDbi = rxGainDbi_;
        out.channelBwHz = channelBwHz_;
        out.processingGainDb = processingGainDb_;
        out.jamThresholdJToNDb = jamThresholdJToNDb_;
        out.hopLatencyS = hopLatencyS_;
        out.maxRangeM = maxRangeM_;
        out.maxHops = maxHops_;
        return true;
    }

    void setCommRelayStats(std::uint64_t relayedPackets, double lastRelayTimeS) override {
        relayedPackets_ = relayedPackets;
        lastRelayTimeS_ = lastRelayTimeS;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"active", active_ ? 1.0 : 0.0, "1"});
        out.push_back({"enabled", enabled_ ? 1.0 : 0.0, "1"});
        out.push_back({"relay_available", (active_ && !jammed_ && maxHops_ >= 2) ? 1.0 : 0.0, "1"});
        out.push_back({"jammed", jammed_ ? 1.0 : 0.0, "1"});
        out.push_back({"jam_power", std::isfinite(jamPowerDbm_) ? jamPowerDbm_ : kNan, "dBm"});
        out.push_back({"j_to_n", std::isfinite(effJToNDb_) ? effJToNDb_ : kNan, "dB"});
        out.push_back({"band_min", activeBandMinHz_, "Hz"});
        out.push_back({"band_max", activeBandMaxHz_, "Hz"});
        out.push_back({"hop_latency_s", hopLatencyS_, "s"});
        out.push_back({"max_range_m", maxRangeM_, "m"});
        out.push_back({"max_hops", static_cast<double>(maxHops_), "1"});
        out.push_back({"relayed_packets", static_cast<double>(relayedPackets_), "1"});
        out.push_back({"last_relay_time_s", lastRelayTimeS_, "s"});
    }

private:
    double hwBandMinHz_ = 225.0e6;
    double hwBandMaxHz_ = 1215.0e6;
    double txPowerW_ = 200.0;
    double rxGainDbi_ = 3.0;
    double channelBwHz_ = 3.0e6;
    double processingGainDb_ = 17.0;
    double jamThresholdJToNDb_ = 25.0;
    double hopLatencyS_ = 0.015;
    double hwMaxRangeM_ = 450000.0;
    int hwMaxHops_ = 2;

    bool enabled_ = true;
    bool active_ = false;
    bool jammed_ = false;
    bool selfEnded_ = false;
    Reason finished_ = Reason::None;
    double activeBandMinHz_ = 225.0e6;
    double activeBandMaxHz_ = 1215.0e6;
    double maxRangeM_ = 450000.0;
    int maxHops_ = 2;
    double jamPowerDbm_ = -std::numeric_limits<double>::infinity();
    double effJToNDb_ = -std::numeric_limits<double>::infinity();
    std::uint64_t relayedPackets_ = 0;
    double lastRelayTimeS_ = kNan;
};

} // namespace

std::unique_ptr<Model> makeCommRelay(const Card& card, std::uint16_t count) {
    (void)count;
    if (card.family != Family::CommRelay) return nullptr;
    return std::make_unique<CommRelayModel>(card);
}

} // namespace fsim::ms::comm_payload
