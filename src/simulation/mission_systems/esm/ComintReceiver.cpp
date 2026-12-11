#include "simulation/mission_systems/esm/ComintReceiver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace fsim::ms::esm {

namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

class ComintReceiverModel final : public Model {
public:
    ComintReceiverModel(const Card& card, std::unique_ptr<Model> base)
        : base_(std::move(base)),
          bandMinHz_(card.value("frequency_min_hz", 30.0e6)),
          bandMaxHz_(card.value("frequency_max_hz", 18.0e9)) {}

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        if (!base_) return;
        base_->step(now, own, scene, rng);
        updateClassifications(scene);
    }

    void idle(double now) override {
        if (base_) base_->idle(now);
        observedWaveforms_.clear();
        resetCounters();
    }

    void contacts(std::vector<Contact>& out) const override {
        if (base_) base_->contacts(out);
    }

    void report(std::vector<PayloadValue>& out) const override {
        if (base_) base_->report(out);
        out.push_back({"comint_capable", 1.0, "1"});
        out.push_back({"comint_band_min_hz", bandMinHz_, "Hz"});
        out.push_back({"comint_band_max_hz", bandMaxHz_, "Hz"});
        out.push_back({"comint_vhf_contacts", static_cast<double>(vhfCount_), "1"});
        out.push_back({"comint_uhf_contacts", static_cast<double>(uhfCount_), "1"});
        out.push_back({"comint_lband_contacts", static_cast<double>(lbandCount_), "1"});
        out.push_back({"comint_shf_contacts", static_cast<double>(shfCount_), "1"});
        out.push_back({"comint_link16_nets", static_cast<double>(link16Count_), "1"});
        out.push_back({"comint_uhf_nets", static_cast<double>(uhfNetCount_), "1"});
        out.push_back({"comint_directional_nets", static_cast<double>(directionalCount_), "1"});
        out.push_back({"comint_last_band", static_cast<double>(lastBand_), "enum"});
        out.push_back({"comint_last_network", static_cast<double>(lastNetwork_), "enum"});
        out.push_back({"comint_last_freq_hz", lastFreqHz_, "Hz"});
        out.push_back({"comint_last_bearing_rad", lastBearingRad_, "rad"});
        out.push_back({"comint_last_bearing_sigma_rad", lastBearingSigmaRad_, "rad"});
        out.push_back({"comint_last_strength_dbm", lastStrengthDbm_, "dBm"});
        out.push_back({"comint_geolocated_contacts", static_cast<double>(geolocatedCount_), "1"});
    }

private:
    void resetCounters() noexcept {
        vhfCount_ = uhfCount_ = lbandCount_ = shfCount_ = 0;
        link16Count_ = uhfNetCount_ = directionalCount_ = 0;
        geolocatedCount_ = 0;
        lastBand_ = ComintBand::Unknown;
        lastNetwork_ = ComintNetworkClass::Unknown;
        lastFreqHz_ = kNan;
        lastBearingRad_ = kNan;
        lastBearingSigmaRad_ = kNan;
        lastStrengthDbm_ = kNan;
    }

    struct ObservedWaveform {
        double bandwidthHz = 0.0;
        double powerW = 0.0;
    };

    void updateClassifications(const Scene& scene) {
        resetCounters();
        if (!base_) return;
        heldScratch_.clear();
        base_->contacts(heldScratch_);
        nextWaveforms_.clear();
        if (heldScratch_.empty()) {
            observedWaveforms_.clear();
            return;
        }
        const auto& emissions = scene.emissions();
        // Pre-filter live datalink emissions once per step so non-datalink radars/jammers/seekers
        // are never scanned inside the per-contact COMINT classification loop.
        datalinkEmitScratch_.clear();
        for (const Emission& e : emissions) {
            if (e.mode == EmitterMode::Datalink && std::isfinite(e.frequencyHz)) {
                datalinkEmitScratch_.push_back(&e);
            }
        }
        double bestStrength = -std::numeric_limits<double>::infinity();
        for (const Contact& c : heldScratch_) {
            if (c.mode != EmitterMode::Datalink) continue;
            // Enforce receiver RF front-end passband [bandMinHz_, bandMaxHz_].
            if (!std::isfinite(c.frequencyHz) || c.frequencyHz < bandMinHz_ || c.frequencyHz > bandMaxHz_) continue;

            // Resolve observed waveform bandwidth and power from matching live datalink emissions,
            // preserving the last observed waveform via O(log N) binary search while coasting in ESM memory.
            ObservedWaveform wf{};
            const auto prevIt = std::lower_bound(
                observedWaveforms_.begin(), observedWaveforms_.end(), c.id,
                [](const auto& entry, std::uint64_t id) noexcept { return entry.first < id; });
            if (prevIt != observedWaveforms_.end() && prevIt->first == c.id) {
                wf = prevIt->second;
            }
            const double freqTolHz = std::max(1.0e6, 0.02 * c.frequencyHz);
            double bestFreqDiff = std::numeric_limits<double>::infinity();
            for (const Emission* ep : datalinkEmitScratch_) {
                const Emission& e = *ep;
                if (e.entity != c.truth) continue;
                const double diff = std::fabs(e.frequencyHz - c.frequencyHz);
                if (diff <= freqTolHz && diff < bestFreqDiff) {
                    bestFreqDiff = diff;
                    if (std::isfinite(e.bandwidthHz) && e.bandwidthHz > 0.0) wf.bandwidthHz = e.bandwidthHz;
                    if (std::isfinite(e.powerW) && e.powerW > 0.0) wf.powerW = e.powerW;
                }
            }
            nextWaveforms_.emplace_back(c.id, wf);

            const ComintBand band = classifyComintBand(c.frequencyHz);
            const ComintNetworkClass net = classifyComintNetwork(c.frequencyHz, wf.bandwidthHz, wf.powerW);
            if (std::isfinite(c.latitudeRad) && std::isfinite(c.longitudeRad)) ++geolocatedCount_;
            switch (band) {
            case ComintBand::Vhf: ++vhfCount_; break;
            case ComintBand::Uhf: ++uhfCount_; break;
            case ComintBand::LBand: ++lbandCount_; break;
            case ComintBand::SBand:
            case ComintBand::CBand:
            case ComintBand::XBand:
            case ComintBand::KuBand: ++shfCount_; break;
            case ComintBand::Unknown: break;
            }
            switch (net) {
            case ComintNetworkClass::Link16Tdma: ++link16Count_; break;
            case ComintNetworkClass::UhfTactical:
            case ComintNetworkClass::VhfVoice: ++uhfNetCount_; break;
            case ComintNetworkClass::WidebandCdl:
            case ComintNetworkClass::DirectionalLpi: ++directionalCount_; break;
            case ComintNetworkClass::Unknown: break;
            }
            if (std::isfinite(c.strengthDb) && c.strengthDb > bestStrength) {
                bestStrength = c.strengthDb;
                lastBand_ = band;
                lastNetwork_ = net;
                lastFreqHz_ = c.frequencyHz;
                lastBearingRad_ = c.azimuthRad;
                lastBearingSigmaRad_ = c.bearingSigmaRad;
                lastStrengthDbm_ = c.strengthDb;
            }
        }
        std::sort(nextWaveforms_.begin(), nextWaveforms_.end(),
                  [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
        observedWaveforms_.swap(nextWaveforms_);
    }

    std::unique_ptr<Model> base_;
    std::vector<Contact> heldScratch_;
    std::vector<const Emission*> datalinkEmitScratch_;
    std::vector<std::pair<std::uint64_t, ObservedWaveform>> observedWaveforms_;
    std::vector<std::pair<std::uint64_t, ObservedWaveform>> nextWaveforms_;
    double bandMinHz_ = 30.0e6;
    double bandMaxHz_ = 18.0e9;
    std::size_t vhfCount_ = 0;
    std::size_t uhfCount_ = 0;
    std::size_t lbandCount_ = 0;
    std::size_t shfCount_ = 0;
    std::size_t link16Count_ = 0;
    std::size_t uhfNetCount_ = 0;
    std::size_t directionalCount_ = 0;
    std::size_t geolocatedCount_ = 0;
    ComintBand lastBand_ = ComintBand::Unknown;
    ComintNetworkClass lastNetwork_ = ComintNetworkClass::Unknown;
    double lastFreqHz_ = kNan;
    double lastBearingRad_ = kNan;
    double lastBearingSigmaRad_ = kNan;
    double lastStrengthDbm_ = kNan;
};

} // namespace

ComintBand classifyComintBand(double frequencyHz) noexcept {
    if (!std::isfinite(frequencyHz) || !(frequencyHz > 0.0)) return ComintBand::Unknown;
    if (frequencyHz >= 30.0e6 && frequencyHz < 300.0e6) return ComintBand::Vhf;
    if (frequencyHz >= 300.0e6 && frequencyHz < 960.0e6) return ComintBand::Uhf;
    if (frequencyHz >= 960.0e6 && frequencyHz < 2.0e9) return ComintBand::LBand;
    if (frequencyHz >= 2.0e9 && frequencyHz < 4.0e9) return ComintBand::SBand;
    if (frequencyHz >= 4.0e9 && frequencyHz < 8.0e9) return ComintBand::CBand;
    if (frequencyHz >= 8.0e9 && frequencyHz < 12.0e9) return ComintBand::XBand;
    if (frequencyHz >= 12.0e9 && frequencyHz <= 18.0e9) return ComintBand::KuBand;
    return ComintBand::Unknown;
}

const char* comintBandName(ComintBand band) noexcept {
    switch (band) {
    case ComintBand::Vhf: return "vhf";
    case ComintBand::Uhf: return "uhf";
    case ComintBand::LBand: return "l_band";
    case ComintBand::SBand: return "s_band";
    case ComintBand::CBand: return "c_band";
    case ComintBand::XBand: return "x_band";
    case ComintBand::KuBand: return "ku_band";
    case ComintBand::Unknown: break;
    }
    return "unknown";
}

ComintNetworkClass classifyComintNetwork(double frequencyHz, double bandwidthHz, double powerW) noexcept {
    if (!std::isfinite(frequencyHz) || !(frequencyHz > 0.0)) return ComintNetworkClass::Unknown;
    const bool hasBw = std::isfinite(bandwidthHz) && bandwidthHz > 0.0;
    const bool hasPwr = std::isfinite(powerW) && powerW > 0.0;

    if (frequencyHz >= 30.0e6 && frequencyHz < 225.0e6) {
        return (hasBw && bandwidthHz >= 2.0e6) ? ComintNetworkClass::UhfTactical : ComintNetworkClass::VhfVoice;
    }
    if (frequencyHz >= 225.0e6 && frequencyHz < 960.0e6) {
        return ComintNetworkClass::UhfTactical;
    }
    if (frequencyHz >= 960.0e6 && frequencyHz <= 1215.0e6) {
        // Distinguish narrowband UHF/L-band tactical links from wideband 3 MHz+ Link 16 JTIDS/MIDS TDMA when BW is observed.
        if (hasBw && bandwidthHz < 2.0e5) return ComintNetworkClass::UhfTactical;
        return ComintNetworkClass::Link16Tdma;
    }
    if (frequencyHz >= 4.0e9 && frequencyHz < 12.0e9) {
        // Low-power wideband SHF waveforms (< 5 W & >= 20 MHz) match LPI directional links; higher power matches CDL.
        if (hasBw && hasPwr && bandwidthHz >= 20.0e6 && powerW < 5.0) return ComintNetworkClass::DirectionalLpi;
        return ComintNetworkClass::WidebandCdl;
    }
    if (frequencyHz >= 12.0e9 && frequencyHz <= 18.0e9) {
        if (hasBw && hasPwr && bandwidthHz < 5.0e6 && powerW >= 50.0) return ComintNetworkClass::WidebandCdl;
        return ComintNetworkClass::DirectionalLpi;
    }
    return ComintNetworkClass::Unknown;
}

const char* comintNetworkName(ComintNetworkClass netClass) noexcept {
    switch (netClass) {
    case ComintNetworkClass::VhfVoice: return "vhf_voice";
    case ComintNetworkClass::UhfTactical: return "uhf_tactical";
    case ComintNetworkClass::Link16Tdma: return "link16_tdma";
    case ComintNetworkClass::WidebandCdl: return "wideband_cdl";
    case ComintNetworkClass::DirectionalLpi: return "directional_lpi";
    case ComintNetworkClass::Unknown: break;
    }
    return "unknown";
}

std::unique_ptr<Model> makeComintReceiver(const Card& card, std::unique_ptr<Model> baseEsm) {
    if (!baseEsm) return nullptr;
    return std::make_unique<ComintReceiverModel>(card, std::move(baseEsm));
}

} // namespace fsim::ms::esm
