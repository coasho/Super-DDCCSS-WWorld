#include "simulation/mission_systems/comm/CommTerminal.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "foundation/core/Attitude.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace fsim::ms::comm_payload {

namespace {

constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
constexpr double kPi = geom::kPi;
constexpr double kLight = 299792458.0;
constexpr double kIffBwHz = 3.0e6;

// Generic Link-16 class fallback used only when a synthetic card omits parameters;
// all maintained comm_terminal cards declare their own parameters in assets/payloads/*.json.
struct CommClassDefaults {
    double bandMinHz = 969.0e6;
    double bandMaxHz = 1206.0e6;
    double txPowerW = 200.0;
    double channelBwHz = 3.0e6;
    double processingGainDb = 17.1; // Link-16 51-channel FHSS processing gain (10*log10(51))
    double jamThresholdJToNDb = 25.0;
    double rxGainDbi = 0.0;
    bool iffCapable = false;
    bool iffMode5 = false;
};

class CommTerminal final : public Model {
public:
    explicit CommTerminal(const Card& card) {
        const CommClassDefaults def{};
        bandMinHz_ = card.value("frequency_min_hz", def.bandMinHz);
        bandMaxHz_ = card.value("frequency_max_hz", def.bandMaxHz);
        txPowerW_ = card.value("tx_power_w", def.txPowerW);
        channelBwHz_ = card.value("channel_bandwidth_hz", def.channelBwHz);
        processingGainDb_ = card.value("processing_gain_db", def.processingGainDb);
        jamThresholdJToNDb_ = card.value("jam_threshold_j_to_n_db", def.jamThresholdJToNDb);
        rxGainDbi_ = card.value("antenna_gain_dbi", def.rxGainDbi);
        iffCapable_ = card.value("iff_capable", def.iffCapable ? 1.0 : 0.0) > 0.5;
        iffMode5_ = card.value("iff_mode5", def.iffMode5 ? 1.0 : 0.0) > 0.5;
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng&) override {
        if (own.crashed || own.diverged) {
            idle(now);
            return;
        }
        active_ = true;
        // Textbook FHSS / spread-spectrum RF jamming link budget (Torrieri / Poisel):
        // With instantaneous channel bandwidth B_ch and spread-spectrum processing gain G_p = W_ss / B_ch,
        // the effective spread bandwidth is W_ss = B_ch * 10^(G_p/10). Any jammer with in-band power P_J_in
        // overlapping width ovHz inside [bandMinHz_, bandMaxHz_] yields post-despreading effective PSD:
        //   J0_eff = P_J_in / max(W_ss, ovHz)
        // which reduces identically to (P_J_in / B_ch) / G_p for narrowband spot jamming (ovHz <= B_ch),
        // rho * (P_J_in / ovHz) = P_J_in / W_ss for partial-band jamming (B_ch < ovHz <= W_ss), and
        // P_J_in / ovHz for full-/multi-band barrage jamming (ovHz >= W_ss) without double-discounting G_p.
        const double effChannelBwHz = std::max(1.0e3, channelBwHz_);
        const double spreadBwHz = effChannelBwHz * std::pow(10.0, std::max(0.0, processingGainDb_) / 10.0);
        double totalJamPowerW = 0.0;
        double totalEffJ0 = 0.0;
        for (const Emission& e : scene.emissions()) {
            if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                e.state->crashed || e.state->diverged ||
                e.deceptionMode != EaDeceptionModeV1::Noise) continue;
            const double jBwHz = std::max(1.0, e.bandwidthHz);
            const double jLo = e.frequencyHz - 0.5 * jBwHz;
            const double jHi = e.frequencyHz + 0.5 * jBwHz;
            const double ovLo = std::max(jLo, bandMinHz_);
            const double ovHi = std::min(jHi, bandMaxHz_);
            const double ovHz = ovHi - ovLo;
            if (!(ovHz > 0.0)) continue;
            const double txGain = e.gainTowardsDbi(own.positionEcef);
            const double evalFreqHz = 0.5 * (ovLo + ovHi);
            const double lossDb = scene.pathLossDb(e.entity, evalFreqHz);
            const double bladeRxDb = (rxGainDbi_ <= 6.0) ? bladeAntennaGainTowardsDb(own, e.state->positionEcef) : 0.0;
            const double rxTotalW = e.powerW * std::pow(10.0, (txGain + rxGainDbi_ + bladeRxDb - lossDb) / 10.0);
            const double rxInBandW = rxTotalW * std::clamp(ovHz / jBwHz, 0.0, 1.0);
            if (!(rxInBandW > 0.0) || !std::isfinite(rxInBandW)) continue;
            totalJamPowerW += rxInBandW;
            totalEffJ0 += rxInBandW / std::max(spreadBwHz, ovHz);
        }
        const double n0 = kBoltzmannT0 * std::pow(10.0, 5.0 / 10.0);
        jamPowerDbm_ = (totalJamPowerW > 0.0) ? (10.0 * std::log10(totalJamPowerW * 1000.0)) : -std::numeric_limits<double>::infinity();
        effJToNDb_ = (totalEffJ0 > 0.0) ? (10.0 * std::log10(totalEffJ0 / n0)) : -std::numeric_limits<double>::infinity();
        jammed_ = std::isfinite(effJToNDb_) && (effJToNDb_ > jamThresholdJToNDb_);

        // Two-way STANAG 4193 / ICAO Annex 10 Mode 5 IFF:
        // - Checks cooperative transponder state on target
        // - Evaluates 1030 MHz interrogation uplink (30 dBW interrogator ERP, -77 dBm transponder MTL + 1030 MHz jamming)
        // - Evaluates 1090 MHz reply downlink (27 dBW transponder ERP, -80 dBm interrogator MTL + 1090 MHz jamming)
        iffInRangeCount_ = 0;
        iffJammed_ = false;
        if (iffCapable_) {
            // Mode 5 MSK spread-spectrum processing gain (~12 dB) vs legacy unspread Mode S/3A
            const double iffAjLin = std::pow(10.0, (iffMode5_ ? 12.0 : 0.0) / 10.0);
            double ownJ01090 = 0.0;
            for (const Emission& e : scene.emissions()) {
                if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                    e.state->crashed || e.state->diverged ||
                    e.deceptionMode != EaDeceptionModeV1::Noise) continue;
                const double ov1090 = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, kIffReplyHz, kIffBwHz);
                if (!(ov1090 > 0.0)) continue;
                const double txGain = e.gainTowardsDbi(own.positionEcef);
                const double lossDb = scene.pathLossDb(e.entity, kIffReplyHz);
                const double bladeRxDb = (rxGainDbi_ <= 6.0) ? bladeAntennaGainTowardsDb(own, e.state->positionEcef) : 0.0;
                ownJ01090 += ea::receivedJammerDensityWHz(e.powerW, txGain, rxGainDbi_ + bladeRxDb, lossDb, e.bandwidthHz, ov1090);
            }
            const double ownJamDeg1090Db = (ownJ01090 > 0.0)
                                               ? (10.0 * std::log10(1.0 + ownJ01090 / (n0 * iffAjLin)))
                                               : 0.0;
            iffJammed_ = ownJamDeg1090Db > 15.0;

            // Pre-collect active 1030 MHz noise jammers once outside the target loop (O(E + N*J_1030) instead of O(N*E)).
            struct Jammer1030 {
                const Emission* em = nullptr;
                double overlap = 0.0;
            };
            std::array<Jammer1030, 32> jammers1030{};
            std::size_t jammer1030Count = 0;
            for (const Emission& e : scene.emissions()) {
                if (jammer1030Count >= jammers1030.size()) break;
                if (e.mode != EmitterMode::Jammer || !e.state ||
                    e.state->crashed || e.state->diverged ||
                    e.deceptionMode != EaDeceptionModeV1::Noise) continue;
                const double ov1030 = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, kIffInterrogateHz, kIffBwHz);
                if (ov1030 > 0.0) jammers1030[jammer1030Count++] = {&e, ov1030};
            }

            std::uint32_t ids[512];
            const sim::VehicleState* targets[512];
            const std::size_t n = scene.targets(ids, targets, 512);
            constexpr double kIffReplyOverInterrogateDb = 0.49147402199679215; // 20*log10(1090 / 1030)
            for (std::size_t k = 0; k < n; ++k) {
                if (!targets[k] || targets[k]->crashed || targets[k]->diverged || scene.role(ids[k]) != Role::Aircraft) continue;
                if (!scene.iffTransponderActive(ids[k])) continue;
                double los[3];
                const double r = geom::lineOfSight(own, targets[k]->positionEcef, los);
                if (!(r > 1.0)) continue;

                // O(1) L-band free-space link-budget pre-check before any terrain/horizon pathLossDb query:
                // skips unreachable or blade-shadowed aircraft immediately without invoking wrong-band 10 GHz
                // scene.masked() (L-band 1030/1090 MHz ridge diffraction is ~10 dB gentler than X-band).
                const double ownBladeDb = (rxGainDbi_ <= 6.0) ? bladeAntennaGainTowardsDb(own, targets[k]->positionEcef) : 0.0;
                const double tgtBladeDb = bladeAntennaGainTowardsDb(*targets[k], own.positionEcef);
                const double fspl1030Db = 20.0 * std::log10(4.0 * kPi * r * kIffInterrogateHz / kLight);
                if (iffLinkMarginDb(30.0 + ownBladeDb, fspl1030Db, tgtBladeDb, -74.0) < 0.0) continue;
                if (iffLinkMarginDb(27.0 + tgtBladeDb, fspl1030Db + kIffReplyOverInterrogateDb,
                                    rxGainDbi_ + ownBladeDb, -80.0 + ownJamDeg1090Db) < 0.0) continue;

                // Exact 1030 MHz L-band ITU-R P.528 + Delta-Bullington terrain diffraction + atmospheric path loss
                const double loss1030Db = scene.pathLossDb(ids[k], kIffInterrogateHz);
                if (!std::isfinite(loss1030Db)) continue;
                // ICAO Annex 10 Vol. IV 3.1.2.10.1 nominal transponder Minimum Triggering Level (-74 dBm)
                if (iffLinkMarginDb(30.0 + ownBladeDb, loss1030Db, tgtBladeDb, -74.0) < 0.0) continue;

                // Evaluate 1030 MHz noise jamming at the target transponder only when unjammed 1030 MHz uplink closes
                double tgtJ01030 = 0.0;
                for (std::size_t ji = 0; ji < jammer1030Count; ++ji) {
                    const Emission& e = *jammers1030[ji].em;
                    if (e.entity == ids[k]) continue;
                    double loss1030JamDb = scene.pairPathLossDb(e.entity, ids[k], kIffInterrogateHz);
                    if (!std::isfinite(loss1030JamDb)) {
                        const double dx = targets[k]->positionEcef[0] - e.state->positionEcef[0];
                        const double dy = targets[k]->positionEcef[1] - e.state->positionEcef[1];
                        const double dz = targets[k]->positionEcef[2] - e.state->positionEcef[2];
                        const double jr = std::max(1.0, std::sqrt(dx * dx + dy * dy + dz * dz));
                        loss1030JamDb = 20.0 * std::log10(4.0 * kPi * jr * kIffInterrogateHz / kLight);
                    }
                    const double txGain = e.gainTowardsDbi(targets[k]->positionEcef);
                    tgtJ01030 += ea::receivedJammerDensityWHz(e.powerW, txGain, 0.0, loss1030JamDb, e.bandwidthHz, jammers1030[ji].overlap);
                }
                const double tgtJamDeg1030Db = (tgtJ01030 > 0.0)
                                                   ? (10.0 * std::log10(1.0 + tgtJ01030 / (n0 * iffAjLin)))
                                                   : 0.0;
                if (tgtJamDeg1030Db > 0.0 &&
                    iffLinkMarginDb(30.0 + ownBladeDb, loss1030Db, tgtBladeDb, -74.0 + tgtJamDeg1030Db) < 0.0) continue;

                const double loss1090Db = scene.pathLossDb(ids[k], kIffReplyHz);
                if (std::isfinite(loss1090Db) &&
                    iffLinkMarginDb(27.0 + tgtBladeDb, loss1090Db, rxGainDbi_ + ownBladeDb, -80.0 + ownJamDeg1090Db) >= 0.0) {
                    ++iffInRangeCount_;
                }
            }
        }
    }

    void idle(double) override {
        active_ = false;
        jammed_ = false;
        iffJammed_ = false;
        iffInRangeCount_ = 0;
    }

    bool commLinkParams(CommLinkParams& out) const override {
        if (!active_) return false;
        out.bandMinHz = bandMinHz_;
        out.bandMaxHz = bandMaxHz_;
        out.txPowerW = txPowerW_;
        out.channelBwHz = channelBwHz_;
        out.processingGainDb = processingGainDb_;
        out.jamThresholdJToNDb = jamThresholdJToNDb_;
        out.rxGainDbi = rxGainDbi_;
        out.iffCapable = iffCapable_;
        out.iffMode5 = iffMode5_;
        return true;
    }

    bool isIffCapable() const override { return iffCapable_; }

    bool coversCommFrequency(double frequencyHz) const override {
        return std::isfinite(frequencyHz) && frequencyHz >= bandMinHz_ && frequencyHz <= bandMaxHz_;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"active", active_ ? 1.0 : 0.0, ""});
        out.push_back({"link_available", (active_ && !jammed_) ? 1.0 : 0.0, ""});
        out.push_back({"jammed", jammed_ ? 1.0 : 0.0, ""});
        out.push_back({"jam_power", std::isfinite(jamPowerDbm_) ? jamPowerDbm_ : std::numeric_limits<double>::quiet_NaN(), "dBm"});
        out.push_back({"j_to_n", std::isfinite(effJToNDb_) ? effJToNDb_ : std::numeric_limits<double>::quiet_NaN(), "dB"});
        out.push_back({"tx_power", txPowerW_, "W"});
        out.push_back({"processing_gain", processingGainDb_, "dB"});
        out.push_back({"band_min", bandMinHz_, "Hz"});
        out.push_back({"band_max", bandMaxHz_, "Hz"});
        out.push_back({"iff_capable", iffCapable_ ? 1.0 : 0.0, ""});
        out.push_back({"iff_mode5", iffMode5_ ? 1.0 : 0.0, ""});
        out.push_back({"iff_jammed", iffJammed_ ? 1.0 : 0.0, ""});
        out.push_back({"iff_in_range", static_cast<double>(iffInRangeCount_), ""});
    }

private:
    double bandMinHz_ = 969.0e6;
    double bandMaxHz_ = 1206.0e6;
    double txPowerW_ = 200.0;
    double channelBwHz_ = 3.0e6;
    double processingGainDb_ = 17.0;
    double jamThresholdJToNDb_ = 25.0;
    double rxGainDbi_ = 0.0;
    bool iffCapable_ = false;
    bool iffMode5_ = false;

    bool active_ = false;
    bool jammed_ = false;
    bool iffJammed_ = false;
    double jamPowerDbm_ = -std::numeric_limits<double>::infinity();
    double effJToNDb_ = -std::numeric_limits<double>::infinity();
    std::size_t iffInRangeCount_ = 0;
};

} // namespace

double iffLinkMarginDb(double txErpDbw, double pathLossDb, double rxGainDbi, double rxSensitivityDbm) noexcept {
    const double rxDbm = (txErpDbw + 30.0) - pathLossDb + rxGainDbi;
    return rxDbm - rxSensitivityDbm;
}

double bladeAntennaElevationGainDb(double bodyElevationRad) noexcept {
    if (!std::isfinite(bodyElevationRad)) return 0.0;
    const double absEl = std::min(0.5 * kPi, std::fabs(bodyElevationRad));
    constexpr double kFlatEdgeRad = 0.25 * kPi; // +-45 deg flat horizon coverage (RTCA DO-181F / MIL-STD-6016)
    if (absEl <= kFlatEdgeRad) return 0.0;
    const double u = (absEl - kFlatEdgeRad) / (0.5 * kPi - kFlatEdgeRad); // [0, 1]
    const double s = std::sin(0.5 * kPi * u);
    return -15.0 * s * s; // Smooth C1 roll-off to -15 dB zenith/nadir cone-of-silence axial null
}

double bladeAntennaGainTowardsDb(const sim::VehicleState& self, const double targetEcef[3]) noexcept {
    if (!targetEcef) return 0.0;
    const double dx = targetEcef[0] - self.positionEcef[0];
    const double dy = targetEcef[1] - self.positionEcef[1];
    const double dz = targetEcef[2] - self.positionEcef[2];
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!(dist > 1.0) || !std::isfinite(dist)) return 0.0;

    // Extract body Z-axis (downward normal to wing plane) in ECEF from rotationBodyToEcef or attitude quaternion.
    double zEcef[3] = {self.rotationBodyToEcef[2], self.rotationBodyToEcef[5], self.rotationBodyToEcef[8]};
    double zNorm = std::sqrt(zEcef[0] * zEcef[0] + zEcef[1] * zEcef[1] + zEcef[2] * zEcef[2]);
    if (zNorm < 0.5) {
        const double qNormSq = self.attitudeEcefToBody[0] * self.attitudeEcefToBody[0] +
                               self.attitudeEcefToBody[1] * self.attitudeEcefToBody[1] +
                               self.attitudeEcefToBody[2] * self.attitudeEcefToBody[2] +
                               self.attitudeEcefToBody[3] * self.attitudeEcefToBody[3];
        if (qNormSq < 0.25) return 0.0; // Synthetic state without initialized attitude -> preserve 0 dB omnidirectional
        double r[9];
        core::attitude::bodyToEcefFromQuaternion(self.attitudeEcefToBody, r);
        zEcef[0] = r[2];
        zEcef[1] = r[5];
        zEcef[2] = r[8];
        zNorm = std::sqrt(zEcef[0] * zEcef[0] + zEcef[1] * zEcef[1] + zEcef[2] * zEcef[2]);
        if (zNorm < 0.5) return 0.0;
    }
    const double sinAbsEl = std::clamp(std::fabs((dx * zEcef[0] + dy * zEcef[1] + dz * zEcef[2]) / (dist * zNorm)), 0.0, 1.0);
    // Exact O(1) fast-path: sin(45 deg) = sqrt(0.5); skip asin() completely whenever within +-45 deg of wing plane!
    constexpr double kSin45 = 0.7071067811865475;
    if (sinAbsEl <= kSin45) return 0.0;
    return bladeAntennaElevationGainDb(std::asin(sinAbsEl));
}

std::unique_ptr<Model> makeCommTerminal(const Card& card, std::uint16_t count) {
    (void)count;
    return std::make_unique<CommTerminal>(card);
}

} // namespace fsim::ms::comm_payload
