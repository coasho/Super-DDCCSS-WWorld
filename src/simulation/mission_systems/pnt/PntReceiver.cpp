#include "simulation/mission_systems/pnt/PntReceiver.h"
#include "simulation/mission_systems/ea/Jammer.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsim::ms::pnt {

namespace {

constexpr double kPi = geom::kPi;
constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
constexpr double kGpsL1Hz = 1.57542e9;
constexpr double kGpsL2Hz = 1.22760e9;
constexpr double kGpsBwHz = 20.46e6; ///< P(Y)/M-code military spread bandwidth

class PntReceiver final : public Model {
public:
    explicit PntReceiver(const Card& card) {
        // Generic pure-INS fallback when a synthetic card omits parameters;
        // maintained pnt cards declare their own parameters in assets/payloads/*.json.
        gnssCapable_ = card.value("gnss_capable", 0.0) > 0.5;
        driftRateMs_ = card.value("drift_rate_m_s", 0.412); // ~0.8 nmi/h navigation-grade INS
        nominalHorizM_ = card.value("nominal_horizontal_m", 20.0);
        nominalVertM_ = card.value("nominal_vertical_m", 15.0);
        carrierDbw_ = card.value("gnss_carrier_dbw", -160.0); // IS-GPS-200 -160 dBW P(Y) min
        noiseFigureDb_ = card.value("noise_figure_db", 3.0);
        antiJamDb_ = card.value("anti_jam_db", 24.0);
        lockThresholdDbHz_ = card.value("lock_threshold_dbhz", 22.0);
        horizErrorM_ = nominalHorizM_;
        vertErrorM_ = nominalVertM_;
        gnssLocked_ = gnssCapable_;
        cn0DbHz_ = gnssCapable_ ? effectiveGnssCn0DbHz(carrierDbw_, noiseFigureDb_, 0.0, antiJamDb_)
                                : std::numeric_limits<double>::quiet_NaN();
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng&) override {
        if (own.crashed || own.diverged) {
            idle(now);
            return;
        }
        if (!started_) {
            started_ = true;
            startS_ = now;
            lastS_ = now;
        }
        const double dt = std::max(0.0, now - lastS_);
        lastS_ = now;
        uptimeS_ = std::max(0.0, now - startS_);

        if (!gnssCapable_) {
            // Pure INS (an-asn-109): immune to RF jamming; grows with Schuler oscillation + drift rate
            jammed_ = false;
            gnssLocked_ = false;
            cn0DbHz_ = std::numeric_limits<double>::quiet_NaN();
            jToSDb_ = -std::numeric_limits<double>::infinity();
            horizErrorM_ = insHorizontalErrorM(uptimeS_, driftRateMs_, nominalHorizM_);
            vertErrorM_ = nominalVertM_ + 0.02 * uptimeS_;
            velErrorMs_ = 0.5 + 0.0005 * uptimeS_;
            return;
        }

        // Military SAASM GPS (magr-2k): evaluate live RF jammer density across L1 and L2 using
        // RTCA DO-228 dorsal patch antenna elevation roll-off + airframe belly shielding, plus
        // dorsal sky-view shadowing under steep bank / inverted flight.
        const double antUp[3] = {
            -own.rotationBodyToEcef[2],
            -own.rotationBodyToEcef[5],
            -own.rotationBodyToEcef[8],
        };
        const double antLen = std::sqrt(antUp[0] * antUp[0] + antUp[1] * antUp[1] + antUp[2] * antUp[2]);
        const double cl = std::cos(own.latitudeRad), sl = std::sin(own.latitudeRad);
        const double earthUp[3] = {cl * std::cos(own.longitudeRad), cl * std::sin(own.longitudeRad), sl};
        const bool isDefaultUnsetAttitude =
            (own.eulerRad[0] == 0.0 && own.eulerRad[1] == 0.0 && own.eulerRad[2] == 0.0 &&
             own.rotationBodyToEcef[0] == 1.0 && own.rotationBodyToEcef[4] == 1.0 &&
             own.rotationBodyToEcef[8] == 1.0 && own.rotationBodyToEcef[1] == 0.0 &&
             own.rotationBodyToEcef[2] == 0.0 && own.rotationBodyToEcef[5] == 0.0);
        double aUp[3] = {earthUp[0], earthUp[1], earthUp[2]};
        if (antLen > 1e-6 && !isDefaultUnsetAttitude) {
            aUp[0] = antUp[0] / antLen;
            aUp[1] = antUp[1] / antLen;
            aUp[2] = antUp[2] / antLen;
        }
        const double cosZenith = std::clamp(aUp[0] * earthUp[0] + aUp[1] * earthUp[1] + aUp[2] * earthUp[2], -1.0, 1.0);
        const double skyLossDb = dorsalGnssSkyLossDb(cosZenith);
        const double effCarrierDbw = carrierDbw_ - skyLossDb;

        double j0L1 = 0.0;
        double j0L2 = 0.0;
        for (const Emission& e : scene.emissions()) {
            if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                e.state->crashed || e.state->diverged ||
                e.deceptionMode != EaDeceptionModeV1::Noise) continue;
            const double ov1 = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, kGpsL1Hz, kGpsBwHz);
            const double ov2 = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, kGpsL2Hz, kGpsBwHz);
            if (ov1 <= 0.0 && ov2 <= 0.0) continue;
            const double txGain = e.gainTowardsDbi(own.positionEcef);
            const double dx = e.state->positionEcef[0] - own.positionEcef[0];
            const double dy = e.state->positionEcef[1] - own.positionEcef[1];
            const double dz = e.state->positionEcef[2] - own.positionEcef[2];
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double sinEl = (dist > 1e-3) ? std::clamp((dx * aUp[0] + dy * aUp[1] + dz * aUp[2]) / dist, -1.0, 1.0) : 0.0;
            const double rxGain = dorsalGnssAntennaGainDbi(std::asin(sinEl));
            if (ov1 > 0.0) {
                const double loss1 = scene.pathLossDb(e.entity, kGpsL1Hz);
                j0L1 += ea::receivedJammerDensityWHz(e.powerW, txGain, rxGain, loss1, e.bandwidthHz, ov1);
            }
            if (ov2 > 0.0) {
                const double loss2 = scene.pathLossDb(e.entity, kGpsL2Hz);
                j0L2 += ea::receivedJammerDensityWHz(e.powerW, txGain, rxGain, loss2, e.bandwidthHz, ov2);
            }
        }
        // Dual-frequency SAASM tracks the cleaner of L1 or L2
        const double bestJ0 = std::min(j0L1, j0L2);
        cn0DbHz_ = effectiveGnssCn0DbHz(effCarrierDbw, noiseFigureDb_, bestJ0, antiJamDb_);
        const double carrierW = std::pow(10.0, effCarrierDbw / 10.0);
        jToSDb_ = (bestJ0 > 0.0) ? (10.0 * std::log10(bestJ0 * kGpsBwHz / std::max(carrierW, 1e-30)))
                                 : -std::numeric_limits<double>::infinity();

        if (cn0DbHz_ < lockThresholdDbHz_) {
            const double noJamCn0 = effectiveGnssCn0DbHz(effCarrierDbw, noiseFigureDb_, 0.0, antiJamDb_);
            jammed_ = (bestJ0 > 0.0 && noJamCn0 >= lockThresholdDbHz_);
            gnssLocked_ = false;
            deniedS_ += dt;
            // Free-inertial coasting under GNSS denial follows Groves' 84.4-min Schuler horizontal
            // oscillation envelope + baro-inertial damped vertical channel (bounded against exponential
            // vertical INS divergence by pressure-altimeter aiding).
            horizErrorM_ = insHorizontalErrorM(deniedS_, driftRateMs_, nominalHorizM_);
            vertErrorM_ = nominalVertM_ + 25.0 * (1.0 - std::exp(-deniedS_ / 180.0)) + 0.004 * deniedS_;
            const double schulerVel =
                0.35 * driftRateMs_ * std::fabs(std::sin(2.0 * kPi * deniedS_ / kSchulerPeriodS));
            velErrorMs_ = 0.2 + schulerVel + 0.001 * deniedS_;
        } else {
            jammed_ = false;
            gnssLocked_ = true;
            const double degrade = std::max(1.0, std::pow(10.0, std::max(0.0, 42.0 - cn0DbHz_) / 20.0));
            const double targetHoriz = nominalHorizM_ * degrade;
            const double targetVert = nominalVertM_ * degrade;
            const double targetVel = 0.05 * degrade;
            // Smooth Kalman EGI reconvergence (~1.5 s time constant) prevents a single unjammed tick
            // from instantaneously teleporting away minutes of accumulated INS drift.
            if (deniedS_ > 0.0 && dt > 0.0) {
                const double decay = std::exp(-dt / 1.5);
                deniedS_ *= decay;
                if (deniedS_ < 1e-3) deniedS_ = 0.0;
                horizErrorM_ = targetHoriz + (horizErrorM_ - targetHoriz) * decay;
                vertErrorM_ = targetVert + (vertErrorM_ - targetVert) * decay;
                velErrorMs_ = targetVel + (velErrorMs_ - targetVel) * decay;
            } else {
                deniedS_ = 0.0;
                horizErrorM_ = targetHoriz;
                vertErrorM_ = targetVert;
                velErrorMs_ = targetVel;
            }
        }
    }

    void idle(double) override {
        started_ = false;
        uptimeS_ = 0.0;
        deniedS_ = 0.0;
        jammed_ = false;
        gnssLocked_ = false;
    }

    bool pntSolution(PntSolution& out) const override {
        if (!started_) return false;
        out.active = true;
        out.gnssCapable = gnssCapable_;
        out.gnssLocked = gnssLocked_;
        out.jammed = jammed_;
        out.horizErrorM = horizErrorM_;
        out.vertErrorM = vertErrorM_;
        out.velErrorMs = velErrorMs_;
        return true;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"valid", started_ ? 1.0 : 0.0, ""});
        out.push_back({"gnss_capable", gnssCapable_ ? 1.0 : 0.0, ""});
        out.push_back({"gnss_locked", gnssLocked_ ? 1.0 : 0.0, ""});
        out.push_back({"jammed", jammed_ ? 1.0 : 0.0, ""});
        out.push_back({"cn0", cn0DbHz_, "dB-Hz"});
        out.push_back({"j_to_s", std::isfinite(jToSDb_) ? jToSDb_ : std::numeric_limits<double>::quiet_NaN(), "dB"});
        out.push_back({"pos_error_h", horizErrorM_, "m"});
        out.push_back({"pos_error_v", vertErrorM_, "m"});
        out.push_back({"vel_error", velErrorMs_, "m/s"});
        out.push_back({"drift_rate", driftRateMs_, "m/s"});
        out.push_back({"uptime", uptimeS_, "s"});
    }

private:
    bool gnssCapable_ = false;
    double driftRateMs_ = 0.412;
    double nominalHorizM_ = 20.0;
    double nominalVertM_ = 15.0;
    double carrierDbw_ = -160.0;
    double noiseFigureDb_ = 3.0;
    double antiJamDb_ = 24.0;
    double lockThresholdDbHz_ = 22.0;

    bool started_ = false;
    bool gnssLocked_ = false;
    bool jammed_ = false;
    double startS_ = 0.0;
    double lastS_ = 0.0;
    double uptimeS_ = 0.0;
    double deniedS_ = 0.0;
    double cn0DbHz_ = std::numeric_limits<double>::quiet_NaN();
    double jToSDb_ = -std::numeric_limits<double>::infinity();
    double horizErrorM_ = 20.0;
    double vertErrorM_ = 15.0;
    double velErrorMs_ = 0.5;
};

} // namespace

double effectiveGnssCn0DbHz(double carrierPowerDbw, double noiseFigureDb,
                            double jammerDensityWHz, double antiJamMarginDb) noexcept {
    const double cW = std::pow(10.0, carrierPowerDbw / 10.0);
    const double n0 = kBoltzmannT0 * std::pow(10.0, noiseFigureDb / 10.0);
    const double ajLin = std::pow(10.0, std::max(0.0, antiJamMarginDb) / 10.0);
    const double effNoise = n0 + std::max(0.0, jammerDensityWHz) / ajLin;
    return 10.0 * std::log10(std::max(cW / std::max(effNoise, 1e-35), 1e-12));
}

double insHorizontalErrorM(double elapsedS, double driftRateMs, double initialErrorM) noexcept {
    const double t = std::max(0.0, elapsedS);
    const double schuler = 0.35 * driftRateMs * (kSchulerPeriodS / (2.0 * kPi)) * std::fabs(std::sin(2.0 * kPi * t / kSchulerPeriodS));
    return std::max(0.0, initialErrorM) + driftRateMs * t + schuler;
}

double dorsalGnssAntennaGainDbi(double elevationAboveWingRad) noexcept {
    // RTCA DO-228 / Kaplan & Hegarty airborne dorsal hemispherical patch antenna pattern:
    //   el >= +20 deg : 0.0 dBi (zenith hemisphere)
    //   +5 .. +20 deg : -2.5 .. 0.0 dBi
    //    0 .. +5  deg : -4.0 .. -2.5 dBi (horizon roll-off)
    //  -20 ..  0  deg : -15.0 .. -4.0 dBi (wing/fuselage edge diffraction)
    //   el <= -20 deg : -15.0 dBi (metallic fuselage belly shielding)
    const double elDeg = elevationAboveWingRad * (180.0 / kPi);
    if (elDeg >= 20.0) return 0.0;
    if (elDeg >= 5.0) {
        const double t = (elDeg - 5.0) / 15.0;
        return -2.5 + 2.5 * t * t * (3.0 - 2.0 * t);
    }
    if (elDeg >= 0.0) {
        const double t = elDeg / 5.0;
        return -4.0 + 1.5 * t;
    }
    if (elDeg >= -20.0) {
        const double t = (elDeg + 20.0) / 20.0;
        return -15.0 + 11.0 * t * t * (3.0 - 2.0 * t);
    }
    return -15.0;
}

double dorsalGnssSkyLossDb(double cosAntennaToEarthZenith) noexcept {
    // Upper-hemisphere constellation visibility for a dorsal patch antenna:
    //   bank <= 60 deg (cos >= 0.50) : full constellation (0 dB loss)
    //   60 .. 95 deg (0.50 -> -0.087): progressive satellite masking & PDOP degradation (0 -> 14 dB)
    //   inverted (cos < -0.087)      : fuselage blocks upper sky hemisphere (14 -> 26 dB -> INS coasting)
    const double c = std::clamp(cosAntennaToEarthZenith, -1.0, 1.0);
    if (c >= 0.50) return 0.0;
    if (c >= -0.087) {
        const double u = (0.50 - c) / 0.587;
        return 14.0 * u * u;
    }
    const double u = std::clamp((-0.087 - c) / 0.413, 0.0, 1.0);
    return 14.0 + 12.0 * u * (2.0 - u);
}

std::unique_ptr<Model> makePntReceiver(const Card& card, std::uint16_t count) {
    (void)count;
    return std::make_unique<PntReceiver>(card);
}

} // namespace fsim::ms::pnt
