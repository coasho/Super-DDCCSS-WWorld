#include "simulation/mission_systems/sar/SarRadar.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/rf/Ntia.h"
#include "simulation/mission_systems/rf/Rain.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace fsim::ms::sar {

namespace {

constexpr double kPi = geom::kPi;
constexpr double kDeg = kPi / 180.0;
constexpr double kLight = 299792458.0;
constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
constexpr double kEarthA = 6378137.0;
constexpr double kEarthE2 = 0.00669437999014;

/// Two-way ITU-R P.676 atmospheric O2 + H2O gaseous attenuation along a slant path via 4-point Gauss-Legendre quadrature.
double twoWayGasAttenuationDb(double frequencyHz, double slantRangeM, double h1M, double h2M) noexcept {
    if (!(frequencyHz > 0.0) || !(slantRangeM > 0.0)) return 0.0;
    return 2.0 * ntia::p676SlantIntegralDb(frequencyHz * 1e-9, slantRangeM * 1e-3, h1M * 1e-3, h2M * 1e-3);
}

/// Exact 4/3-Earth convex-parabola fraction of a slant path lying below `rainHeightM`
/// (ITU-R P.618 / P.838-3; Doviak & Zrnic Eq. 2.28), matching `rf/Path.cpp`.
double curvedRayRainFraction(double h1M, double h2M, double groundDistM, double rainHeightM) noexcept {
    const double lowH = std::min(h1M, h2M);
    const double highH = std::max(h1M, h2M);
    if (!(groundDistM > 1.0)) {
        if (highH <= rainHeightM) return 1.0;
        if (lowH < rainHeightM) return std::clamp((rainHeightM - lowH) / std::max(highH - lowH, 1e-9), 0.0, 1.0);
        return 0.0;
    }
    constexpr double kEffEarthR = (4.0 / 3.0) * 6371000.0;
    const double A = 1.0 / (2.0 * kEffEarthR);
    const double B = (highH - lowH) / groundDistM - A * groundDistM;
    const double C = lowH - rainHeightM;
    const double disc = B * B - 4.0 * A * C;
    if (!(disc > 0.0)) return 0.0;
    const double sqrtD = std::sqrt(disc);
    double s1 = 0.0, s2 = 0.0;
    if (B == 0.0) {
        s1 = -0.5 * sqrtD / A;
        s2 = 0.5 * sqrtD / A;
    } else {
        const double q = -0.5 * (B + std::copysign(sqrtD, B));
        const double r1 = q / A;
        const double r2 = (q != 0.0) ? (C / q) : 0.0;
        s1 = std::min(r1, r2);
        s2 = std::max(r1, r2);
    }
    const double loS = std::clamp(s1, 0.0, groundDistM);
    const double hiS = std::clamp(s2, 0.0, groundDistM);
    return std::clamp((hiS - loS) / groundDistM, 0.0, 1.0);
}

void geodeticToEcef(double latRad, double lonRad, double heightM, double out[3]) noexcept {
    const double sl = std::sin(latRad), cl = std::cos(latRad);
    const double so = std::sin(lonRad), co = std::cos(lonRad);
    const double n = kEarthA / std::sqrt(1.0 - kEarthE2 * sl * sl);
    out[0] = (n + heightM) * cl * co;
    out[1] = (n + heightM) * cl * so;
    out[2] = (n * (1.0 - kEarthE2) + heightM) * sl;
}

void ecefToGeodetic(const double p[3], double& latRad, double& lonRad, double& heightM) noexcept {
    const double horiz = std::hypot(p[0], p[1]);
    double lat = std::atan2(p[2], horiz * (1.0 - kEarthE2));
    double n = kEarthA;
    for (int k = 0; k < 5; ++k) {
        const double sl = std::sin(lat);
        n = kEarthA / std::sqrt(1.0 - kEarthE2 * sl * sl);
        lat = std::atan2(p[2] + kEarthE2 * n * sl, horiz);
    }
    latRad = lat;
    lonRad = std::atan2(p[1], p[0]);
    const double sl = std::sin(lat), cl = std::cos(lat);
    n = kEarthA / std::sqrt(1.0 - kEarthE2 * sl * sl);
    heightM = horiz * cl + (p[2] + kEarthE2 * n * sl) * sl - n;
}

class SarRadar final : public Model {
public:
    explicit SarRadar(const Card& card) {
        // Generic X-band SAR fallback when a synthetic card omits parameters;
        // maintained sar cards declare their own parameters in assets/payloads/*.json.
        frequencyHz_ = card.value("frequency_hz", 9.6e9);
        bandwidthHz_ = card.value("bandwidth_hz", 300.0e6);
        avgPowerW_ = card.value("power_w", 1200.0);
        peakPowerW_ = card.value("peak_power_w", 12000.0);
        antennaGainDbi_ = card.value("peak_gain_dbi", 36.0);
        noiseFigureDb_ = card.value("noise_figure_db", 4.0);
        systemLossDb_ = card.value("system_loss_db", 5.0);
        finestResM_ = card.value("finest_resolution_m", 0.3);
        minRangeM_ = card.value("range_min_m", 15000.0);
        maxRangeM_ = card.value("range_max_m", 200000.0);
    }

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Image) return Reason::InvalidParameter;
        if (!std::isfinite(task.latitudeRad) || !std::isfinite(task.longitudeRad) ||
            std::fabs(task.latitudeRad) > 0.5 * kPi || std::fabs(task.longitudeRad) > kPi) {
            return Reason::InvalidParameter;
        }
        const double res = std::isfinite(task.resolutionM) ? task.resolutionM : 1.0;
        if (!(res >= finestResM_ - 1e-9) || res > 50.0) return Reason::InvalidParameter;
        if (std::isfinite(task.durationS) && !(task.durationS > 0.0)) return Reason::InvalidParameter;

        collecting_ = true;
        geometryChecked_ = false;
        finished_ = Reason::None;
        startS_ = now;
        lastS_ = now;
        targetLatRad_ = task.latitudeRad;
        targetLonRad_ = task.longitudeRad;
        resolutionM_ = res;
        effResM_ = res;
        requiredIntS_ = 1.0;
        accumIntS_ = 0.0;
        accumNeszLinDt_ = 0.0;
        accumJamDegLinDt_ = 0.0;
        accumNoiseTimeS_ = 0.0;
        lastNeszDb_ = std::numeric_limits<double>::quiet_NaN();
        lastJamDegDb_ = 0.0;
        return Reason::None;
    }

    void stop(double) override {
        collecting_ = false;
        geometryChecked_ = false;
        finished_ = Reason::None;
        accumNeszLinDt_ = 0.0;
        accumJamDegLinDt_ = 0.0;
        accumNoiseTimeS_ = 0.0;
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (!collecting_ || !(requiredIntS_ > 0.0)) return std::numeric_limits<double>::quiet_NaN();
        return std::clamp(100.0 * accumIntS_ / requiredIntS_, 0.0, 100.0);
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng&) override {
        if (!collecting_) return;
        if (own.crashed || own.diverged) {
            collecting_ = false;
            geometryChecked_ = false;
            finished_ = Reason::PayloadFailed;
            return;
        }
        const double dt = std::max(0.0, now - lastS_);
        lastS_ = now;

        const double groundH = scene.surfaceHeightM(targetLatRad_, targetLonRad_);
        const double targetH = std::isfinite(groundH) ? groundH : 0.0;
        double targetEcef[3];
        geodeticToEcef(targetLatRad_, targetLonRad_, targetH, targetEcef);

        double los[3];
        const double slantRangeM = geom::lineOfSight(own, targetEcef, los);
        // Standard 4/3-Earth refracted radar horizon including both platform and elevated target heights.
        constexpr double kEffEarthR = (4.0 / 3.0) * 6371000.0;
        const double horizonM = std::sqrt(2.0 * kEffEarthR * std::max(0.0, own.altitudeMslM)) +
                                std::sqrt(2.0 * kEffEarthR * std::max(0.0, targetH));
        if (!(slantRangeM >= minRangeM_ && slantRangeM <= std::min(maxRangeM_, horizonM))) {
            collecting_ = false;
            finished_ = Reason::OutOfReach;
            return;
        }

        // Check intermediate terrain ridge shadowing along the 4/3-Earth refracted LOS ray
        // (refracted ray arches +f*(1-f)*D^2 / (8*R_e) above the straight ECEF chord).
        constexpr int kLosSamples = 16;
        for (int i = 1; i <= kLosSamples; ++i) {
            const double f = static_cast<double>(i) / static_cast<double>(kLosSamples + 1);
            const double pt[3] = {
                own.positionEcef[0] + f * (targetEcef[0] - own.positionEcef[0]),
                own.positionEcef[1] + f * (targetEcef[1] - own.positionEcef[1]),
                own.positionEcef[2] + f * (targetEcef[2] - own.positionEcef[2])};
            double sLat = 0.0, sLon = 0.0, sHChord = 0.0;
            ecefToGeodetic(pt, sLat, sLon, sHChord);
            const double sHRefract = sHChord + (f * (1.0 - f) * slantRangeM * slantRangeM) / (8.0 * 6371000.0);
            const double terrH = scene.surfaceHeightM(sLat, sLon);
            if (std::isfinite(terrH) && terrH > sHRefract + 5.0) {
                collecting_ = false;
                finished_ = Reason::OutOfReach;
                return;
            }
        }

        // Side-looking squint angle relative to aircraft velocity vector
        double velEcef[3];
        geom::velocityEcef(own, velEcef);
        const double speedMs = geom::norm3(velEcef);
        if (!(speedMs > 30.0)) {
            collecting_ = false;
            finished_ = Reason::OutOfReach;
            return;
        }
        double body[3];
        geom::toBody(own, los, body);
        geom::angles(body, beamAzRad_, beamElRad_);

        // Side-looking cross-track ground-track squint relative to actual 3-D velocity ground track
        // (Curlander & McDonough / Carrara): SAR Range-Doppler Jacobian vanishes along the velocity
        // ground track regardless of aircraft crosswind crab, bank angle, or pitch attitude.
        const double slOwn = std::sin(own.latitudeRad), clOwn = std::cos(own.latitudeRad);
        const double soOwn = std::sin(own.longitudeRad), coOwn = std::cos(own.longitudeRad);
        const double ownUp[3] = {clOwn * coOwn, clOwn * soOwn, slOwn};
        const double velUp = geom::dot3(velEcef, ownUp);
        const double velH[3] = {velEcef[0] - velUp * ownUp[0],
                                velEcef[1] - velUp * ownUp[1],
                                velEcef[2] - velUp * ownUp[2]};
        const double velHMag = geom::norm3(velH);
        const double losUp = geom::dot3(los, ownUp);
        const double losH[3] = {los[0] - losUp * ownUp[0],
                                los[1] - losUp * ownUp[1],
                                los[2] - losUp * ownUp[2]};
        const double losHMag = geom::norm3(losH);
        double crossTrackSin = 0.0;
        if (velHMag > 1.0 && losHMag > 1e-6) {
            const double cosTrack = std::clamp(geom::dot3(velH, losH) / (velHMag * losHMag), -1.0, 1.0);
            crossTrackSin = std::sqrt(std::max(0.0, 1.0 - cosTrack * cosTrack));
        } else {
            crossTrackSin = std::fabs(std::sin(beamAzRad_));
        }
        if (crossTrackSin < 0.20) {
            collecting_ = false;
            finished_ = Reason::OutOfReach;
            return;
        }
        const double squintRad = std::asin(std::clamp(crossTrackSin, 0.20, 1.0));

        const double lambda = kLight / frequencyHz_;
        requiredIntS_ = std::clamp(integrationTimeS(lambda, slantRangeM, speedMs, resolutionM_, squintRad), 0.2, 60.0);
        geometryChecked_ = true;

        // Exact 4/3-Earth spherical grazing / incidence angle at target (accounts for curvature drop at long range)
        const double rOwn = kEffEarthR + std::max(0.0, own.altitudeMslM);
        const double rTgt = kEffEarthR + std::max(0.0, targetH);
        const double rawSinGrazing = (rOwn * rOwn - slantRangeM * slantRangeM - rTgt * rTgt) /
                                     (2.0 * rTgt * std::max(slantRangeM, 1.0));
        const double sinGrazing = std::clamp(rawSinGrazing, 0.05, 0.995);
        const double incidenceRad = std::acos(sinGrazing);
        // Reject near-nadir incidence (< 10 deg) where SAR ground-range resolution c/(2*B*sin(theta_i)) collapses.
        if (incidenceRad < 10.0 * kDeg) {
            collecting_ = false;
            finished_ = Reason::OutOfReach;
            return;
        }
        // Physical chirp ground-range resolution floor (Curlander & McDonough 1991): delta_rg = c / (2 * B * sin(theta_i)).
        const double minGroundRangeResM = kLight / (2.0 * std::max(bandwidthHz_, 1.0e6) * std::sin(incidenceRad));
        effResM_ = std::max(resolutionM_, minGroundRangeResM);

        // Compute in-band RF noise jamming degradation against SAR receiver (exclude DRFM repeaters & crashed jammers),
        // coupling each jammer through the steered spotlight antenna's true mainlobe (+antennaGainDbi_, +/-3 deg 3 dB beam)
        // vs -8 dBi sidelobe floor (consistent with SarRadar::emission()).
        constexpr double kSarBeamHalfRad = 3.0 * kDeg;
        constexpr double kSarSidelobeDbi = -8.0;
        double totalJ0 = 0.0;
        for (const Emission& e : scene.emissions()) {
            if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                e.state->crashed || e.state->diverged ||
                e.deceptionMode != EaDeceptionModeV1::Noise) continue;
            const double overlap = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, frequencyHz_, bandwidthHz_);
            if (overlap <= 0.0) continue;
            double jLos[3];
            if (!(geom::lineOfSight(own, e.state->positionEcef, jLos) > 1.0)) continue;
            const double offRad = std::acos(std::clamp(geom::dot3(los, jLos), -1.0, 1.0));
            const double normOff = offRad / kSarBeamHalfRad;
            const double rxGain = std::max(kSarSidelobeDbi, antennaGainDbi_ - 3.0103 * normOff * normOff);
            const double txGain = e.gainTowardsDbi(own.positionEcef);
            const double lossDb = scene.pathLossDb(e.entity, frequencyHz_);
            totalJ0 += ea::receivedJammerDensityWHz(e.powerW, txGain, rxGain, lossDb, e.bandwidthHz, overlap);
        }
        const double n0 = kBoltzmannT0 * std::pow(10.0, noiseFigureDb_ / 10.0);
        const double stepJamDegDb = (totalJ0 > 0.0) ? (10.0 * std::log10(1.0 + totalJ0 / n0)) : 0.0;

        // Two-way ITU-R P.838-3 rain + ITU-R P.840-8/9 cloud liquid-water attenuation along the 4/3-Earth curved slant path
        double rainTwoWayDb = 0.0;
        double cloudTwoWayDb = 0.0;
        const auto& env = scene.environment();
        const double cloudBaseM = std::isfinite(env.cloudBaseM) ? std::max(0.0, env.cloudBaseM) : 2000.0;
        const double dhAbs = std::fabs(own.altitudeMslM - targetH);
        const double groundDistM = std::sqrt(std::max(slantRangeM * slantRangeM - dhAbs * dhAbs, 0.0));
        if (std::isfinite(env.precipitation) && env.precipitation > 0.0) {
            const double p = std::clamp(env.precipitation, 0.0, 1.0);
            const double rainRateMmH = 50.0 * std::pow(p, 1.6);
            const double rainHeightM = std::clamp(cloudBaseM + 1500.0, 1000.0, 8000.0);
            const double rainFrac = curvedRayRainFraction(own.altitudeMslM, targetH, groundDistM, rainHeightM);
            if (rainFrac > 0.0) {
                const double grazingRad = std::asin(sinGrazing);
                const double gammaDbKm =
                    rf::rainSpecificDbPerKm(frequencyHz_ * 1e-9, rainRateMmH, grazingRad, 0.25 * kPi);
                rainTwoWayDb = 2.0 * gammaDbKm * (slantRangeM * 1e-3 * rainFrac);
            }
        }
        if (std::isfinite(env.cloudCover) && env.cloudCover > 0.0) {
            const double c = std::clamp(env.cloudCover, 0.0, 1.0);
            const double thickM = 800.0 + 2200.0 * c;
            const double cloudTopM = cloudBaseM + thickM;
            const double lwcGm3 = 0.15 * c + 0.85 * c * c;
            const double cloudFrac = std::clamp(
                curvedRayRainFraction(own.altitudeMslM, targetH, groundDistM, cloudTopM) -
                    curvedRayRainFraction(own.altitudeMslM, targetH, groundDistM, cloudBaseM),
                0.0, 1.0);
            if (cloudFrac > 0.0) {
                const double tSl = std::isfinite(env.temperatureSeaLevelK) ? env.temperatureSeaLevelK : 288.15;
                const double tCloudK = std::clamp(tSl - 0.0065 * std::min(cloudBaseM + 0.5 * thickM, 11000.0), 243.15, 310.0);
                const double gammaCloudDbKm = rf::cloudSpecificDbPerKm(frequencyHz_ * 1e-9, lwcGm3, tCloudK);
                cloudTwoWayDb = 2.0 * gammaCloudDbKm * (slantRangeM * 1e-3 * cloudFrac);
            }
        }

        // Two-way ITU-R P.676 atmospheric O2/H2O gaseous absorption along the slant path
        const double gasTwoWayDb = twoWayGasAttenuationDb(frequencyHz_, slantRangeM, own.altitudeMslM, targetH);

        const double stepNeszDb = neszDb(slantRangeM, speedMs, incidenceRad, avgPowerW_, antennaGainDbi_,
                                         frequencyHz_, effResM_, noiseFigureDb_, systemLossDb_,
                                         stepJamDegDb + rainTwoWayDb + cloudTwoWayDb + gasTwoWayDb);
        // Integrate effective radiometric noise power across the entire coherent synthetic aperture dwell
        // so transient mid-dwell jamming or heavy rain honestly degrades final image NESZ.
        if (dt > 0.0 && std::isfinite(stepNeszDb)) {
            accumNeszLinDt_ += dt * std::pow(10.0, std::clamp(stepNeszDb, -120.0, 120.0) / 10.0);
            accumJamDegLinDt_ += dt * std::pow(10.0, std::clamp(stepJamDegDb, 0.0, 120.0) / 10.0);
            accumNoiseTimeS_ += dt;
        }
        if (accumNoiseTimeS_ > 0.0) {
            lastNeszDb_ = 10.0 * std::log10(std::max(accumNeszLinDt_ / accumNoiseTimeS_, 1e-30));
            lastJamDegDb_ = 10.0 * std::log10(std::max(accumJamDegLinDt_ / accumNoiseTimeS_, 1.0));
        } else {
            lastNeszDb_ = stepNeszDb;
            lastJamDegDb_ = stepJamDegDb;
        }
        accumIntS_ += dt;

        if (accumIntS_ + 1e-9 >= requiredIntS_) {
            Contact img;
            img.id = ++serial_;
            img.kind = ContactKind::Image;
            img.firstTimeS = startS_;
            img.timeS = now;
            img.azimuthRad = beamAzRad_;
            img.elevationRad = beamElRad_;
            img.bearingSigmaRad = 0.002;
            img.rangeM = slantRangeM;
            img.latitudeRad = targetLatRad_;
            img.longitudeRad = targetLonRad_;
            img.heightM = targetH;
            img.strengthDb = lastNeszDb_;
            img.sizeM = effResM_;
            images_.push_back(img);
            if (images_.size() > 32) images_.erase(images_.begin());
            collecting_ = false;
            finished_ = Reason::GoalReached;
        }
    }

    void idle(double now) override { stop(now); }

    void contacts(std::vector<Contact>& out) const override {
        for (const Contact& c : images_) out.push_back(c);
    }

    bool emission(Emission& out) const override {
        if (!collecting_ || !geometryChecked_) return false;
        out.mode = EmitterMode::Search;
        out.frequencyHz = frequencyHz_;
        out.bandwidthHz = bandwidthHz_;
        out.powerW = avgPowerW_;
        out.peakPowerW = peakPowerW_;
        out.peakGainDbi = antennaGainDbi_;
        out.sidelobeDbi = -8.0;
        out.azimuthCentreRad = beamAzRad_;
        out.azimuthHalfWidthRad = 3.0 * kDeg;
        out.elevationCentreRad = beamElRad_;
        out.elevationHalfWidthRad = 3.0 * kDeg;
        out.allRound = false;
        return true;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"collecting", collecting_ ? 1.0 : 0.0, ""});
        out.push_back({"images", static_cast<double>(images_.size()), ""});
        out.push_back({"nesz", lastNeszDb_, "dB"});
        out.push_back({"resolution", effResM_, "m"});
        out.push_back({"integration_time", requiredIntS_, "s"});
        out.push_back({"jam_degradation", lastJamDegDb_, "dB"});
        out.push_back({"frequency", frequencyHz_, "Hz"});
    }

private:
    double frequencyHz_ = 9.6e9;
    double bandwidthHz_ = 300.0e6;
    double avgPowerW_ = 1200.0;
    double peakPowerW_ = 12000.0;
    double antennaGainDbi_ = 36.0;
    double noiseFigureDb_ = 4.0;
    double systemLossDb_ = 5.0;
    double finestResM_ = 0.3;
    double minRangeM_ = 15000.0;
    double maxRangeM_ = 200000.0;

    bool collecting_ = false;
    bool geometryChecked_ = false;
    Reason finished_ = Reason::None;
    double startS_ = 0.0;
    double lastS_ = 0.0;
    double targetLatRad_ = 0.0;
    double targetLonRad_ = 0.0;
    double resolutionM_ = 1.0;
    double effResM_ = 1.0;
    double requiredIntS_ = 1.0;
    double accumIntS_ = 0.0;
    double accumNeszLinDt_ = 0.0;
    double accumJamDegLinDt_ = 0.0;
    double accumNoiseTimeS_ = 0.0;
    double beamAzRad_ = 0.0;
    double beamElRad_ = 0.0;
    double lastNeszDb_ = std::numeric_limits<double>::quiet_NaN();
    double lastJamDegDb_ = 0.0;
    std::vector<Contact> images_;
    std::uint64_t serial_ = 0;
};

} // namespace

double integrationTimeS(double wavelengthM, double slantRangeM, double speedMs,
                        double azimuthResolutionM, double squintRad) noexcept {
    const double s = std::fabs(std::sin(squintRad));
    if (!(wavelengthM > 0.0) || !(slantRangeM > 0.0) || !(speedMs > 0.0) || !(azimuthResolutionM > 0.0) || !(s > 1e-6)) {
        return std::numeric_limits<double>::infinity();
    }
    return (wavelengthM * slantRangeM) / (2.0 * speedMs * azimuthResolutionM * s);
}

double neszDb(double slantRangeM, double speedMs, double incidenceRad,
              double avgPowerW, double antennaGainDbi, double frequencyHz,
              double rangeResolutionM, double noiseFigureDb, double systemLossDb,
              double extraJamDegradationDb) noexcept {
    if (!(slantRangeM > 0.0) || !(speedMs > 0.0) || !(avgPowerW > 0.0) || !(frequencyHz > 0.0) || !(rangeResolutionM > 0.0)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double lambda = kLight / frequencyHz;
    const double gLin = std::pow(10.0, antennaGainDbi / 10.0);
    const double nfLin = std::pow(10.0, noiseFigureDb / 10.0);
    const double lossLin = std::pow(10.0, systemLossDb / 10.0);
    const double sinInc = std::clamp(std::sin(incidenceRad), 0.05, 1.0);
    const double num = 4.0 * std::pow(4.0 * kPi, 3) * std::pow(slantRangeM, 3) * kBoltzmannT0 * nfLin * lossLin * speedMs * sinInc;
    const double den = avgPowerW * gLin * gLin * std::pow(lambda, 3) * rangeResolutionM;
    return 10.0 * std::log10(std::max(num / den, 1e-30)) + std::max(0.0, extraJamDegradationDb);
}

std::unique_ptr<Model> makeSarRadar(const Card& card, std::uint16_t count) {
    (void)count;
    return std::make_unique<SarRadar>(card);
}

} // namespace fsim::ms::sar
