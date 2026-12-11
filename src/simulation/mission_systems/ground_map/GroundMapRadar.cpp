#include "simulation/mission_systems/ground_map/GroundMapRadar.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "simulation/mission_systems/rf/Ntia.h"
#include "simulation/mission_systems/rf/Rain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace fsim::ms::ground_map {

namespace {

constexpr double kPi = geom::kPi;
constexpr double kDeg = kPi / 180.0;
constexpr double kLight = 299792458.0;
constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
constexpr double kEffEarthRadiusM = (4.0 / 3.0) * 6371000.0; // Standard 4/3-Earth RF refractivity (Doviak & Zrnic / Barton)

/// Two-way ITU-R P.676 atmospheric O2 + H2O gaseous attenuation along a slant path via 4-point Gauss-Legendre quadrature.
double twoWayGasAttenuationDb(double frequencyHz, double slantRangeM, double h1M, double h2M) noexcept {
    if (!(frequencyHz > 0.0) || !(slantRangeM > 0.0)) return 0.0;
    return 2.0 * ntia::p676SlantIntegralDb(frequencyHz * 1e-9, slantRangeM * 1e-3, h1M * 1e-3, h2M * 1e-3);
}

void ecefToGeodetic(const double p[3], double& latRad, double& lonRad, double& heightM) noexcept {
    constexpr double a = 6378137.0;
    constexpr double e2 = 0.00669437999014;
    const double horiz = std::hypot(p[0], p[1]);
    double lat = std::atan2(p[2], horiz * (1.0 - e2));
    double n = a;
    for (int k = 0; k < 5; ++k) {
        const double sl = std::sin(lat);
        n = a / std::sqrt(1.0 - e2 * sl * sl);
        lat = std::atan2(p[2] + e2 * n * sl, horiz);
    }
    latRad = lat;
    lonRad = std::atan2(p[1], p[0]);
    const double sl = std::sin(lat), cl = std::cos(lat);
    n = a / std::sqrt(1.0 - e2 * sl * sl);
    heightM = horiz * cl + (p[2] + e2 * n * sl) * sl - n;
}

class GroundMapRadar final : public Model {
public:
    explicit GroundMapRadar(const Card& card) {
        frequencyHz_ = card.value("frequency_hz", 9.4e9);
        powerW_ = card.value("power_w", 600.0);
        peakPowerW_ = card.value("peak_power_w", 25000.0);
        peakGainDbi_ = card.value("peak_gain_dbi", 33.0);
        azLimitRad_ = card.value("azimuth_limit_deg", 45.0) * kDeg;
        beamwidthRad_ = card.value("beamwidth_deg", 2.5) * kDeg;
        rangeResM_ = card.value("range_resolution_m", 30.0);
        noiseFigureDb_ = card.value("noise_figure_db", 5.0);
        systemLossDb_ = card.value("system_loss_db", 6.0);
        dwellS_ = card.value("dwell_s", 0.02);
        maxRangeM_ = card.value("range_max_m", 120000.0);
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        if (own.crashed || own.diverged) {
            active_ = false;
            contacts_.clear();
            shadowedCells_ = 0;
            lastJamDegDb_ = 0.0;
            return;
        }
        active_ = true;
        if (now - lastScanS_ < 1.0 && !contacts_.empty()) return;
        lastScanS_ = now;
        contacts_.clear();
        minClearanceM_ = std::numeric_limits<double>::infinity();
        maxTerrainH_ = -std::numeric_limits<double>::infinity();
        shadowedCells_ = 0;
        lastJamDegDb_ = 0.0;

        // Roll/pitch-stabilized local horizontal basis at ownship so both azimuth terrain scans and
        // directional jammer strobe coupling stay level in Earth tangent plane during banked turns/climbs.
        const double slOwn = std::sin(own.latitudeRad), clOwn = std::cos(own.latitudeRad);
        const double soOwn = std::sin(own.longitudeRad), coOwn = std::cos(own.longitudeRad);
        const double ownUp[3] = {clOwn * coOwn, clOwn * soOwn, slOwn};
        const double bodyFwd[3] = {1.0, 0.0, 0.0};
        double fwdEcef[3];
        geom::toEcef(own, bodyFwd, fwdEcef);
        const double fwdUpDot = fwdEcef[0] * ownUp[0] + fwdEcef[1] * ownUp[1] + fwdEcef[2] * ownUp[2];
        double fwdHoriz[3] = {
            fwdEcef[0] - fwdUpDot * ownUp[0],
            fwdEcef[1] - fwdUpDot * ownUp[1],
            fwdEcef[2] - fwdUpDot * ownUp[2]};
        const double fwdLen = std::sqrt(fwdHoriz[0] * fwdHoriz[0] + fwdHoriz[1] * fwdHoriz[1] + fwdHoriz[2] * fwdHoriz[2]);
        if (fwdLen > 1e-6) {
            fwdHoriz[0] /= fwdLen; fwdHoriz[1] /= fwdLen; fwdHoriz[2] /= fwdLen;
        } else {
            // Near-vertical pitch fallback: local geodetic North
            fwdHoriz[0] = -slOwn * coOwn; fwdHoriz[1] = -slOwn * soOwn; fwdHoriz[2] = clOwn;
        }
        // Right-hand horizontal unit vector: fwdHoriz x ownUp
        const double rightHoriz[3] = {
            fwdHoriz[1] * ownUp[2] - fwdHoriz[2] * ownUp[1],
            fwdHoriz[2] * ownUp[0] - fwdHoriz[0] * ownUp[2],
            fwdHoriz[0] * ownUp[1] - fwdHoriz[1] * ownUp[0]};

        // Precompute incident in-band RF noise jammer PSD in stabilized horizontal frame once per scan
        // so each azimuth ray receives true directional mainlobe strobe vs -6 dBi sidelobe coupling.
        const double rxBwHz = std::max(1.0e6, 0.5 * kLight / std::max(rangeResM_, 1.0));
        const double n0 = kBoltzmannT0 * std::pow(10.0, noiseFigureDb_ / 10.0);
        struct JammerSource {
            double azRad = 0.0;
            double elRad = 0.0;
            double basePsdWHz = 0.0;
        };
        std::array<JammerSource, 64> jammers{};
        std::size_t jammerCount = 0;
        for (const Emission& e : scene.emissions()) {
            if (jammerCount >= jammers.size()) break;
            if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                e.state->crashed || e.state->diverged ||
                e.deceptionMode != EaDeceptionModeV1::Noise) continue;
            const double overlap = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, frequencyHz_, rxBwHz);
            if (!(overlap > 0.0)) continue;
            double los[3];
            const double r = geom::lineOfSight(own, e.state->positionEcef, los);
            if (!(r > 1.0)) continue;
            const double jFwd = los[0] * fwdHoriz[0] + los[1] * fwdHoriz[1] + los[2] * fwdHoriz[2];
            const double jRight = los[0] * rightHoriz[0] + los[1] * rightHoriz[1] + los[2] * rightHoriz[2];
            const double jUp = los[0] * ownUp[0] + los[1] * ownUp[1] + los[2] * ownUp[2];
            const double jAzHoriz = std::atan2(jRight, jFwd);
            const double jElHoriz = std::atan2(jUp, std::hypot(jFwd, jRight));
            const double txGainDbi = e.gainTowardsDbi(own.positionEcef);
            const double lossDb = scene.pathLossDb(e.entity, frequencyHz_);
            const double basePsd = ea::receivedJammerDensityWHz(e.powerW, txGainDbi, 0.0, lossDb, e.bandwidthHz, overlap);
            if (!(basePsd > 0.0)) continue;
            jammers[jammerCount++] = {jAzHoriz, jElHoriz, basePsd};
        }

        // Constant-gamma land/sea surface backscatter model (Nathanson 1999; Long 2001; wind-coupled sea state)
        const auto& env = scene.environment();
        const double lambda = kLight / std::max(frequencyHz_, 1.0);
        const double freqDb = 5.0 * std::log10(std::max(frequencyHz_, 1.0) / 10.0e9);
        const double gammaLand = std::pow(10.0, (radar::Radar::kGammaLandDb + freqDb) / 10.0);
        const double gammaSea = std::pow(10.0, (radar::Radar::seaGammaDb(env.windSpeedMs, env.windGustMs) + freqDb) / 10.0);

        const double gLin = std::pow(10.0, peakGainDbi_ / 10.0);
        const double lossSysLin = std::pow(10.0, systemLossDb_ / 10.0);
        const double snrMinLin = 10.0;                 // 10 dB real-beam mapping display detection threshold

        const double belowH = scene.surfaceHeightM(own.latitudeRad, own.longitudeRad);
        const double aglM = std::max(30.0, std::isfinite(belowH) ? (own.altitudeMslM - belowH) : own.altitudeAglM);
        const double hHorizonOwnM = std::max(30.0, std::max(own.altitudeMslM, aglM));
        // Scan bound spans ownship MSL horizon plus elevated mountain visibility (~3000 m peaks);
        // per-bin ridge occlusion and exact 4/3-Earth horizon culling below drop any truly occluded patch.
        const double horizonM = std::sqrt(2.0 * kEffEarthRadiusM * hHorizonOwnM) +
                                std::sqrt(2.0 * kEffEarthRadiusM * 3000.0);
        const double rMax = std::min(maxRangeM_, std::max(5000.0, horizonM));
        const double rMin = std::clamp(1.2 * aglM, 2500.0, 12000.0);
        if (!(rMax > rMin)) return;

        // Scan 7 azimuth rays across [-azLimitRad_, +azLimitRad_] and 7 range bins per ray with ridge LOS shadowing.
        constexpr int kAzRays = 7;
        constexpr int kRangeBins = 7;
        const double ratio = std::pow(rMax / rMin, 1.0 / static_cast<double>(kRangeBins - 1));
        const double azStep = (kAzRays > 1) ? (2.0 * azLimitRad_ / static_cast<double>(kAzRays - 1)) : 0.0;
        const double effBw = std::max(beamwidthRad_, 0.35 * azStep);

        const double precip = (std::isfinite(env.precipitation) && env.precipitation > 0.0)
                                  ? std::clamp(env.precipitation, 0.0, 1.0)
                                  : 0.0;
        const double rainRateMmH = (precip > 0.0) ? (50.0 * std::pow(precip, 1.6)) : 0.0;
        const double cloudBaseM = std::isfinite(env.cloudBaseM) ? std::max(0.0, env.cloudBaseM) : 2000.0;
        const double rainHeightM = std::clamp(cloudBaseM + 1500.0, 1000.0, 8000.0);
        const double cloudCover01 = (std::isfinite(env.cloudCover) && env.cloudCover > 0.0)
                                        ? std::clamp(env.cloudCover, 0.0, 1.0)
                                        : 0.0;
        const double cloudThickM = 800.0 + 2200.0 * cloudCover01;
        const double cloudTopM = cloudBaseM + cloudThickM;
        const double cloudGammaDbKm = (cloudCover01 > 0.0)
                                          ? rf::cloudSpecificDbPerKm(
                                                frequencyHz_ * 1e-9,
                                                0.15 * cloudCover01 + 0.85 * cloudCover01 * cloudCover01,
                                                std::clamp((std::isfinite(env.temperatureSeaLevelK) ? env.temperatureSeaLevelK : 288.15) -
                                                               0.0065 * std::min(cloudBaseM + 0.5 * cloudThickM, 11000.0),
                                                           243.15, 310.0))
                                          : 0.0;

        double peakRayJ0 = 0.0;
        for (int ia = 0; ia < kAzRays; ++ia) {
            const double az = -azLimitRad_ + static_cast<double>(ia) * azStep;
            const double ca = std::cos(az), sa = std::sin(az);
            const double rayEcef[3] = {
                ca * fwdHoriz[0] + sa * rightHoriz[0],
                ca * fwdHoriz[1] + sa * rightHoriz[1],
                ca * fwdHoriz[2] + sa * rightHoriz[2]};

            // Per-azimuth-ray directional strobe jamming density (cosecant-squared elevation fan [-55,+20] deg,
            // Gaussian azimuth beamwidth floored at -6 dBi sidelobes).
            double rayJ0 = 0.0;
            for (std::size_t ji = 0; ji < jammerCount; ++ji) {
                const auto& jm = jammers[ji];
                double rxGainDbi = -6.0;
                if (jm.elRad >= -55.0 * kDeg && jm.elRad <= 20.0 * kDeg) {
                    const double dAz = std::remainder(jm.azRad - az, 2.0 * kPi);
                    const double mainGainDbi = peakGainDbi_ - 12.0 * (dAz / effBw) * (dAz / effBw);
                    rxGainDbi = std::max(-6.0, mainGainDbi);
                }
                rayJ0 += jm.basePsdWHz * std::pow(10.0, rxGainDbi / 10.0);
            }
            peakRayJ0 = std::max(peakRayJ0, rayJ0);
            const double effNoiseEnergyJ = n0 + rayJ0; // J (= W/Hz), matched against coherent dwell energy P_r * T_dwell

            // Track highest terrain grazing elevation seen so far along this azimuth ray for true ridge shadowing.
            double maxElevRad = -0.5 * kPi;
            double prevTerrH = std::isfinite(belowH) ? belowH : 0.0;
            for (int ir = 0; ir < kRangeBins; ++ir) {
                const double rGround = rMin * std::pow(ratio, static_cast<double>(ir));
                if (rGround > rMax) break;
                const double pt[3] = {
                    own.positionEcef[0] + rGround * rayEcef[0],
                    own.positionEcef[1] + rGround * rayEcef[1],
                    own.positionEcef[2] + rGround * rayEcef[2]};
                double lat = 0.0, lon = 0.0, hProj = 0.0;
                ecefToGeodetic(pt, lat, lon, hProj);
                const double rawGroundH = scene.surfaceHeightM(lat, lon);
                const bool isSea = std::isfinite(rawGroundH) && rawGroundH <= 0.0;
                const double terrH = std::isfinite(rawGroundH) ? rawGroundH : 0.0;

                // 4/3-Earth curvature drop along ray: delta_h_curv = r^2 / (2 * R_eff)
                const double curvDropM = (rGround * rGround) / (2.0 * kEffEarthRadiusM);
                const double dh = (terrH - curvDropM) - own.altitudeMslM;
                const double slantRangeM = std::hypot(rGround, dh);
                const double rayElevRad = std::atan2(dh, rGround);

                // Ridge occlusion: terrain falling below a closer ridge's sightline lies in radar shadow
                if (rayElevRad < maxElevRad - 1e-4) {
                    ++shadowedCells_;
                    prevTerrH = terrH;
                    continue;
                }
                maxElevRad = rayElevRad;

                const double clearance = own.altitudeMslM - terrH;
                minClearanceM_ = std::min(minClearanceM_, clearance);
                maxTerrainH_ = std::max(maxTerrainH_, terrH);

                // Exact 4/3-Earth horizon check & surface grazing angle psi:
                // First, cull any patch beyond the combined curved sea-level radio horizon.
                // Second, for flat/descending surfaces at or below ownship altitude, cull patches
                // past the local tangent horizon (own.altitudeMslM - terrH - curvDropM <= 0).
                // Rising mountain/island slopes above closer terrain remain illuminated on their front face.
                const double maxCombinedHorizonM =
                    std::sqrt(2.0 * kEffEarthRadiusM * std::max(0.0, own.altitudeMslM)) +
                    std::sqrt(2.0 * kEffEarthRadiusM * std::max(0.0, terrH));
                if (rGround > maxCombinedHorizonM) {
                    ++shadowedCells_;
                    prevTerrH = terrH;
                    continue;
                }
                const double rawGrazingNum = own.altitudeMslM - terrH - curvDropM;
                const bool risingFace = (terrH > own.altitudeMslM) || (terrH > prevTerrH + 5.0);
                prevTerrH = terrH;
                if (!risingFace && rawGrazingNum <= 0.0) {
                    ++shadowedCells_;
                    continue;
                }
                const double sinPsi = (risingFace && rawGrazingNum <= 0.0)
                                          ? 0.25 // Elevated mountain/island front face illuminated across horizon
                                          : std::clamp(rawGrazingNum / std::max(slantRangeM, 1.0), 0.005, 0.995);
                const double cosPsi = std::sqrt(std::max(1e-4, 1.0 - sinPsi * sinPsi));
                const double gamma = isSea ? gammaSea : gammaLand;
                const double sigma0 = gamma * sinPsi;

                // Two-way ITU-R P.676 gas + ITU-R P.838-3 rain + ITU-R P.840-8/9 cloud attenuation along slant path
                double twoWayRainDb = 0.0;
                double twoWayCloudDb = 0.0;
                const double hLow = std::min(own.altitudeMslM, terrH);
                const double hHigh = std::max(own.altitudeMslM, terrH);
                if (rainRateMmH > 0.0) {
                    double rainFrac = 0.0;
                    if (hHigh <= rainHeightM) {
                        rainFrac = 1.0;
                    } else if (hLow < rainHeightM) {
                        rainFrac = std::clamp((rainHeightM - hLow) / std::max(hHigh - hLow, 1.0), 0.0, 1.0);
                    }
                    if (rainFrac > 0.0) {
                        const double gammaDbKm =
                            rf::rainSpecificDbPerKm(frequencyHz_ * 1e-9, rainRateMmH, std::fabs(rayElevRad), 0.25 * kPi);
                        twoWayRainDb = 2.0 * gammaDbKm * (slantRangeM * 1e-3 * rainFrac);
                    }
                }
                if (cloudGammaDbKm > 0.0) {
                    const double loC = std::max(hLow, cloudBaseM);
                    const double hiC = std::min(hHigh, cloudTopM);
                    double cloudFrac = 0.0;
                    if (hHigh - hLow <= 1.0) {
                        cloudFrac = (hLow >= cloudBaseM && hLow <= cloudTopM) ? 1.0 : 0.0;
                    } else if (hiC > loC) {
                        cloudFrac = std::clamp((hiC - loC) / (hHigh - hLow), 0.0, 1.0);
                    }
                    if (cloudFrac > 0.0) {
                        twoWayCloudDb = 2.0 * cloudGammaDbKm * (slantRangeM * 1e-3 * cloudFrac);
                    }
                }
                const double twoWayGasDb = twoWayGasAttenuationDb(frequencyHz_, slantRangeM, own.altitudeMslM, terrH);
                const double atmLossLin = std::pow(10.0, (twoWayRainDb + twoWayCloudDb + twoWayGasDb) / 10.0);

                // Monostatic area-clutter radar equation (Skolnik / Barton):
                // A_cell = R * theta_az * dR / cos(psi); sigma_cell = sigma0 * A_cell
                const double cellAreaM2 = slantRangeM * beamwidthRad_ * rangeResM_ / cosPsi;
                const double sigmaCellM2 = sigma0 * cellAreaM2;
                const double prW = (powerW_ * gLin * gLin * lambda * lambda * sigmaCellM2) /
                                   (std::pow(4.0 * kPi, 3) * std::pow(slantRangeM, 4) * lossSysLin * atmLossLin);
                const double snrLin = (prW * dwellS_) / std::max(effNoiseEnergyJ, 1e-35);
                if (snrLin < snrMinLin) continue;

                // SNR-scaled real-beam range and bearing measurement uncertainty
                const double root = std::sqrt(2.0 * snrLin);
                const double sigmaAz = std::hypot(beamwidthRad_ / (1.6 * root), 0.15 * beamwidthRad_);
                const double sigmaR = std::hypot(rangeResM_ / root, 0.25 * rangeResM_);
                const double measAz = az + sigmaAz * rng.normal();
                const double measEl = std::clamp(rayElevRad + sigmaAz * rng.normal(), -0.49 * kPi, 0.49 * kPi);
                const double measR = std::max(100.0, slantRangeM + sigmaR * rng.normal());
                const double sigma0Db = 10.0 * std::log10(std::max(sigma0, 1e-12)) + 0.8 * rng.normal();

                // Back-project noisy real-beam (measAz, measEl, measR) from the stabilized horizontal frame
                // into ECEF -> geodetic coordinates (with inverse 4/3-Earth refraction correction) so Agent
                // terrain contacts carry honest SNR-scaled measurement uncertainty instead of raw ground truth.
                const double cma = std::cos(measAz), sma = std::sin(measAz);
                const double cme = std::cos(measEl), sme = std::sin(measEl);
                const double measDirEcef[3] = {
                    cme * (cma * fwdHoriz[0] + sma * rightHoriz[0]) + sme * ownUp[0],
                    cme * (cma * fwdHoriz[1] + sma * rightHoriz[1]) + sme * ownUp[1],
                    cme * (cma * fwdHoriz[2] + sma * rightHoriz[2]) + sme * ownUp[2]};
                const double measEcef[3] = {
                    own.positionEcef[0] + measR * measDirEcef[0],
                    own.positionEcef[1] + measR * measDirEcef[1],
                    own.positionEcef[2] + measR * measDirEcef[2]};
                double estLat = lat, estLon = lon, estHRaw = terrH;
                ecefToGeodetic(measEcef, estLat, estLon, estHRaw);
                const double rHorizMeas = measR * cme;
                const double estH = estHRaw - (rHorizMeas * rHorizMeas) / (8.0 * 6371000.0);

                Contact c;
                c.id = ++serial_;
                c.kind = ContactKind::Terrain;
                c.warning = (clearance < 300.0); // Terrain avoidance caution
                c.firstTimeS = now;
                c.timeS = now;
                c.azimuthRad = measAz;
                c.elevationRad = measEl;
                c.bearingSigmaRad = sigmaAz;
                c.rangeM = measR;
                c.latitudeRad = estLat;
                c.longitudeRad = estLon;
                c.heightM = estH;
                c.strengthDb = sigma0Db;
                c.sizeM = std::max(rangeResM_, slantRangeM * beamwidthRad_);
                contacts_.push_back(c);
            }
        }
        lastJamDegDb_ = (peakRayJ0 > 0.0) ? (10.0 * std::log10(1.0 + peakRayJ0 / n0)) : 0.0;
    }

    void idle(double) override {
        active_ = false;
        contacts_.clear();
        shadowedCells_ = 0;
        lastJamDegDb_ = 0.0;
    }

    void contacts(std::vector<Contact>& out) const override {
        for (const Contact& c : contacts_) out.push_back(c);
    }

    bool emission(Emission& out) const override {
        if (!active_) return false;
        out.mode = EmitterMode::Search;
        out.frequencyHz = frequencyHz_;
        out.bandwidthHz = std::max(1.0e6, 0.5 * kLight / std::max(rangeResM_, 1.0));
        out.powerW = powerW_;
        out.peakPowerW = peakPowerW_;
        out.peakGainDbi = peakGainDbi_;
        out.sidelobeDbi = -6.0;
        out.azimuthCentreRad = 0.0;
        out.azimuthHalfWidthRad = azLimitRad_;
        out.elevationCentreRad = -10.0 * kDeg;
        out.elevationHalfWidthRad = 15.0 * kDeg;
        out.allRound = false;
        return true;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"active", active_ ? 1.0 : 0.0, ""});
        out.push_back({"contacts", static_cast<double>(contacts_.size()), ""});
        out.push_back({"shadowed_cells", static_cast<double>(shadowedCells_), ""});
        out.push_back({"jam_degradation", lastJamDegDb_, "dB"});
        out.push_back({"min_clearance", std::isfinite(minClearanceM_) ? minClearanceM_ : std::numeric_limits<double>::quiet_NaN(), "m"});
        out.push_back({"max_terrain_h", std::isfinite(maxTerrainH_) ? maxTerrainH_ : std::numeric_limits<double>::quiet_NaN(), "m"});
        out.push_back({"frequency", frequencyHz_, "Hz"});
    }

private:
    double frequencyHz_ = 9.4e9;
    double powerW_ = 600.0;
    double peakPowerW_ = 25000.0;
    double peakGainDbi_ = 33.0;
    double azLimitRad_ = 45.0 * kDeg;
    double beamwidthRad_ = 2.5 * kDeg;
    double rangeResM_ = 30.0;
    double noiseFigureDb_ = 5.0;
    double systemLossDb_ = 6.0;
    double dwellS_ = 0.02;
    double maxRangeM_ = 120000.0;

    bool active_ = false;
    double lastScanS_ = -std::numeric_limits<double>::infinity();
    double minClearanceM_ = std::numeric_limits<double>::infinity();
    double maxTerrainH_ = -std::numeric_limits<double>::infinity();
    std::size_t shadowedCells_ = 0;
    double lastJamDegDb_ = 0.0;
    std::vector<Contact> contacts_;
    std::uint64_t serial_ = 0;
};

} // namespace

std::unique_ptr<Model> makeGroundMapRadar(const Card& card, std::uint16_t count) {
    (void)count;
    return std::make_unique<GroundMapRadar>(card);
}

} // namespace fsim::ms::ground_map
