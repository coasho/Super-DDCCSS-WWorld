#include "simulation/mission_systems/weather/WeatherRadar.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/rf/Ntia.h"
#include "simulation/mission_systems/rf/Rain.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace fsim::ms::weather {

namespace {

constexpr double kPi = geom::kPi;
constexpr double kDeg = kPi / 180.0;
constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;
constexpr double kEffEarthRadiusM = (4.0 / 3.0) * 6371000.0; // Doviak & Zrnic (1993) Eq. 2.28 standard 4/3 Earth refraction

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

/// Deterministic geographically anchored 2-D mesoscale convective/stratiform modulation field
/// around `baseRainRateMmH`, producing distinct storm cores (~18-30 km) and clearer gaps while
/// preserving global mean intensity and `EnvironmentState` compatibility.
double spatialConvectiveModulation(double latRad, double lonRad) noexcept {
    constexpr double kEarthR = 6371000.0;
    const double yKm = latRad * kEarthR * 1e-3;
    const double xKm = lonRad * kEarthR * std::max(0.2, std::cos(latRad)) * 1e-3;
    // Multi-scale smooth harmonic storm field (22 km convective cores + 55 km rainband envelope)
    const double c1 = std::sin(2.0 * kPi * (xKm / 26.0 + 0.17 * yKm / 26.0)) *
                      std::cos(2.0 * kPi * (yKm / 22.0 - 0.23 * xKm / 22.0));
    const double c2 = std::cos(2.0 * kPi * (xKm / 55.0 - yKm / 48.0) + 0.7);
    const double raw = 1.0 + 0.65 * c1 + 0.35 * c2; // spans ~[0.0, 2.0], geographic mean = 1.0
    // Emphasize convective storm cores (> 1.0) and lighter stratiform gaps without creating false rain when base == 0
    return std::clamp(0.25 + 0.95 * std::max(0.0, raw), 0.25, 2.15);
}

class WeatherRadar final : public Model {
public:
    explicit WeatherRadar(const Card& card) {
        frequencyHz_ = card.value("frequency_hz", 9.375e9);
        powerW_ = card.value("power_w", 120.0);
        peakPowerW_ = card.value("peak_power_w", 6000.0);
        peakGainDbi_ = card.value("peak_gain_dbi", 30.0);
        azLimitRad_ = card.value("azimuth_limit_deg", 60.0) * kDeg;
        elLimitRad_ = card.value("elevation_limit_deg", 15.0) * kDeg;
        beamwidthRad_ = card.value("beamwidth_deg", 3.5) * kDeg;
        maxRangeM_ = card.value("range_max_m", 320000.0);
        // Probert-Jones minimum detectable reflectivity at 10 km reference (basis: assumed airborne X-band)
        mdsDbzAt10Km_ = card.value("mds_dbz_10km", 5.0);
    }

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Search) return Reason::InvalidParameter;
        if (!std::isfinite(task.azimuthCentreRad) || !std::isfinite(task.elevationCentreRad)) {
            return Reason::InvalidParameter;
        }
        if (std::isfinite(task.azimuthHalfWidthRad) && !(task.azimuthHalfWidthRad > 0.0)) return Reason::InvalidParameter;
        if (std::isfinite(task.elevationHalfWidthRad) && !(task.elevationHalfWidthRad > 0.0)) return Reason::InvalidParameter;
        if (std::isfinite(task.rangeScaleM) && !(task.rangeScaleM > 0.0)) return Reason::InvalidParameter;
        if (std::isfinite(task.durationS) && !(task.durationS > 0.0)) return Reason::InvalidParameter;

        const double azC = std::remainder(task.azimuthCentreRad, 2.0 * kPi);
        const double elC = std::clamp(task.elevationCentreRad, -0.5 * kPi, 0.5 * kPi);
        if (std::fabs(azC) > azLimitRad_ + 1e-6 || std::fabs(elC) > elLimitRad_ + 1e-6) {
            return Reason::OutOfReach;
        }

        searching_ = true;
        finished_ = Reason::None;
        startS_ = now;
        lastS_ = now;
        durationS_ = std::isfinite(task.durationS) ? task.durationS : std::numeric_limits<double>::quiet_NaN();
        azCentreRad_ = azC;
        elCentreRad_ = elC;
        azHalfRad_ = std::isfinite(task.azimuthHalfWidthRad) ? std::min(task.azimuthHalfWidthRad, azLimitRad_) : azLimitRad_;
        elHalfRad_ = std::isfinite(task.elevationHalfWidthRad) ? std::min(task.elevationHalfWidthRad, elLimitRad_) : elLimitRad_;
        rangeScaleM_ = std::isfinite(task.rangeScaleM) ? std::min(task.rangeScaleM, maxRangeM_) : std::min(160000.0, maxRangeM_);
        return Reason::None;
    }

    void stop(double) override {
        searching_ = false;
        finished_ = Reason::None;
        contacts_.clear();
        lastJamDegDb_ = 0.0;
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (!searching_ || !std::isfinite(durationS_) || durationS_ <= 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return std::clamp(100.0 * (lastS_ - startS_) / durationS_, 0.0, 100.0);
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        if (!searching_) return;
        if (own.crashed || own.diverged) {
            stop(now);
            return;
        }
        lastS_ = now;
        if (std::isfinite(durationS_) && now - startS_ + 1e-9 >= durationS_) {
            searching_ = false;
            finished_ = Reason::GoalReached;
            return;
        }
        if (now - lastScanS_ < 1.0 && !contacts_.empty()) return;
        lastScanS_ = now;
        contacts_.clear();

        // Evaluate in-band X-band RF noise jamming against weather radar receiver
        constexpr double kWxBwHz = 2.0e6;
        const double n0 = kBoltzmannT0 * std::pow(10.0, 5.0 / 10.0);
        double totalJ0 = 0.0;
        for (const Emission& e : scene.emissions()) {
            if (e.mode != EmitterMode::Jammer || !e.state || e.state == &own ||
                e.state->crashed || e.state->diverged ||
                e.deceptionMode != EaDeceptionModeV1::Noise) continue;
            const double overlap = ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, frequencyHz_, kWxBwHz);
            if (!(overlap > 0.0)) continue;
            double jLos[3];
            const double jr = geom::lineOfSight(own, e.state->positionEcef, jLos);
            if (!(jr > 1.0)) continue;
            double jBody[3], jAz = 0.0, jEl = 0.0;
            geom::toBody(own, jLos, jBody);
            geom::angles(jBody, jAz, jEl);
            const double rxGainDbi = geom::within(jAz, jEl, azCentreRad_, azHalfRad_, elCentreRad_, elHalfRad_)
                                         ? (peakGainDbi_ - 8.0)
                                         : -6.0;
            const double txGainDbi = e.gainTowardsDbi(own.positionEcef);
            const double lossDb = scene.pathLossDb(e.entity, frequencyHz_);
            totalJ0 += ea::receivedJammerDensityWHz(e.powerW, txGainDbi, rxGainDbi, lossDb, e.bandwidthHz, overlap);
        }
        lastJamDegDb_ = (totalJ0 > 0.0) ? (10.0 * std::log10(1.0 + totalJ0 / n0)) : 0.0;

        const auto& env = scene.environment();
        const double precip = std::clamp(std::isfinite(env.precipitation) ? env.precipitation : 0.0, 0.0, 1.0);
        // Map normalized environment precipitation (0..1) to baseline rain rate (mm/h),
        // matching World.cpp, SarRadar.cpp, and GroundMapRadar.cpp (50 * precip^1.6).
        lastRainRateMmH_ = (precip > 0.0) ? (50.0 * std::pow(precip, 1.6)) : 0.0;
        lastMaxDbz_ = -std::numeric_limits<double>::infinity();
        lastAttenDb_ = 0.0;
        if (!(lastRainRateMmH_ > 0.05)) return;

        const double rainTopM = (std::isfinite(env.cloudBaseM) ? env.cloudBaseM : 2000.0) + 5500.0;
        // 0 C freezing level (ICAO ISA 6.5 K/km lapse anchored to live sea-level temperature) for
        // Doviak & Zrnic liquid-water (|K_w|^2 = 0.93) -> dry-ice (|K_i|^2 = 0.197, -6.74 dB) transition.
        const double seaTempK = (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 180.0 &&
                                 env.temperatureSeaLevelK < 340.0)
                                    ? env.temperatureSeaLevelK
                                    : 288.15;
        const double freezeLevelM = std::max(0.0, (seaTempK - 273.15) / 0.0065);
        // Deep convective updrafts carry supercooled liquid above 0 C to the -10..-15 C glaciation zone;
        // lighter stratiform rain glaciates rapidly just above the 0 C isotherm.
        const bool convective = lastRainRateMmH_ >= 10.0;
        const double glacBotM = freezeLevelM + (convective ? 500.0 : 0.0);
        const double glacTopM = freezeLevelM + (convective ? 2500.0 : 1000.0);
        constexpr double kIceDielectricDropDb = -6.740; // 10*log10(0.197 / 0.93), Gunn & East / Doviak & Zrnic
        const double fGhz = std::clamp(frequencyHz_ * 1e-9, 0.1, 100.0);
        const double ownAltKm = std::max(0.0, own.altitudeMslM) * 1e-3;

        // Span the entire commanded rangeScaleM_ (up to 320 km) at <= 10 km range-bin resolution
        // without silently truncating beyond 115 km.
        const int cellCount = std::clamp(static_cast<int>(std::ceil(rangeScaleM_ / 10000.0)), 6, 32);
        const double cellDepthM = rangeScaleM_ / static_cast<double>(cellCount);

        // 2-D azimuth x slant-range sector scan (always centered on azCentreRad_, up to 7 azimuth rays)
        // with ARINC 708 gyro pitch/roll horizon stabilization (clamped at +/-30 deg gimbal travel).
        const int azRayCount = (azHalfRad_ > 8.0 * kDeg) ? 7 : ((azHalfRad_ > 2.0 * kDeg) ? 3 : 1);
        const double azStep = (azRayCount > 1) ? (2.0 * azHalfRad_ / static_cast<double>(azRayCount - 1)) : 0.0;
        const double cosEl = std::cos(elCentreRad_);
        const double sinEl = std::sin(elCentreRad_);

        const double slOwn = std::sin(own.latitudeRad), clOwn = std::cos(own.latitudeRad);
        const double soOwn = std::sin(own.longitudeRad), coOwn = std::cos(own.longitudeRad);
        const double ownUp[3] = {clOwn * coOwn, clOwn * soOwn, slOwn};
        const double ownDown[3] = {-ownUp[0], -ownUp[1], -ownUp[2]};
        const double bX0[3] = {1.0, 0.0, 0.0}, bY0[3] = {0.0, 1.0, 0.0}, bZ0[3] = {0.0, 0.0, 1.0};
        double bodyX[3], bodyY[3], bodyZ[3];
        geom::toEcef(own, bX0, bodyX);
        geom::toEcef(own, bY0, bodyY);
        geom::toEcef(own, bZ0, bodyZ);
        const double xUp = geom::dot3(bodyX, ownUp);
        const double yUp = geom::dot3(bodyY, ownUp);
        const double zUp = geom::dot3(bodyZ, ownUp);
        const double pitchRad = std::asin(std::clamp(xUp, -1.0, 1.0));
        const double rollRad = std::atan2(-yUp, -zUp);
        // ARINC 708 / Honeywell RDR-4B (DAA-4B) antenna stabilization gimbal travel limits:
        // +/-15 deg pitch (radome nose vertical stop), +/-30 deg roll.
        constexpr double kMaxPitchStabRad = 15.0 * kDeg;
        constexpr double kMaxRollStabRad = 30.0 * kDeg;
        const double resPitch = pitchRad - std::clamp(pitchRad, -kMaxPitchStabRad, kMaxPitchStabRad);
        const double resRoll = rollRad - std::clamp(rollRad, -kMaxRollStabRad, kMaxRollStabRad);

        double fwdHoriz[3] = {bodyX[0] - xUp * ownUp[0], bodyX[1] - xUp * ownUp[1], bodyX[2] - xUp * ownUp[2]};
        const double fwdLen = geom::norm3(fwdHoriz);
        if (fwdLen > 1e-6) {
            fwdHoriz[0] /= fwdLen; fwdHoriz[1] /= fwdLen; fwdHoriz[2] /= fwdLen;
        } else {
            fwdHoriz[0] = -slOwn * coOwn; fwdHoriz[1] = -slOwn * soOwn; fwdHoriz[2] = clOwn;
        }
        const double rightHoriz[3] = {
            fwdHoriz[1] * ownUp[2] - fwdHoriz[2] * ownUp[1],
            fwdHoriz[2] * ownUp[0] - fwdHoriz[0] * ownUp[2],
            fwdHoriz[0] * ownUp[1] - fwdHoriz[1] * ownUp[0]};
        const double cp = std::cos(resPitch), sp = std::sin(resPitch);
        const double cr = std::cos(resRoll), sr = std::sin(resRoll);
        double stabX[3], stabY[3], stabZ[3];
        for (int c = 0; c < 3; ++c) {
            stabX[c] = cp * fwdHoriz[c] - sp * ownDown[c];
            stabY[c] = sr * sp * fwdHoriz[c] + cr * rightHoriz[c] + sr * cp * ownDown[c];
            stabZ[c] = cr * sp * fwdHoriz[c] - sr * rightHoriz[c] + cr * cp * ownDown[c];
        }

        for (int ia = 0; ia < azRayCount; ++ia) {
            const double rayAz = (azRayCount > 1)
                                     ? (azCentreRad_ - azHalfRad_ + static_cast<double>(ia) * azStep)
                                     : azCentreRad_;
            const double rayBody[3] = {
                cosEl * std::cos(rayAz),
                cosEl * std::sin(rayAz),
                -sinEl};
            const double rayEcef[3] = {
                rayBody[0] * stabX[0] + rayBody[1] * stabY[0] + rayBody[2] * stabZ[0],
                rayBody[0] * stabX[1] + rayBody[1] * stabY[1] + rayBody[2] * stabZ[1],
                rayBody[0] * stabX[2] + rayBody[1] * stabY[2] + rayBody[2] * stabZ[2]};

            // Independent per-ray two-way ITU-R P.838-3 rain attenuation integral (storm-core shadowing)
            double cumTwoWayAttenDb = 0.0;
            for (int k = 0; k < cellCount; ++k) {
                const double rangeM = (static_cast<double>(k) + 0.5) * cellDepthM;
                if (rangeM > rangeScaleM_) break;
                // Check leading edge of range bin as well as midpoint so narrow mountain ridges
                // (e.g. 5 km wide inside a 10 km bin) cannot be skipped over by the X-band ray.
                if (k > 0) {
                    const double edgeRangeM = static_cast<double>(k) * cellDepthM;
                    const double edgePt[3] = {
                        own.positionEcef[0] + edgeRangeM * rayEcef[0],
                        own.positionEcef[1] + edgeRangeM * rayEcef[1],
                        own.positionEcef[2] + edgeRangeM * rayEcef[2]};
                    double eLat = 0.0, eLon = 0.0, eHGeom = 0.0;
                    ecefToGeodetic(edgePt, eLat, eLon, eHGeom);
                    const double eBeamH = eHGeom - (edgeRangeM * edgeRangeM) / (8.0 * 6371000.0);
                    const double eGroundH = scene.surfaceHeightM(eLat, eLon);
                    const double eFloorH = std::isfinite(eGroundH) ? eGroundH : 0.0;
                    if (eBeamH < eFloorH) break;
                }
                const double pt[3] = {
                    own.positionEcef[0] + rangeM * rayEcef[0],
                    own.positionEcef[1] + rangeM * rayEcef[1],
                    own.positionEcef[2] + rangeM * rayEcef[2]};
                double lat = 0.0, lon = 0.0, hGeomM = 0.0;
                ecefToGeodetic(pt, lat, lon, hGeomM);
                // Convert straight-ray world geodetic height (includes aircraft pitch/roll/heading)
                // to Doviak & Zrnic (1993) Eq. 2.28 4/3-Earth refracted radar beam height:
                //   h_4/3 = h_geom - R^2 / (8 * R_e)  (since 1/(2*R_e) - 1/(2*(4/3)*R_e) = 1/(8*R_e)).
                const double beamHeightM = hGeomM - (rangeM * rangeM) / (8.0 * 6371000.0);
                const double groundH = scene.surfaceHeightM(lat, lon);
                const double floorH = std::isfinite(groundH) ? groundH : 0.0;
                if (beamHeightM < floorH) break; // Terrain/mountain occlusion shadows all cells behind ridge
                if (beamHeightM > rainTopM) continue;

                const double localRainMmH = lastRainRateMmH_ * spatialConvectiveModulation(lat, lon);
                if (!(localRainMmH > 0.05)) continue;

                // Smooth liquid-to-dry-ice hydrometeor phase transition above the freezing level:
                // liquidFraction = 1 below glacBotM, 0 above glacTopM.
                const double liqFrac = std::clamp((glacTopM - beamHeightM) / std::max(glacTopM - glacBotM, 100.0), 0.0, 1.0);
                const double trueDbz = marshallPalmerDbz(localRainMmH) + (1.0 - liqFrac) * kIceDielectricDropDb;
                // Dry ice/snow exhibits ~5% of liquid rain X-band specific attenuation (Gunn & East / Battan).
                const double specAttenDbKm = rainSpecificAttenuationDbKm(localRainMmH, frequencyHz_) * (0.05 + 0.95 * liqFrac);
                const double midRainAttenDb = cumTwoWayAttenDb + specAttenDbKm * (cellDepthM * 1e-3);
                cumTwoWayAttenDb += 2.0 * specAttenDbKm * (cellDepthM * 1e-3);
                const double twoWayGasDb = 2.0 * ntia::p676SlantIntegralDb(
                                                     fGhz, rangeM * 1e-3, ownAltKm, std::max(0.0, beamHeightM) * 1e-3);
                const double totalTwoWayAttenDb = midRainAttenDb + twoWayGasDb;

                const double measDbz = trueDbz - totalTwoWayAttenDb + 0.5 * rng.normal();
                // Probert-Jones (1962) R^2 beam-filled minimum detectable reflectivity raised by in-band X-band jamming
                const double mdsDbz = mdsDbzAt10Km_ + 20.0 * std::log10(std::max(rangeM, 1000.0) / 10000.0) + lastJamDegDb_;
                if (measDbz < mdsDbz) continue;

                Contact c;
                c.id = ++serial_;
                c.kind = ContactKind::Weather;
                c.warning = (measDbz >= 40.0); // Heavy convective storm cell (>= 40 dBZ)
                c.firstTimeS = now;
                c.timeS = now;
                c.azimuthRad = rayAz;
                c.elevationRad = elCentreRad_;
                c.bearingSigmaRad = std::max(0.5 * beamwidthRad_, 1.0 * kDeg);
                c.rangeM = rangeM;
                c.latitudeRad = lat;
                c.longitudeRad = lon;
                c.heightM = beamHeightM;
                c.strengthDb = measDbz;
                c.sizeM = cellDepthM;
                contacts_.push_back(c);

                lastMaxDbz_ = std::max(lastMaxDbz_, measDbz);
                lastAttenDb_ = std::max(lastAttenDb_, totalTwoWayAttenDb);
            }
        }
        // Order contacts strongest reflectivity first so cockpit/test consumers see primary convective cores first
        std::sort(contacts_.begin(), contacts_.end(), [](const Contact& a, const Contact& b) {
            return a.strengthDb > b.strengthDb;
        });
    }

    void idle(double now) override { stop(now); }

    void contacts(std::vector<Contact>& out) const override {
        for (const Contact& c : contacts_) out.push_back(c);
    }

    bool emission(Emission& out) const override {
        if (!searching_) return false;
        out.mode = EmitterMode::Search;
        out.frequencyHz = frequencyHz_;
        out.bandwidthHz = 2.0e6;
        out.powerW = powerW_;
        out.peakPowerW = peakPowerW_;
        out.peakGainDbi = peakGainDbi_;
        out.sidelobeDbi = -6.0;
        out.azimuthCentreRad = azCentreRad_;
        out.azimuthHalfWidthRad = azHalfRad_;
        out.elevationCentreRad = elCentreRad_;
        out.elevationHalfWidthRad = elHalfRad_;
        out.allRound = false;
        return true;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"contacts", static_cast<double>(contacts_.size()), ""});
        out.push_back({"searching", searching_ ? 1.0 : 0.0, ""});
        out.push_back({"rain_rate", lastRainRateMmH_, "mm/h"});
        out.push_back({"max_dbz", std::isfinite(lastMaxDbz_) ? lastMaxDbz_ : std::numeric_limits<double>::quiet_NaN(), "dBZ"});
        out.push_back({"attenuation", lastAttenDb_, "dB"});
        out.push_back({"jam_degradation", lastJamDegDb_, "dB"});
        out.push_back({"frequency", frequencyHz_, "Hz"});
        out.push_back({"range_scale", rangeScaleM_, "m"});
    }

private:
    double frequencyHz_ = 9.375e9;
    double powerW_ = 120.0;
    double peakPowerW_ = 6000.0;
    double peakGainDbi_ = 30.0;
    double azLimitRad_ = 60.0 * kDeg;
    double elLimitRad_ = 15.0 * kDeg;
    double beamwidthRad_ = 3.5 * kDeg;
    double maxRangeM_ = 320000.0;
    double mdsDbzAt10Km_ = 5.0;

    bool searching_ = false;
    Reason finished_ = Reason::None;
    double startS_ = 0.0;
    double lastS_ = 0.0;
    double lastScanS_ = -std::numeric_limits<double>::infinity();
    double durationS_ = std::numeric_limits<double>::quiet_NaN();
    double azCentreRad_ = 0.0;
    double elCentreRad_ = 0.0;
    double azHalfRad_ = 60.0 * kDeg;
    double elHalfRad_ = 15.0 * kDeg;
    double rangeScaleM_ = 160000.0;
    double lastRainRateMmH_ = 0.0;
    double lastMaxDbz_ = -std::numeric_limits<double>::infinity();
    double lastAttenDb_ = 0.0;
    double lastJamDegDb_ = 0.0;
    std::vector<Contact> contacts_;
    std::uint64_t serial_ = 0;
};

} // namespace

double marshallPalmerDbz(double rainRateMmH) noexcept {
    if (!std::isfinite(rainRateMmH) || !(rainRateMmH > 0.0)) {
        return -std::numeric_limits<double>::infinity();
    }
    const double z = 200.0 * std::pow(rainRateMmH, 1.6);
    return 10.0 * std::log10(z);
}

double rainSpecificAttenuationDbKm(double rainRateMmH, double frequencyHz) noexcept {
    if (!std::isfinite(rainRateMmH) || !(rainRateMmH > 0.0) || !std::isfinite(frequencyHz) || !(frequencyHz > 0.0)) return 0.0;
    // Exact ITU-R P.838-3 Table 1-4 horizontal-polarization specific rain attenuation (1-1000 GHz,
    // matching rf/Path.cpp; eliminates crude (f/9.375)^2.2 C/Ka-band extrapolation error).
    return rf::rainSpecificDbPerKm(frequencyHz * 1e-9, rainRateMmH, 0.0, 0.0);
}

std::unique_ptr<Model> makeWeatherRadar(const Card& card, std::uint16_t count) {
    (void)count;
    return std::make_unique<WeatherRadar>(card);
}

} // namespace fsim::ms::weather
