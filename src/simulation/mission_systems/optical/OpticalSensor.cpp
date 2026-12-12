#include "simulation/mission_systems/optical/OpticalSensor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace fsim::ms::optical {

namespace {

constexpr double kPi = geom::kPi;
constexpr double kDeg = kPi / 180.0;
constexpr double kMrad = 1e-3;
constexpr double kStefanBoltzmann = 5.670374419e-8; ///< W / (m^2 K^4)
constexpr double kSecondRadiationC2 = 0.01438776877; ///< h*c/k_B (m*K)
constexpr double kEarthRadiusM = 6371000.0;
constexpr std::size_t kMaxContacts = 64;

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

double cloudSlabFraction(double h1, double h2, double cloudBaseM, double cloudTopM) noexcept {
    const double lo = std::min(h1, h2);
    const double hi = std::max(h1, h2);
    if (hi - lo < 1.0) {
        return (lo >= cloudBaseM && lo <= cloudTopM) ? 1.0 : 0.0;
    }
    const double ovLo = std::max(lo, cloudBaseM);
    const double ovHi = std::min(hi, cloudTopM);
    if (!(ovHi > ovLo)) return 0.0;
    return std::clamp((ovHi - ovLo) / (hi - lo), 0.0, 1.0);
}

// Mie liquid-water stratus/cumulus cloud extinction coefficient (km^-1 at LWC~0.25 g/m^3, r_e~9 um):
//   - UV/Vis/1.064 um NIR: geometric optics Q_ext ~ 2.0 -> ~28 km^-1 (blocks laser designators strongly)
//   - 3-5 um MWIR: Mie + water absorption transition -> ~16 km^-1
//   - 8-12 um LWIR: longer wavelength r_e/lambda ~ 1 -> ~9.5 km^-1 (better haze/thin-cloud penetration)
double cloudExtinctionKm(double midUm) noexcept {
    if (midUm <= 2.2) return 28.0;
    if (midUm <= 6.5) return 16.0;
    return 9.5;
}

// Lund & Shanklin (1973) slant-path Cloud-Free Line-of-Sight (CFLOS) + Mie liquid-water cloud transmittance.
// Discrete cloud gaps persist for FEW/SCT/BKN cover (< 0.85) and close completely into a continuous
// stratus deck at OVC (>= 0.85), where pure Mie Beer-Lambert extinction exp(-beta(lambda) * L_slab) governs.
double cloudLayerTransmittance(double cover01, double slabPathKm, double sinElAbs, double midUm) noexcept {
    if (!(cover01 > 0.0) || !(slabPathKm > 0.0)) return 1.0;
    const double c = std::clamp(cover01, 0.0, 1.0);
    const double cGap = std::clamp(c / 0.85, 0.0, 1.0);
    const double slantExp = std::clamp(1.0 / std::max(sinElAbs, 0.25), 1.0, 3.5);
    const double pClear = std::pow(1.0 - cGap, slantExp);
    const double pCloud = 1.0 - pClear;
    const double tauThroughCloud = std::exp(-std::min(cloudExtinctionKm(midUm) * slabPathKm, 80.0));
    return std::clamp(pClear + pCloud * tauThroughCloud, 0.0, 1.0);
}

// Exact U.S. Standard Atmosphere 1976 / ICAO Doc 7488 density ratio sigma(h) = rho(h, T0, P0) / 1.225 (0..51 km)
// anchored to live EnvironmentState, preserving bit-exact 0..20 km values while modeling 20..47 km stratospheric warming.
double envDensityRatio(double altitudeM, const sim::EnvironmentState& env) noexcept {
    constexpr double kG0 = 9.80665;
    constexpr double kR = 287.05287;
    constexpr double kLapse = 0.0065;
    constexpr double kTropM = 11000.0;
    constexpr double kExp = kG0 / (kR * kLapse);
    const double t0 = (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 180.0 && env.temperatureSeaLevelK < 340.0)
                          ? env.temperatureSeaLevelK
                          : 288.15;
    const double p0 = (std::isfinite(env.pressureSeaLevelPa) && env.pressureSeaLevelPa > 50000.0 && env.pressureSeaLevelPa < 120000.0)
                          ? env.pressureSeaLevelPa
                          : 101325.0;
    const double h = std::clamp(std::isfinite(altitudeM) ? altitudeM : 0.0, -500.0, 51000.0);
    const double tTrop = std::max(180.0, t0 - kLapse * kTropM);
    double tempK = tTrop;
    double pressPa = p0;
    if (h <= kTropM) {
        tempK = std::max(180.0, t0 - kLapse * h);
        pressPa = p0 * std::pow(tempK / t0, kExp);
    } else {
        const double pTrop = p0 * std::pow(tTrop / t0, kExp);
        if (h <= 20000.0) {
            tempK = tTrop;
            pressPa = pTrop * std::exp(-kG0 * (h - kTropM) / (kR * tTrop));
        } else {
            const double p20 = pTrop * std::exp(-kG0 * (20000.0 - kTropM) / (kR * tTrop));
            constexpr double kExp2 = -kG0 / (0.0010 * kR);
            if (h <= 32000.0) {
                tempK = tTrop + 0.0010 * (h - 20000.0);
                pressPa = p20 * std::pow(tempK / tTrop, kExp2);
            } else {
                const double t32 = tTrop + 12.0;
                const double p32 = p20 * std::pow(t32 / tTrop, kExp2);
                constexpr double kExp3 = -kG0 / (0.0028 * kR);
                if (h <= 47000.0) {
                    tempK = t32 + 0.0028 * (h - 32000.0);
                    pressPa = p32 * std::pow(tempK / t32, kExp3);
                } else {
                    const double t47 = t32 + 42.0;
                    const double p47 = p32 * std::pow(t47 / t32, kExp3);
                    tempK = t47;
                    pressPa = p47 * std::exp(-kG0 * (h - 47000.0) / (kR * t47));
                }
            }
        }
    }
    return std::max(1e-5, (pressPa / (kR * tempK)) / 1.225);
}

// Analytical path-averaged density ratio along a slant path through an exponentially stratified atmosphere
// (MODTRAN / Beer-Lambert stratified optical depth): logarithmic mean (s2 - s1) / ln(s2 / s1), with
// cancellation-free Taylor limit 0.5*(s1+s2)*(1 - delta^2/12) as s1 -> s2 (exact identity for horizontal paths).
double slantDensityRatio(double h1M, double h2M, const sim::EnvironmentState& env) noexcept {
    const double s1 = envDensityRatio(h1M, env);
    if (std::fabs(h2M - h1M) < 1e-3) return s1;
    const double s2 = envDensityRatio(h2M, env);
    const double sum = s1 + s2;
    if (!(sum > 0.0)) return 0.0;
    const double diff = s2 - s1;
    const double delta = diff / sum;
    if (std::fabs(delta) < 1e-3) {
        return 0.5 * sum * (1.0 - (delta * delta) / 12.0);
    }
    return diff / std::log(s2 / s1);
}

// Marshall-Palmer nonlinear rain extinction (km^-1): beta_rain = 0.25 * R^0.63,
// using the repo-wide rain-rate mapping R = 50 * precip^1.6 (mm/h) consistent with
// World.cpp, WeatherRadar, GroundMapRadar, and SarRadar.
double rainExtinctionKm(double precip01) noexcept {
    if (!(precip01 > 0.0)) return 0.0;
    const double p = std::clamp(precip01, 0.0, 1.0);
    const double rainRateMmH = 50.0 * std::pow(p, 1.6);
    return 0.25 * std::pow(rainRateMmH, 0.63);
}

// Shared fast solar glare evaluation from precomputed sun direction and upward path transmittance.
double solarGlareFromPrecomputed(const double losEcef[3], const double sunDir[3], double tauSun,
                                 double lowUm, double highUm) noexcept {
    if (!(tauSun > 1e-6)) return 1.0;
    const double cosSep = std::clamp(geom::dot3(losEcef, sunDir), -1.0, 1.0);
    constexpr double kMaxGlareRad = 18.0 * kDeg;
    if (cosSep <= std::cos(kMaxGlareRad)) return 1.0;
    const double sepRad = std::acos(cosSep);
    const double midUm = 0.5 * (lowUm + highUm);
    // Solar 5778 K blackbody radiance drops steeply into LWIR (8-12 um) relative to EO/NIR/MWIR:
    // Exact Planck ratio L_sun(8-12 um) / L_sun(3-5 um) ~= 0.055.
    const double bandWeight = (midUm <= 2.2) ? 1.5 : ((midUm <= 6.5) ? 1.0 : 0.055);
    // Multi-component optical PSF: solar disc (~0.6 deg) + dome stray light (~2.8 deg) + Mie aureole (~6.5 deg).
    const double xDisc = sepRad / (0.60 * kDeg);
    const double xDome = sepRad / (2.80 * kDeg);
    const double xAureole = sepRad / (6.50 * kDeg);
    const double smoothEdge = std::clamp((kMaxGlareRad - sepRad) / (3.0 * kDeg), 0.0, 1.0);
    const double glare = tauSun * bandWeight * smoothEdge *
                         (14000.0 * std::exp(-0.5 * xDisc * xDisc) +
                          180.0 * std::exp(-0.5 * xDome * xDome) +
                          14.0 * std::exp(-0.5 * xAureole * xAureole));
    return 1.0 + std::max(0.0, glare);
}

// Generic MWIR IRST fallback used only when a synthetic card omits parameters;
// all 19 maintained passive_optical payload cards declare their own parameters in assets/payloads/*.json.
struct OpticalClassDefaults {
    double bandMinUm = 3.0;
    double bandMaxUm = 5.0;
    double neiWm2 = 2.0e-11;          ///< Noise-Equivalent Irradiance (W/m^2)
    double detectionSnr = 6.0;        ///< Linear SNR threshold (~7.8 dB)
    double lookdownFactor = 1.8;      ///< Background-limited NEI multiplier looking below horizon
    double azLimitDeg = 60.0;         ///< Horizontal field of regard half-angle
    double elMinDeg = -20.0;          ///< Lower elevation FOR limit
    double elMaxDeg = 60.0;           ///< Upper elevation FOR limit
    double angleSigmaMrad = 0.8;      ///< Nominal angular uncertainty at threshold (mrad)
    double angleFloorMrad = 0.25;     ///< High-SNR stabilization/IFOV floor (mrad)
    double measureS = 0.25;           ///< Measurement cadence (s)
    double memoryS = 3.0;             ///< Track coast memory (s)
    bool allRound = false;            ///< Full 4*pi spherical coverage (DAS / MLD / MAWS)
    bool continuous = false;          ///< Operates immediately on PayloadState::Operate without Search command
    bool uvOnly = false;              ///< Solar-blind UV missile warning sensor
    bool laserCapable = false;        ///< Fitted active optical LRF / target designator
    double laserWavelengthUm = 1.064; ///< 1.064 um (Nd:YAG) or 1.54 um (Er:Glass eye-safe)
    double laserPeakPowerW = 4.0e5;   ///< Pulsed peak optical power (W)
    double laserApertureM = 0.10;     ///< Receiver aperture diameter (m)
    double laserNepW = 2.5e-9;        ///< Laser receiver noise-equivalent power (W)
    double laserMaxRangeM = 18000.0;  ///< Instrumented max laser range (m)
    double laserRangeSigmaM = 3.0;    ///< 1-sigma laser range measurement error (m)
};

class OpticalSensor final : public Model {
public:
    OpticalSensor(const Card& card, const OpticalClassDefaults& def, std::uint16_t count) {
        (void)count;
        bandMinUm_ = card.value("wavelength_min_um", def.bandMinUm);
        bandMaxUm_ = card.value("wavelength_max_um", def.bandMaxUm);
        neiWm2_ = card.value("nei_w_m2", def.neiWm2);
        detectionSnr_ = card.value("detection_snr", def.detectionSnr);
        lookdownFactor_ = card.value("lookdown_factor", def.lookdownFactor);
        azLimitRad_ = card.value("azimuth_limit_deg", def.azLimitDeg) * kDeg;
        elMinRad_ = card.value("elevation_min_deg", def.elMinDeg) * kDeg;
        elMaxRad_ = card.value("elevation_max_deg", def.elMaxDeg) * kDeg;
        angleSigmaRad_ = card.value("angle_sigma_mrad", def.angleSigmaMrad) * kMrad;
        angleFloorRad_ = std::min(angleSigmaRad_, card.value("angle_floor_mrad", def.angleFloorMrad) * kMrad);
        measureS_ = card.value("measure_s", def.measureS);
        memoryS_ = card.value("memory_s", def.memoryS);
        allRound_ = card.value("all_round", def.allRound ? 1.0 : 0.0) > 0.5;
        continuous_ = card.value("continuous", def.continuous ? 1.0 : 0.0) > 0.5;
        uvOnly_ = def.uvOnly || (bandMaxUm_ < 0.4);
        laserCapable_ = card.value("laser_capable", def.laserCapable ? 1.0 : 0.0) > 0.5;
        laserWavelengthUm_ = card.value("laser_wavelength_um", def.laserWavelengthUm);
        laserPeakPowerW_ = card.value("laser_peak_power_w", def.laserPeakPowerW);
        laserApertureM_ = card.value("laser_aperture_m", def.laserApertureM);
        laserNepW_ = card.value("laser_nep_w", def.laserNepW);
        laserMaxRangeM_ = card.value("laser_max_range_m", def.laserMaxRangeM);
        laserRangeSigmaM_ = card.value("laser_range_sigma_m", def.laserRangeSigmaM);
        defaultLaserPrfCode_ = static_cast<std::uint16_t>(
            std::clamp(std::llround(card.value("laser_prf_code", 1688.0)), 1111ll, 1788ll));
        laserPrfCode_ = defaultLaserPrfCode_;
    }

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Search && task.kind != TaskKind::Track) {
            return Reason::InvalidParameter;
        }
        if (std::isfinite(task.durationS) && !(task.durationS > 0.0)) {
            return Reason::InvalidParameter;
        }
        if (task.kind == TaskKind::Search) {
            if (!std::isfinite(task.azimuthCentreRad) || !std::isfinite(task.elevationCentreRad)) {
                return Reason::InvalidParameter;
            }
            if (std::isfinite(task.azimuthHalfWidthRad) && !(task.azimuthHalfWidthRad > 0.0)) {
                return Reason::InvalidParameter;
            }
            if (std::isfinite(task.elevationHalfWidthRad) && !(task.elevationHalfWidthRad > 0.0)) {
                return Reason::InvalidParameter;
            }
            const double azC = std::remainder(task.azimuthCentreRad, 2.0 * kPi);
            const double elC = std::clamp(task.elevationCentreRad, -0.5 * kPi, 0.5 * kPi);
            if (!allRound_ && (std::fabs(azC) > azLimitRad_ + 1e-6 || elC < elMinRad_ - 1e-6 || elC > elMaxRad_ + 1e-6)) {
                return Reason::OutOfReach;
            }
            mode_ = Mode::Search;
            finished_ = Reason::None;
            startS_ = now;
            lastS_ = now;
            durationS_ = std::isfinite(task.durationS) ? task.durationS : std::numeric_limits<double>::quiet_NaN();
            searchAzCentreRad_ = azC;
            searchElCentreRad_ = elC;
            searchAzHalfRad_ = std::isfinite(task.azimuthHalfWidthRad)
                                   ? std::min(task.azimuthHalfWidthRad, allRound_ ? kPi : azLimitRad_)
                                   : (allRound_ ? kPi : azLimitRad_);
            searchElHalfRad_ = std::isfinite(task.elevationHalfWidthRad)
                                   ? std::min(task.elevationHalfWidthRad, 0.5 * kPi)
                                   : 0.5 * (elMaxRad_ - elMinRad_);
            followContact_ = 0;
            trackedLocalId_ = 0;
            cueActive_ = false;
            laserActive_ = false;
            laserRanged_ = false;
            hasLaserSpot_ = false;
            lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();
            return Reason::None;
        }

        // TaskKind::Track
        if (task.contact == 0) return Reason::InvalidParameter;
        mode_ = Mode::Track;
        finished_ = Reason::None;
        startS_ = now;
        lastS_ = now;
        durationS_ = std::isfinite(task.durationS) ? task.durationS : std::numeric_limits<double>::quiet_NaN();
        followContact_ = task.contact;
        trackedLocalId_ = 0;
        // Optional STANAG 3733 laser PRF code selection (1111..1788) passed via frequencyHz.
        if (std::isfinite(task.frequencyHz) && task.frequencyHz >= 1111.0 && task.frequencyHz <= 1788.0) {
            laserPrfCode_ = static_cast<std::uint16_t>(std::llround(task.frequencyHz));
        } else {
            laserPrfCode_ = defaultLaserPrfCode_;
        }
        // Check whether `task.contact` already corresponds to one of our own held contacts.
        const std::uint64_t lowId = task.contact & 0x0000FFFFFFFFFFFFull;
        for (const Held& h : held_) {
            if (h.contact.id == lowId) {
                trackedLocalId_ = h.contact.id;
                cueAzRad_ = h.contact.azimuthRad;
                cueElRad_ = h.contact.elevationRad;
                cueActive_ = true;
                break;
            }
        }
        lastTrackSeenS_ = now;
        laserActive_ = laserCapable_;
        laserRanged_ = false;
        hasLaserSpot_ = false;
        lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();
        return Reason::None;
    }

    void stop(double) override {
        mode_ = Mode::Idle;
        finished_ = Reason::None;
        followContact_ = 0;
        trackedLocalId_ = 0;
        cueActive_ = false;
        laserActive_ = false;
        laserRanged_ = false;
        hasLaserSpot_ = false;
        lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (mode_ == Mode::Idle || !std::isfinite(durationS_) || durationS_ <= 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return std::clamp(100.0 * (lastS_ - startS_) / durationS_, 0.0, 100.0);
    }

    std::uint64_t follows() const override {
        return (mode_ == Mode::Track && followContact_ != 0) ? followContact_ : 0;
    }

    void followed(const Contact* held) override {
        if (mode_ != Mode::Track) return;
        if (held) {
            cueAzRad_ = held->azimuthRad;
            cueElRad_ = held->elevationRad;
            cueActive_ = true;
            // If the cued contact is one of our own held contacts, lock directly to its local ID.
            const std::uint64_t lowId = held->id & 0x0000FFFFFFFFFFFFull;
            for (const Held& h : held_) {
                if (h.contact.id == lowId) {
                    trackedLocalId_ = h.contact.id;
                    break;
                }
            }
        } else if (trackedLocalId_ == 0) {
            // External cue vanished before we acquired our own IR track.
            mode_ = Mode::Idle;
            followContact_ = 0;
            cueActive_ = false;
            laserActive_ = false;
            laserRanged_ = false;
            hasLaserSpot_ = false;
            activeSpot_ = LaserSpot{};
            lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();
            finished_ = Reason::ContactLost;
        }
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        if (own.crashed || own.diverged) {
            stop(now);
            activeSpot_ = LaserSpot{};
            held_.clear();
            return;
        }
        lastS_ = now;
        if (mode_ != Mode::Idle && std::isfinite(durationS_) && now - startS_ + 1e-9 >= durationS_) {
            mode_ = Mode::Idle;
            followContact_ = 0;
            trackedLocalId_ = 0;
            cueActive_ = false;
            laserActive_ = false;
            laserRanged_ = false;
            hasLaserSpot_ = false;
            activeSpot_ = LaserSpot{};
            lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();
            finished_ = Reason::GoalReached;
        }

        const bool activeLook = continuous_ || mode_ == Mode::Search || mode_ == Mode::Track;
        if (!activeLook) {
            laserActive_ = false;
            laserRanged_ = false;
            hasLaserSpot_ = false;
            activeSpot_ = LaserSpot{};
            held_.erase(std::remove_if(held_.begin(), held_.end(),
                                       [&](const Held& h) { return now - h.contact.timeS > memoryS_; }),
                        held_.end());
            return;
        }

        const sim::EnvironmentState& env = scene.environment();
        const double ownUp[3] = {
            std::cos(own.latitudeRad) * std::cos(own.longitudeRad),
            std::cos(own.latitudeRad) * std::sin(own.longitudeRad),
            std::sin(own.latitudeRad)};
        double ownVelEcef[3];
        geom::velocityEcef(own, ownVelEcef);
        const std::uint32_t ownId = scene.ownEntity();

        // Hoist astronomical Sun ephemeris, upward solar path transmittance, and supersonic
        // aerodynamic IR window/dome thermal self-emission BLIP noise factor once per sensor step.
        double sunDirStep[3] = {};
        double tauSunStep = 0.0;
        if (!uvOnly_ && std::isfinite(env.epochUtcSeconds) && env.epochUtcSeconds > 0.0) {
            const double utcNow = env.epochUtcSeconds + (std::isfinite(now) ? now : 0.0);
            if (sunDirectionEcef(utcNow, sunDirStep)) {
                const double sunSinEl = geom::dot3(sunDirStep, ownUp);
                if (sunSinEl > -0.02) {
                    tauSunStep = solarPathTransmittance(own.altitudeMslM, sunSinEl, bandMinUm_, bandMaxUm_, env);
                }
            }
        }
        const double domeNoiseStep =
            uvOnly_ ? 1.0
                    : aeroDomeNoiseFactor(own.mach, own.altitudeMslM, bandMinUm_, bandMaxUm_, env.temperatureSeaLevelK);

        laserRanged_ = false;
        hasLaserSpot_ = false;
        activeSpot_ = LaserSpot{};
        laserActive_ = (mode_ == Mode::Track && laserCapable_);
        bool trackedSeenThisStep = false;

        auto evaluateCandidate = [&](std::uint32_t id, const sim::VehicleState& st, Role role,
                                     bool burning, bool isFlare, double flareIntensityWSr) {
            double los[3];
            const double rangeM = geom::lineOfSight(own, st.positionEcef, los);
            if (!(rangeM > 1.0)) return;

            double body[3], az = 0.0, el = 0.0;
            geom::toBody(own, los, body);
            geom::angles(body, az, el);

            // Field of Regard gate
            if (!allRound_) {
                if (std::fabs(az) > azLimitRad_ || el < elMinRad_ || el > elMaxRad_) return;
            }

            // Active scan / track window gate
            if (mode_ == Mode::Search) {
                if (!allRound_ || searchAzHalfRad_ < kPi - 1e-6 || searchElHalfRad_ < 0.5 * kPi - 1e-6) {
                    if (!geom::within(az, el, searchAzCentreRad_, searchAzHalfRad_, searchElCentreRad_, searchElHalfRad_)) {
                        return;
                    }
                }
            } else if (mode_ == Mode::Track) {
                if (cueActive_) {
                    constexpr double kTrackGateRad = 8.0 * kDeg;
                    if (!geom::within(az, el, cueAzRad_, kTrackGateRad, cueElRad_, kTrackGateRad)) return;
                }
            }

            // Target band radiant intensity (W/sr)
            double intensityWSr = 0.0;
            if (isFlare) {
                if (uvOnly_) {
                    intensityWSr = 0.0;
                } else if (bandMinUm_ >= 7.0) {
                    intensityWSr = 0.15 * flareIntensityWSr; // Pyrotechnic flares peak in MWIR, weaker in LWIR
                } else {
                    intensityWSr = flareIntensityWSr;
                }
            } else {
                const double extent = scene.targetExtentRmsM(id);
                intensityWSr = targetRadiantIntensityWSr(
                    st, role, burning, own.positionEcef, bandMinUm_, bandMaxUm_, extent, env.temperatureSeaLevelK);
            }
            if (!(intensityWSr > 0.0)) return;

            const double tau = atmosphericTransmittance(
                rangeM, own.altitudeMslM, st.altitudeMslM, bandMinUm_, bandMaxUm_, env);
            if (!(tau > 0.0)) return;

            const double irradiance = intensityWSr * tau / (rangeM * rangeM);
            // Look-down against warm Earth background (below true geometric Earth horizon dip) and solar glare increase effective NEI.
            const double hOwnPos = std::max(0.0, own.altitudeMslM);
            const double horizonSinDip = -std::max(0.005, std::sqrt(2.0 * hOwnPos / (kEarthRadiusM + hOwnPos)));
            const bool lookDown = geom::dot3(los, ownUp) < horizonSinDip;
            const double sunGlare = (tauSunStep > 1e-6)
                                        ? solarGlareFromPrecomputed(los, sunDirStep, tauSunStep, bandMinUm_, bandMaxUm_)
                                        : 1.0;
            const bool hasOpticalTurb = (!uvOnly_) && (env.turbulence > 0.0 || env.windSpeedMs > 0.5);
            const OpticalTurbulenceMetrics turb =
                hasOpticalTurb
                    ? opticalTurbulenceAlongPath(rangeM, own.altitudeMslM, st.altitudeMslM,
                                                 0.5 * (bandMinUm_ + bandMaxUm_), env)
                    : OpticalTurbulenceMetrics{};
            const double neiEff = neiWm2_ * (lookDown ? lookdownFactor_ : 1.0) * sunGlare * domeNoiseStep * turb.snrPenaltyFactor;
            const double snr = irradiance / std::max(neiEff, 1e-24);
            if (!(snr >= 1.0)) return;

            // Line-of-sight horizon / terrain masking evaluated strictly after radiometric SNR >= 1.0 gate
            // (0-ULP bit-identical: no RNG is drawn before this gate, while skipping 2,000-point terrain profiles
            // for targets already below the sensor noise floor in unobstructed sky).
            if (!isFlare) {
                if (scene.masked(id, rangeM)) return;
            } else {
                const double hA = std::max(0.0, own.altitudeMslM);
                const double hB = std::max(0.0, st.altitudeMslM);
                const double horizon = std::sqrt(2.0 * kEarthRadiusM * hA) + std::sqrt(2.0 * kEarthRadiusM * hB);
                if (rangeM > horizon) return;
            }

            Held* h = findHeld(id);
            const bool newMeas = (!h) || (now - h->measuredS >= measureS_);
            if (newMeas) {
                const double pd = 0.5 * std::erfc((detectionSnr_ - snr) / std::sqrt(2.0));
                if (rng.uniform() >= pd) return;
            }
            if (!h) {
                h = createHeld(id, now);
                if (!h) return;
            }

            const double snrGain = std::sqrt(std::max(1.0, snr / std::max(detectionSnr_, 1.0)));
            const double baseSigmaEff = std::clamp(angleSigmaRad_ / snrGain, angleFloorRad_, angleSigmaRad_);
            const double sigmaEff = (turb.seeingBlurRad > 0.0) ? std::hypot(baseSigmaEff, turb.seeingBlurRad) : baseSigmaEff;
            if (newMeas) {
                h->measuredS = now;
                h->sigmaEff = sigmaEff;
                h->azErr = sigmaEff * rng.normal();
                h->elErr = sigmaEff * rng.normal();
            }

            Contact& c = h->contact;
            c.timeS = now;
            c.azimuthRad = std::remainder(az + h->azErr, 2.0 * kPi);
            c.elevationRad = std::clamp(el + h->elErr, -0.5 * kPi, 0.5 * kPi);
            c.bearingSigmaRad = h->sigmaEff;
            c.strengthDb = 10.0 * std::log10(std::max(snr, 1e-6));

            // EO-DAS / MAWS track-level missile warning with SMS own-weapon blanking:
            //   - Flares and aircraft never assert missile warning or latch a threat track.
            //   - Own-ship launched weapons departing the carrier never false-warn or latch (SMS blanking).
            //   - Hostile weapons warn and latch on burning rocket plume (rangeRate < +25 m/s) or inbound
            //     closure (rangeRate < -2 m/s), keeping warning active throughout the unpowered coast phase
            //     while DAS actively tracks the kinetically heated body until the missile decisively passes
            //     CPA and recedes (rangeRate >= +35 m/s) or the optical track is lost.
            double tVelEcef[3];
            geom::velocityEcef(st, tVelEcef);
            const double rangeRate = (tVelEcef[0] - ownVelEcef[0]) * los[0] +
                                     (tVelEcef[1] - ownVelEcef[1]) * los[1] +
                                     (tVelEcef[2] - ownVelEcef[2]) * los[2];
            const bool ownWeapon = (!isFlare && role == Role::Weapon && ownId != 0 && scene.launcher(id) == ownId);
            const bool hostileWeapon = (!isFlare && role == Role::Weapon && !ownWeapon);
            const bool immediateWarning =
                (!isFlare && role == Role::Weapon &&
                 (rangeRate < -10.0 || (hostileWeapon && (rangeRate < -2.0 || (burning && rangeRate < 25.0)))));
            if (hostileWeapon) {
                if (immediateWarning) {
                    h->threatLatched = true;
                } else if (rangeRate >= 35.0) {
                    h->threatLatched = false;
                }
            } else {
                h->threatLatched = false;
            }
            c.warning = immediateWarning || (hostileWeapon && h->threatLatched);

            // If in Track mode without a locked local ID yet, acquire the strongest contact inside the cue gate.
            if (mode_ == Mode::Track && trackedLocalId_ == 0) {
                trackedLocalId_ = c.id;
            }

            const bool isTracked = (mode_ == Mode::Track && trackedLocalId_ == c.id);
            if (isTracked) {
                trackedSeenThisStep = true;
                lastTrackSeenS_ = now;
                cueAzRad_ = c.azimuthRad;
                cueElRad_ = c.elevationRad;
                cueActive_ = true;
            }

            // Active Optical Laser Rangefinder (LRF) & Target Designator (LTD):
            // ONLY during Track mode on laser-capable payloads when the tracked target is inside
            // actual gimbal FOR and unmasked by terrain or airframe!
            if (isTracked && laserCapable_) {
                const double tau1 = atmosphericTransmittance(
                    rangeM, own.altitudeMslM, st.altitudeMslM,
                    laserWavelengthUm_, laserWavelengthUm_ + 0.02, env);
                const OpticalTurbulenceMetrics laserTurb =
                    (env.turbulence > 0.0 || env.windSpeedMs > 0.5)
                        ? opticalTurbulenceAlongPath(rangeM, own.altitudeMslM, st.altitudeMslM, laserWavelengthUm_, env)
                        : OpticalTurbulenceMetrics{};
                if (!isFlare && rangeM <= laserMaxRangeM_ && tau1 > 1e-4) {
                    activeSpot_ = LaserSpot{};
                    activeSpot_.target = id;
                    for (int k = 0; k < 3; ++k) {
                        activeSpot_.originEcef[k] = own.positionEcef[k];
                        activeSpot_.spotEcef[k] = st.positionEcef[k];
                        activeSpot_.spotVelEcef[k] = tVelEcef[k];
                    }
                    activeSpot_.spotAltMslM = st.altitudeMslM;
                    activeSpot_.wavelengthUm = laserWavelengthUm_;
                    activeSpot_.peakPowerW = laserPeakPowerW_;
                    activeSpot_.attenuatedPowerW = laserPeakPowerW_ * tau1;
                    activeSpot_.prfCode = laserPrfCode_;
                    activeSpot_.rangeM = rangeM;
                    // Combine intrinsic laser beam divergence (0.30 mrad) with turbulence-induced
                    // long-exposure beam spread (2 * lambda / r_0 in mrad) in quadrature.
                    activeSpot_.beamDivergenceMrad = std::hypot(0.30, 2.0 * laserTurb.seeingBlurRad * 1.0e3);
                    const bool isSurfaceTarget = st.onGround || st.airspeedTrueMs < 20.0;
                    activeSpot_.targetRadiusM = isSurfaceTarget ? 5.0 : 4.0;
                    // Outward illuminated target facet normal (STANAG 3733 3-D Lambertian bistatic geometry):
                    //  - Elevated aerial designation (>= 17 deg grazing) onto a grounded/surface target illuminates
                    //    its upper horizontal roof/deck facet (local geodetic zenith).
                    //  - Low-grazing designation (< 17 deg) onto a surface target or any airborne target illuminates
                    //    the vertical/side facet facing the designator (-los), yielding honest back-side masking.
                    const double tUp[3] = {
                        std::cos(st.latitudeRad) * std::cos(st.longitudeRad),
                        std::cos(st.latitudeRad) * std::sin(st.longitudeRad),
                        std::sin(st.latitudeRad)};
                    const double toDes[3] = {-los[0], -los[1], -los[2]};
                    const double sinElDes = geom::dot3(toDes, tUp);
                    if (isSurfaceTarget && sinElDes >= 0.30) {
                        for (int k = 0; k < 3; ++k) activeSpot_.spotNormalEcef[k] = tUp[k];
                    } else if (isSurfaceTarget) {
                        double horiz[3] = {
                            toDes[0] - sinElDes * tUp[0],
                            toDes[1] - sinElDes * tUp[1],
                            toDes[2] - sinElDes * tUp[2]};
                        const double hNorm = geom::norm3(horiz);
                        if (hNorm > 1e-6) {
                            for (int k = 0; k < 3; ++k) activeSpot_.spotNormalEcef[k] = horiz[k] / hNorm;
                        } else {
                            for (int k = 0; k < 3; ++k) activeSpot_.spotNormalEcef[k] = tUp[k];
                        }
                    } else {
                        for (int k = 0; k < 3; ++k) activeSpot_.spotNormalEcef[k] = toDes[k];
                    }
                    hasLaserSpot_ = (activeSpot_.attenuatedPowerW > 1e-3);
                }
                const double lrfSnr = laserReturnSnr(
                    rangeM, own.altitudeMslM, st.altitudeMslM,
                    laserPeakPowerW_, laserApertureM_, laserWavelengthUm_,
                    0.2, laserNepW_, env);
                if (rangeM <= laserMaxRangeM_ && lrfSnr >= 10.0) {
                    if (newMeas || !std::isfinite(c.rangeM)) {
                        const double prevRange = c.rangeM;
                        const double prevTime = h->lastRangeS;
                        const double measuredR = std::max(10.0, rangeM + laserRangeSigmaM_ * rng.normal());
                        c.rangeM = measuredR;
                        if (std::isfinite(prevRange) && std::isfinite(prevTime) && now - prevTime > 1e-3) {
                            c.rangeRateMs = (measuredR - prevRange) / (now - prevTime);
                        } else {
                            c.rangeRateMs = std::numeric_limits<double>::quiet_NaN();
                        }
                        h->lastRangeS = now;
                    }
                    // Project measured bearing + laser range to geodetic lat/lon/height
                    const double mBody[3] = {
                        std::cos(c.elevationRad) * std::cos(c.azimuthRad),
                        std::cos(c.elevationRad) * std::sin(c.azimuthRad),
                        -std::sin(c.elevationRad)};
                    double mRay[3];
                    geom::toEcef(own, mBody, mRay);
                    const double estEcef[3] = {
                        own.positionEcef[0] + c.rangeM * mRay[0],
                        own.positionEcef[1] + c.rangeM * mRay[1],
                        own.positionEcef[2] + c.rangeM * mRay[2]};
                    double lat = 0.0, lon = 0.0, hM = 0.0;
                    ecefToGeodetic(estEcef, lat, lon, hM);
                    c.latitudeRad = lat;
                    c.longitudeRad = lon;
                    c.heightM = hM;
                    laserRanged_ = true;
                    lastLaserRangeM_ = c.rangeM;
                } else {
                    clearRange(c, *h);
                }
            } else {
                clearRange(c, *h);
            }
        };

        std::uint32_t ids[512];
        const sim::VehicleState* targets[512];
        const std::size_t nTargets = scene.targets(ids, targets, 512);
        for (std::size_t k = 0; k < nTargets; ++k) {
            if (!targets[k]) continue;
            const Role role = scene.role(ids[k]);
            if (role == Role::Debris) continue;
            if (uvOnly_ && role != Role::Weapon) continue; // Solar-blind UV sensors see rocket plumes only
            if (role == Role::Weapon && (targets[k]->crashed || targets[k]->diverged)) continue;
            const bool burning = (role == Role::Weapon) ? scene.weaponBurning(ids[k]) : false;
            evaluateCandidate(ids[k], *targets[k], role, burning, false, 0.0);
        }
        for (const Decoy& flare : scene.flares()) {
            if (flare.kind != Decoy::Kind::Flare || !(flare.intensityWSr > 0.0)) continue;
            // CMDS-integrated continuous all-round MLD/MAW/DAS blanks own-ship pyrotechnic flare ejections.
            if (allRound_ && continuous_ && ownId != 0 && flare.owner == ownId) continue;
            evaluateCandidate(flare.id, flare.state, Role::Debris, false, true, flare.intensityWSr);
        }

        // Prune aged contacts
        held_.erase(std::remove_if(held_.begin(), held_.end(),
                                   [&](const Held& h) { return now - h.contact.timeS > memoryS_; }),
                    held_.end());

        // Track-loss check
        if (mode_ == Mode::Track && !trackedSeenThisStep && now - lastTrackSeenS_ > memoryS_) {
            mode_ = Mode::Idle;
            followContact_ = 0;
            trackedLocalId_ = 0;
            cueActive_ = false;
            laserActive_ = false;
            laserRanged_ = false;
            hasLaserSpot_ = false;
            lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();
            finished_ = Reason::ContactLost;
        }
    }

    void idle(double now) override {
        stop(now);
        held_.clear();
    }

    bool laserSpot(LaserSpot& out) const override {
        if (!hasLaserSpot_) return false;
        out = activeSpot_;
        return true;
    }

    void contacts(std::vector<Contact>& out) const override {
        for (const Held& h : held_) out.push_back(h.contact);
    }

    void report(std::vector<PayloadValue>& out) const override {
        double warnings = 0.0;
        for (const Held& h : held_) warnings += h.contact.warning ? 1.0 : 0.0;
        out.push_back({"contacts", static_cast<double>(held_.size()), ""});
        out.push_back({"warnings", warnings, ""});
        out.push_back({"searching", (continuous_ || mode_ == Mode::Search) ? 1.0 : 0.0, ""});
        out.push_back({"tracking", (mode_ == Mode::Track) ? 1.0 : 0.0, ""});
        out.push_back({"laser_capable", laserCapable_ ? 1.0 : 0.0, ""});
        out.push_back({"laser_active", laserActive_ ? 1.0 : 0.0, ""});
        out.push_back({"laser_designating", hasLaserSpot_ ? 1.0 : 0.0, ""});
        out.push_back({"laser_prf_code", static_cast<double>(laserPrfCode_), ""});
        out.push_back({"laser_ranged", laserRanged_ ? 1.0 : 0.0, ""});
        out.push_back({"laser_range", laserRanged_ ? lastLaserRangeM_ : std::numeric_limits<double>::quiet_NaN(), "m"});
        out.push_back({"wavelength_min", bandMinUm_, "um"});
        out.push_back({"wavelength_max", bandMaxUm_, "um"});
        out.push_back({"nei", neiWm2_, "W/m^2"});
    }

private:
    enum class Mode : std::uint8_t { Idle, Search, Track };

    struct Held {
        Contact contact;
        std::uint32_t entity = 0;
        double measuredS = -std::numeric_limits<double>::infinity();
        double lastRangeS = std::numeric_limits<double>::quiet_NaN();
        double sigmaEff = 0.0;
        double azErr = 0.0;
        double elErr = 0.0;
        bool threatLatched = false;
    };

    static void clearRange(Contact& c, Held& h) noexcept {
        c.rangeM = std::numeric_limits<double>::quiet_NaN();
        c.rangeRateMs = std::numeric_limits<double>::quiet_NaN();
        c.latitudeRad = std::numeric_limits<double>::quiet_NaN();
        c.longitudeRad = std::numeric_limits<double>::quiet_NaN();
        c.heightM = std::numeric_limits<double>::quiet_NaN();
        h.lastRangeS = std::numeric_limits<double>::quiet_NaN();
    }

    Held* findHeld(std::uint32_t entity) noexcept {
        for (Held& h : held_)
            if (h.entity == entity) return &h;
        return nullptr;
    }

    Held* createHeld(std::uint32_t entity, double now) {
        if (held_.size() >= kMaxContacts) return nullptr;
        Held h;
        h.entity = entity;
        h.sigmaEff = angleSigmaRad_;
        h.contact.id = ++serial_;
        h.contact.kind = ContactKind::Infrared;
        h.contact.mode = EmitterMode::Unknown;
        h.contact.firstTimeS = now;
        h.contact.timeS = now;
        h.contact.truth = entity;
        held_.push_back(h);
        return &held_.back();
    }

    double bandMinUm_ = 3.0;
    double bandMaxUm_ = 5.0;
    double neiWm2_ = 2.0e-11;
    double detectionSnr_ = 6.0;
    double lookdownFactor_ = 1.8;
    double azLimitRad_ = 60.0 * kDeg;
    double elMinRad_ = -20.0 * kDeg;
    double elMaxRad_ = 60.0 * kDeg;
    double angleSigmaRad_ = 0.8 * kMrad;
    double angleFloorRad_ = 0.25 * kMrad;
    double measureS_ = 0.25;
    double memoryS_ = 3.0;
    bool allRound_ = false;
    bool continuous_ = false;
    bool uvOnly_ = false;
    bool laserCapable_ = false;
    double laserWavelengthUm_ = 1.064;
    double laserPeakPowerW_ = 4.0e5;
    double laserApertureM_ = 0.10;
    double laserNepW_ = 2.5e-9;
    double laserMaxRangeM_ = 18000.0;
    double laserRangeSigmaM_ = 3.0;

    Mode mode_ = Mode::Idle;
    Reason finished_ = Reason::None;
    double startS_ = 0.0;
    double lastS_ = 0.0;
    double durationS_ = std::numeric_limits<double>::quiet_NaN();
    double searchAzCentreRad_ = 0.0;
    double searchElCentreRad_ = 0.0;
    double searchAzHalfRad_ = 60.0 * kDeg;
    double searchElHalfRad_ = 30.0 * kDeg;
    std::uint64_t followContact_ = 0;
    std::uint64_t trackedLocalId_ = 0;
    bool cueActive_ = false;
    double cueAzRad_ = 0.0;
    double cueElRad_ = 0.0;
    double lastTrackSeenS_ = 0.0;
    bool laserActive_ = false;
    bool laserRanged_ = false;
    bool hasLaserSpot_ = false;
    std::uint16_t defaultLaserPrfCode_ = 1688;
    std::uint16_t laserPrfCode_ = 1688;
    LaserSpot activeSpot_{};
    double lastLaserRangeM_ = std::numeric_limits<double>::quiet_NaN();

    std::vector<Held> held_;
    std::uint64_t serial_ = 0;
};

} // namespace

double planckBandFraction(double temperatureK, double lowUm, double highUm) noexcept {
    if (!std::isfinite(temperatureK) || !(temperatureK > 0.0) ||
        !std::isfinite(lowUm) || !std::isfinite(highUm) || !(lowUm > 0.0) || !(highUm > lowUm)) {
        return 0.0;
    }
    const double lower = std::min(80.0, kSecondRadiationC2 / (highUm * 1e-6 * temperatureK));
    const double upper = std::min(80.0, kSecondRadiationC2 / (lowUm * 1e-6 * temperatureK));
    if (!(upper > lower)) return 0.0;

    // 15 / pi^4 normalization constant for dimensionless Planck integral int_0^inf x^3/(e^x - 1) dx = pi^4 / 15.
    constexpr double kNorm = 0.15398973382026502784; // 15 / pi^4

    // 8-point Gauss-Legendre quadrature over [a, b] for small x (< 2.0): analytic integrand has poles at +-2*pi*i,
    // so 8-point GL achieves < 1e-14 accuracy with zero cancellation even on narrow high-temperature bands.
    auto glIntegrate = [](double a, double b) noexcept -> double {
        static constexpr double kNodes[4] = {
            0.18343464249564980494, 0.52553240991632898582,
            0.79666647741362673959, 0.96028985649753623168};
        static constexpr double kWeights[4] = {
            0.36268378337836198297, 0.31370664587788728734,
            0.22238103445337447054, 0.10122853629037625915};
        const double mid = 0.5 * (a + b);
        const double half = 0.5 * (b - a);
        double sum = 0.0;
        for (int i = 0; i < 4; ++i) {
            const double dx = half * kNodes[i];
            const double xp = mid + dx;
            const double xm = mid - dx;
            const double fp = (xp > 0.0) ? ((xp * xp * xp) / std::expm1(xp)) : 0.0;
            const double fm = (xm > 0.0) ? ((xm * xm * xm) / std::expm1(xm)) : 0.0;
            sum += kWeights[i] * (fp + fm);
        }
        return sum * half * kNorm;
    };

    // Widger & Woodall (1976) exact Bose-Einstein tail series for x >= 2.0:
    //   F_tail(x) = (15/pi^4) * sum_{n=1..inf} exp(-n*x) * (x^3/n + 3*x^2/n^2 + 6*x/n^3 + 6/n^4)
    // Uses a single std::exp(-x) and converges to < 1e-13 in 2..16 terms (15x-60x faster than Simpson).
    auto tailFraction = [](double x) noexcept -> double {
        if (x >= 80.0) return 0.0;
        const double e1 = std::exp(-x);
        const double x2 = x * x;
        const double x3 = x2 * x;
        double en = e1;
        double sum = 0.0;
        for (int n = 1; n <= 16; ++n) {
            const double invN = 1.0 / static_cast<double>(n);
            const double invN2 = invN * invN;
            const double poly = x3 * invN + 3.0 * x2 * invN2 + 6.0 * x * invN2 * invN + 6.0 * invN2 * invN2;
            const double term = en * poly;
            sum += term;
            if (term <= 1e-14 * sum) break;
            en *= e1;
        }
        return kNorm * sum;
    };

    double fraction = 0.0;
    if (upper <= 2.0) {
        fraction = glIntegrate(lower, upper);
    } else if (lower >= 2.0) {
        fraction = tailFraction(lower) - tailFraction(upper);
    } else {
        fraction = glIntegrate(lower, 2.0) + (tailFraction(2.0) - tailFraction(upper));
    }
    return std::isfinite(fraction) ? std::clamp(fraction, 0.0, 1.0) : 0.0;
}

double isaTemperatureK(double altitudeM, double seaLevelK) noexcept {
    const double sl = (std::isfinite(seaLevelK) && seaLevelK > 150.0) ? seaLevelK : 288.15;
    const double h = std::clamp(std::isfinite(altitudeM) ? altitudeM : 0.0, 0.0, 51000.0);
    const double tropopauseK = std::max(180.0, sl - 0.0065 * 11000.0);
    if (h <= 11000.0) return std::max(tropopauseK, sl - 0.0065 * h);
    if (h <= 20000.0) return tropopauseK;
    if (h <= 32000.0) return tropopauseK + 0.0010 * (h - 20000.0);
    if (h <= 47000.0) return (tropopauseK + 12.0) + 0.0028 * (h - 32000.0);
    return tropopauseK + 54.0;
}

double kineticSkinTemperatureK(double ambientK, double mach, double recoveryFactor) noexcept {
    if (!std::isfinite(ambientK) || !(ambientK > 0.0)) return 0.0;
    const double m = std::max(0.0, std::isfinite(mach) ? mach : 0.0);
    const double r = std::clamp(std::isfinite(recoveryFactor) ? recoveryFactor : 0.85, 0.0, 1.0);
    return ambientK * (1.0 + r * 0.2 * m * m);
}

double aeroDomeSelfRadianceWm2Sr(double mach, double altitudeMslM, double lowUm, double highUm,
                                 double ambientSeaLevelK) noexcept {
    if (!std::isfinite(mach) || !(mach > 0.0) || !std::isfinite(lowUm) || !std::isfinite(highUm) ||
        !(highUm > lowUm) || !(lowUm > 0.0) || highUm < 0.4) {
        return 0.0;
    }
    const double ambK = isaTemperatureK(altitudeMslM, ambientSeaLevelK);
    const double domeK = kineticSkinTemperatureK(ambK, mach, 0.85);
    constexpr double kRefDomeK = 310.0; // Subsonic/ambient window floor (no aero-heating veil below 37 deg C)
    if (!(domeK > kRefDomeK)) return 0.0;

    // Temperature-dependent IR window/dome emissivity (Harris, Materials for Infrared Windows and Domes,
    // SPIE Press 1999; Klein SPIE 1993): sapphire multiphonon absorption rises sharply above 400 K in MWIR;
    // ZnS/Ge windows exhibit higher thermal self-emission in LWIR.
    const double midUm = 0.5 * (lowUm + highUm);
    const double dT = domeK - kRefDomeK;
    double eps = 0.0;
    if (midUm <= 2.2) {
        eps = std::clamp(0.015 * std::exp(0.0035 * dT), 0.015, 0.30);
    } else if (midUm <= 6.5) {
        eps = std::clamp(0.025 * std::exp(0.0048 * dT), 0.025, 0.45);
    } else {
        eps = std::clamp(0.035 * std::exp(0.0052 * dT), 0.035, 0.55);
    }
    const double radDome = std::pow(domeK, 4) * planckBandFraction(domeK, lowUm, highUm);
    const double radRef = std::pow(kRefDomeK, 4) * planckBandFraction(kRefDomeK, lowUm, highUm);
    const double excess = (eps * kStefanBoltzmann / kPi) * std::max(0.0, radDome - radRef);
    return (std::isfinite(excess) && excess > 0.0) ? excess : 0.0;
}

double aeroDomeNoiseFactor(double mach, double altitudeMslM, double lowUm, double highUm,
                           double ambientSeaLevelK) noexcept {
    const double domeRad = aeroDomeSelfRadianceWm2Sr(mach, altitudeMslM, lowUm, highUm, ambientSeaLevelK);
    if (!(domeRad > 0.0)) return 1.0;
    // Background-Limited Infrared Photodetector (BLIP) photon shot-noise scaling:
    // NEI_eff / NEI_0 = sqrt(1 + L_dome / L_sky_ref), where L_sky_ref is nominal 260 K sky/window background.
    const double midUm = 0.5 * (lowUm + highUm);
    const double skyFloor = (midUm <= 2.2) ? 0.02 : ((midUm <= 6.5) ? 0.05 : 2.0);
    const double skyRef = std::max(
        skyFloor, (kStefanBoltzmann / kPi) * std::pow(260.0, 4) * planckBandFraction(260.0, lowUm, highUm));
    const double factor = std::sqrt(1.0 + domeRad / skyRef);
    return (std::isfinite(factor) && factor >= 1.0) ? factor : 1.0;
}

double weatherOpticalTransmittance(double rangeM, double hSensorM, double hTargetM,
                                   const sim::EnvironmentState& env,
                                   double lowUm, double highUm) noexcept {
    if (!std::isfinite(rangeM) || !(rangeM > 0.0)) return 1.0;
    const double cover = std::clamp(std::isfinite(env.cloudCover) ? env.cloudCover : 0.0, 0.0, 1.0);
    const double precip = std::clamp(std::isfinite(env.precipitation) ? env.precipitation : 0.0, 0.0, 1.0);
    if (cover <= 0.0 && precip <= 0.0) return 1.0;

    const double rKm = rangeM * 1e-3;
    const double midUm = (std::isfinite(lowUm) && std::isfinite(highUm) && highUm >= lowUm && lowUm > 0.0)
                             ? 0.5 * (lowUm + highUm)
                             : 4.0;
    const double cloudBase = std::isfinite(env.cloudBaseM) ? env.cloudBaseM : 2000.0;
    const double sinElAbs = std::clamp(std::abs(hTargetM - hSensorM) / std::max(rangeM, 1.0), 0.0, 1.0);
    double tau = 1.0;
    if (cover > 0.0) {
        const double frac = cloudSlabFraction(hSensorM, hTargetM, cloudBase, cloudBase + 1500.0);
        tau *= cloudLayerTransmittance(cover, frac * rKm, sinElAbs, midUm);
    }
    if (precip > 0.0) {
        const double wetFrac = cloudSlabFraction(hSensorM, hTargetM, -500.0, cloudBase + 1500.0);
        tau *= std::exp(-std::min(wetFrac * rainExtinctionKm(precip) * rKm, 80.0));
    }
    return std::clamp(tau, 0.0, 1.0);
}

bool sunDirectionEcef(double utcEpochSeconds, double outDir[3]) noexcept {
    if (!outDir || !std::isfinite(utcEpochSeconds) || !(utcEpochSeconds > 0.0)) return false;
    // Lock-free O(1) Howard Hinnant Gregorian civil-from-days calendar decomposition (exact match to gmtime).
    const double secFloor = std::floor(utcEpochSeconds);
    const std::int64_t totalSec = static_cast<std::int64_t>(secFloor);
    std::int64_t days = totalSec / 86400;
    std::int64_t secOfDay = totalSec % 86400;
    if (secOfDay < 0) {
        secOfDay += 86400;
        --days;
    }
    const std::int64_t z = days + 719468;
    const std::int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const std::int64_t doe = z - era * 146097;
    const std::int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const std::int64_t y = yoe + era * 400;
    const std::int64_t doyMar = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const std::int64_t mp = (5 * doyMar + 2) / 153;
    const std::int64_t m = mp + (mp < 10 ? 3 : -9);
    const std::int64_t civilYear = y + (m <= 2 ? 1 : 0);
    const bool isLeap = (civilYear % 4 == 0 && (civilYear % 100 != 0 || civilYear % 400 == 0));
    const int dayOfYear = (doyMar < 306)
                              ? static_cast<int>(doyMar + (isLeap ? 61 : 60))
                              : static_cast<int>(doyMar - 305);
    const double fracSec = utcEpochSeconds - secFloor;
    const double utcHours = (static_cast<double>(secOfDay) + fracSec) / 3600.0;
    // Spencer (1971) / NOAA Global Monitoring Laboratory solar ephemeris with Equation of Time (+/-16.4 min = +/-4.1 deg).
    const double gamma = (2.0 * kPi / 365.0) * (static_cast<double>(dayOfYear - 1) + (utcHours - 12.0) / 24.0);
    const double decl = 0.006918 - 0.399912 * std::cos(gamma) + 0.070257 * std::sin(gamma)
                        - 0.006758 * std::cos(2.0 * gamma) + 0.000907 * std::sin(2.0 * gamma)
                        - 0.002697 * std::cos(3.0 * gamma) + 0.001480 * std::sin(3.0 * gamma);
    const double eqTimeMin = 229.18 * (0.000075 + 0.001868 * std::cos(gamma) - 0.032077 * std::sin(gamma)
                                       - 0.014615 * std::cos(2.0 * gamma) - 0.040849 * std::sin(2.0 * gamma));
    const double subsolarLon = (180.0 - 15.0 * utcHours - 0.25 * eqTimeMin) * kDeg;
    outDir[0] = std::cos(decl) * std::cos(subsolarLon);
    outDir[1] = std::cos(decl) * std::sin(subsolarLon);
    outDir[2] = std::sin(decl);
    return true;
}

double solarPathTransmittance(double sensorAltM, double sunSinElevation,
                              double lowUm, double highUm,
                              const sim::EnvironmentState& env) noexcept {
    if (!std::isfinite(sunSinElevation) || sunSinElevation <= -0.02) return 0.0;
    if (highUm < 0.4) return 0.0; // Stratospheric ozone blocks solar UV-C completely (solar-blind band).
    const double sinEl = std::max(sunSinElevation, 0.03);
    const double airmass = std::min(1.0 / sinEl, 25.0);
    const double rho = envDensityRatio(sensorAltM, env);
    const double midUm = 0.5 * (lowUm + highUm);
    const double kClear = (midUm <= 2.2) ? 0.14 : ((midUm <= 6.5) ? 0.18 : 0.22);
    double tau = std::exp(-std::min(kClear * airmass * rho, 40.0));

    // Cloud & precipitation attenuation ONLY for the cloud/rain slab lying ABOVE the sensor.
    const double cover = std::clamp(std::isfinite(env.cloudCover) ? env.cloudCover : 0.0, 0.0, 1.0);
    const double precip = std::clamp(std::isfinite(env.precipitation) ? env.precipitation : 0.0, 0.0, 1.0);
    const double cloudBase = std::isfinite(env.cloudBaseM) ? env.cloudBaseM : 2000.0;
    const double cloudTop = cloudBase + 1500.0;
    if (cover > 0.0 && sensorAltM < cloudTop) {
        const double verticalCloudM = cloudTop - std::max(sensorAltM, cloudBase);
        const double slantCloudKm = (verticalCloudM * 1e-3) / std::max(sinEl, 0.08);
        tau *= cloudLayerTransmittance(cover, slantCloudKm, sinEl, midUm);
    }
    if (precip > 0.0 && sensorAltM < cloudTop) {
        const double verticalWetM = cloudTop - std::max(sensorAltM, -500.0);
        const double slantWetKm = (verticalWetM * 1e-3) / std::max(sinEl, 0.08);
        tau *= std::exp(-std::min(rainExtinctionKm(precip) * slantWetKm, 80.0));
    }
    return std::clamp(tau, 0.0, 1.0);
}

double solarGlareNoiseFactor(const double losEcef[3], const double sensorUpEcef[3],
                             double sensorAltM, double lowUm, double highUm,
                             const sim::EnvironmentState& env, double simTimeS) noexcept {
    if (!losEcef || !sensorUpEcef || highUm < 0.4) return 1.0;
    if (!std::isfinite(env.epochUtcSeconds) || !(env.epochUtcSeconds > 0.0)) return 1.0;
    double sunDir[3] = {};
    const double utcNow = env.epochUtcSeconds + (std::isfinite(simTimeS) ? simTimeS : 0.0);
    if (!sunDirectionEcef(utcNow, sunDir)) return 1.0;
    const double sunSinEl = geom::dot3(sunDir, sensorUpEcef);
    if (sunSinEl <= -0.02) return 1.0;

    const double cosSep = std::clamp(geom::dot3(losEcef, sunDir), -1.0, 1.0);
    constexpr double kMaxGlareRad = 18.0 * kDeg;
    if (cosSep <= std::cos(kMaxGlareRad)) return 1.0;

    const double tauSun = solarPathTransmittance(sensorAltM, sunSinEl, lowUm, highUm, env);
    return solarGlareFromPrecomputed(losEcef, sunDir, tauSun, lowUm, highUm);
}

double atmosphericTransmittance(double rangeM, double hSensorM, double hTargetM,
                                double lowUm, double highUm,
                                const sim::EnvironmentState& env) noexcept {
    if (!std::isfinite(rangeM) || !(rangeM >= 0.0)) return 0.0;
    if (rangeM <= 0.0) return 1.0;
    const double rKm = rangeM * 1e-3;
    const double midUm = 0.5 * (lowUm + highUm);
    const double humidity = std::clamp(std::isfinite(env.humidity) ? env.humidity : 0.0, 0.0, 1.0);
    const double visKm = std::max(0.2, (std::isfinite(env.visibilityM) && env.visibilityM > 0.0) ? env.visibilityM * 1e-3 : 50.0);
    const double rhoFactor = slantDensityRatio(hSensorM, hTargetM, env);

    // Kruse (1962) / Koschmieder visibility aerosol extinction at wavelength midUm (km^-1)
    const double q = (visKm > 50.0) ? 1.6 : ((visKm > 6.0) ? 1.3 : 0.585 * std::cbrt(visKm));
    const double alphaVisKm = (3.912 / visKm) * std::pow(0.55 / std::max(midUm, 0.25), q);

    double alphaClearKm = 0.0;
    if (highUm < 0.4) {
        // Solar-blind UV: strong ozone & Rayleigh extinction
        alphaClearKm = (0.45 + 0.25 * alphaVisKm) * rhoFactor;
    } else if (midUm <= 2.2) {
        // Near-IR laser window (1.064 um / 1.54 um): aerosol-dominated Kruse law + mild molecular
        alphaClearKm = (alphaVisKm + 0.02 * humidity) * std::max(0.15, rhoFactor);
    } else if (midUm <= 6.5) {
        // MWIR (3-5 um): LOWTRAN clear-air H2O/CO2 + aerosol scaled by altitude density
        alphaClearKm = (0.055 + 0.085 * humidity + 0.20 * alphaVisKm) * rhoFactor;
    } else {
        // LWIR (8-12 um) or dual-band (3-12 um): H2O continuum + aerosol scaled by altitude density
        alphaClearKm = (0.070 + 0.130 * humidity + 0.12 * alphaVisKm) * rhoFactor;
    }

    double tau = std::exp(-std::min(alphaClearKm * rKm, 80.0));

    // Lund & Shanklin CFLOS + Mie wavelength-dependent cloud transmittance & Marshall-Palmer rain extinction.
    const double cover = std::clamp(std::isfinite(env.cloudCover) ? env.cloudCover : 0.0, 0.0, 1.0);
    if (cover > 0.0) {
        const double cloudBase = std::isfinite(env.cloudBaseM) ? env.cloudBaseM : 2000.0;
        const double frac = cloudSlabFraction(hSensorM, hTargetM, cloudBase, cloudBase + 1500.0);
        const double sinElAbs = std::clamp(std::abs(hTargetM - hSensorM) / std::max(rangeM, 1.0), 0.0, 1.0);
        tau *= cloudLayerTransmittance(cover, frac * rKm, sinElAbs, midUm);
    }

    const double precip = std::clamp(std::isfinite(env.precipitation) ? env.precipitation : 0.0, 0.0, 1.0);
    if (precip > 0.0) {
        const double wetTop = (std::isfinite(env.cloudBaseM) ? env.cloudBaseM : 2000.0) + 1500.0;
        const double wetFrac = cloudSlabFraction(hSensorM, hTargetM, -500.0, wetTop);
        tau *= std::exp(-std::min(wetFrac * rainExtinctionKm(precip) * rKm, 80.0));
    }

    return std::clamp(tau, 0.0, 1.0);
}

double targetRadiantIntensityWSr(const sim::VehicleState& target, Role role, bool weaponBurning,
                                 const double sensorPosEcef[3], double lowUm, double highUm,
                                 double extentRmsM, double ambientSeaLevelK) noexcept {
    if (!(highUm > lowUm) || !(lowUm > 0.0)) return 0.0;
    const bool uvBand = (highUm < 0.4);
    const double ambK = isaTemperatureK(target.altitudeMslM, ambientSeaLevelK);
    const double skinK = kineticSkinTemperatureK(ambK, target.mach, 0.85);

    if (role == Role::Weapon) {
        double intensity = 0.0;
        // Scale solid-rocket motor plume and body skin area physically with weapon scale (extentRmsM),
        // matching 1.0x reference at extentRmsM = 1.0 m (SRAAM/MRAAM class).
        const double missileScale = (std::isfinite(extentRmsM) && extentRmsM > 0.2)
                                        ? std::pow(std::clamp(extentRmsM, 0.4, 2.5), 1.5)
                                        : 1.0;
        if (weaponBurning) {
            if (uvBand) {
                // Solid-rocket motor plume UV chemiluminescence (solar-blind 0.25-0.28 um)
                intensity += 75.0 * missileScale;
            } else {
                // Hot solid-rocket motor plume (~2200 K, Hudson 1969 / Mahulikar et al. 2007)
                const double fPlume = planckBandFraction(2200.0, lowUm, highUm);
                intensity += 18000.0 * missileScale * fPlume;
            }
        }
        if (!uvBand) {
            // Aerodynamic kinetic-heating missile body contrast scaled by missile size
            const double areaM2 = (std::isfinite(extentRmsM) && extentRmsM > 0.2)
                                      ? std::clamp(0.35 * extentRmsM * extentRmsM, 0.08, 1.5)
                                      : 0.35;
            const double radSkin = std::pow(skinK, 4) * planckBandFraction(skinK, lowUm, highUm);
            const double radAmb = std::pow(ambK, 4) * planckBandFraction(ambK, lowUm, highUm);
            intensity += (0.85 * areaM2 * kStefanBoltzmann / kPi) * std::max(0.0, radSkin - radAmb);
        }
        return std::max(0.0, intensity);
    }

    // Aircraft: negligible solar-blind UV emission
    if (uvBand) return 0.0;

    // Ground military vehicle / SAM battery (SurfaceUnitModel: onGround, low speed, zero aircraft thrust/prop RPM):
    // Model realistic chassis solar/electronics/engine-deck thermal contrast (deltaT ~ 14 K) plus compact
    // diesel generator / APU exhaust grille (435 K, ~0.16 m^2) rather than an aircraft turbofan jet plume!
    bool anyAircraftEngineRunning = false;
    const int checkEngines = std::clamp(std::max(1, target.engineCount), 1, sim::VehicleState::kMaxEngines);
    for (int e = 0; e < checkEngines; ++e) {
        if ((std::isfinite(target.thrustN[e]) && target.thrustN[e] > 10.0) ||
            (std::isfinite(target.engineRpm[e]) && target.engineRpm[e] > 1.0)) {
            anyAircraftEngineRunning = true;
            break;
        }
    }
    const bool isGroundSurfaceUnit =
        target.onGround && target.airspeedTrueMs < 25.0 && !anyAircraftEngineRunning;
    if (isGroundSurfaceUnit) {
        // Three-zone ground military vehicle thermal contrast (Jacobs, SPIE Thermal IR Characterization of Ground Targets):
        // 1) Painted steel hull near ambient (solar/residual deltaT ~ 3.5 K operational, 1.0 K destroyed)
        // 2) Hot engine deck / radar transmitter electronics cabinet (~18 K contrast over ~8% of extent^2)
        // 3) Compact diesel generator / APU exhaust grille (~425 K over ~0.06 m^2)
        // Gives ~8-11 W/sr MWIR (3-5 um) and ~60-80 W/sr LWIR (8-12 um) for a SAM launcher/radar truck.
        const double extent = (std::isfinite(extentRmsM) && extentRmsM > 0.5) ? extentRmsM : 5.5;
        const double hullAreaM2 = std::clamp(0.55 * extent * extent, 8.0, 28.0);
        const double radAmb = std::pow(ambK, 4) * planckBandFraction(ambK, lowUm, highUm);
        const double tHullK = ambK + (target.crashed ? 1.0 : 3.5);
        const double radHull = std::pow(tHullK, 4) * planckBandFraction(tHullK, lowUm, highUm);
        double iGround = (0.90 * hullAreaM2 * kStefanBoltzmann / kPi) * std::max(0.0, radHull - radAmb);
        if (!target.crashed) {
            const double hotBayAreaM2 = std::clamp(0.08 * extent * extent, 1.5, 4.0);
            const double tBayK = ambK + 18.0;
            const double radBay = std::pow(tBayK, 4) * planckBandFraction(tBayK, lowUm, highUm);
            iGround += (0.90 * hotBayAreaM2 * kStefanBoltzmann / kPi) * std::max(0.0, radBay - radAmb);

            constexpr double kDieselAreaM2 = 0.06;
            constexpr double kDieselTempK = 425.0;
            const double radExh = std::pow(kDieselTempK, 4) * planckBandFraction(kDieselTempK, lowUm, highUm);
            iGround += (0.90 * kDieselAreaM2 * kStefanBoltzmann / kPi) * std::max(0.0, radExh - radAmb);
        }
        return std::max(0.0, iGround);
    }

    // 1) Aerodynamic kinetic-heating airframe skin contrast
    const double extent = (std::isfinite(extentRmsM) && extentRmsM > 0.5) ? extentRmsM : 5.0;
    const double projAreaM2 = std::clamp(1.2 * extent * extent, 5.0, 90.0);
    const double radSkin = std::pow(skinK, 4) * planckBandFraction(skinK, lowUm, highUm);
    const double radAmb = std::pow(ambK, 4) * planckBandFraction(ambK, lowUm, highUm);
    const double iSkin = (0.85 * projAreaM2 * kStefanBoltzmann / kPi) * std::max(0.0, radSkin - radAmb);

    // 2) Aspect-dependent hot exhaust cavity + gas plume scaled by actual propulsion regime
    //    (Hudson, Infrared System Engineering 1969; Mahulikar et al., Prog. Aerospace Sci. 2007).
    double tToS[3] = {
        sensorPosEcef[0] - target.positionEcef[0],
        sensorPosEcef[1] - target.positionEcef[1],
        sensorPosEcef[2] - target.positionEcef[2]};
    const double dNorm = geom::norm3(tToS);
    double cosTail = 0.0;
    if (dNorm > 1e-6) {
        // Target forward body x-axis in ECEF is column 0 of rotationBodyToEcef
        const double fwd[3] = {
            target.rotationBodyToEcef[0],
            target.rotationBodyToEcef[3],
            target.rotationBodyToEcef[6]};
        cosTail = std::clamp(-(tToS[0] * fwd[0] + tToS[1] * fwd[1] + tToS[2] * fwd[2]) / dNorm, -1.0, 1.0);
    }
    const double tailFrac = 0.5 * (1.0 + cosTail); // 0 = head-on, 0.5 = beam, 1 = tail-on
    const double visNozzle = 0.04 + 0.96 * tailFrac * tailFrac;
    const double visPlume = 0.25 + 0.75 * std::sqrt(std::max(0.0, 1.0 - 0.5 * (1.0 - cosTail) * (1.0 - cosTail)));

    const int totalEngines = std::max(1, target.engineCount);
    const int sampleEngines = std::clamp(totalEngines, 1, sim::VehicleState::kMaxEngines);
    const double engineScale = static_cast<double>(totalEngines) / static_cast<double>(sampleEngines);

    double iNozzle = 0.0;
    double iPlume = 0.0;
    double prevTNoz = -1.0, prevNozRad = 0.0;
    double prevTPlume = -1.0, prevPlumeScale = 0.0;
    for (int e = 0; e < sampleEngines; ++e) {
        const double thr = std::max(0.15, std::clamp(target.throttlePosition[e], 0.0, 1.0));
        const double ab = std::clamp(target.afterburner[e], 0.0, 1.0);
        const double rpm = std::isfinite(target.engineRpm[e]) ? target.engineRpm[e] : 0.0;
        const double n2 = std::isfinite(target.engineN2[e]) ? target.engineN2[e] : 0.0;
        const double thrustN = (std::isfinite(target.thrustN[e]) && target.thrustN[e] > 0.0) ? target.thrustN[e] : 0.0;
        const double nozPos = std::clamp(std::isfinite(target.nozzlePosition[e]) ? target.nozzlePosition[e] : ab, 0.0, 1.0);

        double areaNozM2 = 0.0;
        double tNozzleK = 520.0;
        double tPlumeK = 850.0;
        double plumeRadiantWSr = 0.0;

        if (rpm > 1.0 && n2 <= 1.0) {
            // Piston / reciprocating propeller engine: small shielded exhaust stack, minimal hot gas plume
            areaNozM2 = 0.008;
            tNozzleK = 500.0 + 140.0 * thr;
            tPlumeK = 580.0;
            plumeRadiantWSr = 18.0 * thr;
        } else if (rpm > 1.0 && n2 > 1.0) {
            // Turboprop / turboshaft: cooler compact turbine exhaust duct (e.g. C-130J, MQ-9, UH-60)
            areaNozM2 = 0.10;
            tNozzleK = 480.0 + 230.0 * thr;
            tPlumeK = 680.0;
            plumeRadiantWSr = 160.0 * thr;
        } else {
            // Turbofan / turbojet: nozzle exit area scales from live thrust or airframe scale, plus AB nozzle opening
            const double baseArea = (thrustN > 500.0)
                                        ? std::clamp(thrustN / (1.8e5 * (1.0 + 0.55 * ab)), 0.14, 0.55)
                                        : std::clamp(0.018 * extent * extent / std::sqrt(static_cast<double>(totalEngines)), 0.15, 0.55);
            areaNozM2 = baseArea * (1.0 + 0.35 * nozPos);
            tNozzleK = 520.0 + 380.0 * thr + 240.0 * ab;
            tPlumeK = 850.0 + 950.0 * ab;
            // CO2/H2O exhaust plume scales with live thrust thermal power (Mahulikar et al. 2007) when available
            plumeRadiantWSr = (thrustN > 500.0)
                                  ? ((thrustN * 1e-3) * (14.0 + 48.0 * ab))
                                  : ((areaNozM2 / 0.45) * (950.0 * thr + 6200.0 * ab));
        }

        if (tNozzleK != prevTNoz) {
            prevTNoz = tNozzleK;
            prevNozRad = std::pow(tNozzleK, 4) * planckBandFraction(tNozzleK, lowUm, highUm);
        }
        iNozzle += engineScale * visNozzle * (0.90 * areaNozM2 * kStefanBoltzmann / kPi) * prevNozRad;

        if (tPlumeK != prevTPlume) {
            prevTPlume = tPlumeK;
            const double fPlumeMwir = planckBandFraction(tPlumeK, std::max(lowUm, 2.7), std::min(highUm, 5.2));
            const double fPlumeLwir = planckBandFraction(tPlumeK, std::max(lowUm, 7.5), std::min(highUm, 13.0));
            prevPlumeScale = fPlumeMwir + 0.25 * fPlumeLwir;
        }
        iPlume += engineScale * visPlume * plumeRadiantWSr * prevPlumeScale;
    }

    return std::max(0.0, iSkin + iNozzle + iPlume);
}

double laserReturnSnr(double rangeM, double hSensorM, double hTargetM,
                      double peakPowerW, double apertureDiameterM, double wavelengthUm,
                      double reflectance, double nepW,
                      const sim::EnvironmentState& env) noexcept {
    if (!std::isfinite(rangeM) || !(rangeM > 1.0) || !(peakPowerW > 0.0) ||
        !(apertureDiameterM > 0.0) || !(reflectance > 0.0) || !(nepW > 0.0)) {
        return 0.0;
    }
    const double tau = atmosphericTransmittance(
        rangeM, hSensorM, hTargetM, wavelengthUm, wavelengthUm + 0.02, env);
    const double rxAreaM2 = 0.25 * kPi * apertureDiameterM * apertureDiameterM;
    constexpr double kOpticalEta = 0.50;
    const double prW = (peakPowerW * rxAreaM2 * reflectance * kOpticalEta * tau * tau) /
                       (kPi * rangeM * rangeM);
    const double turbPenalty = (env.turbulence > 0.0 || env.windSpeedMs > 0.5)
                                   ? opticalTurbulenceAlongPath(rangeM, hSensorM, hTargetM, wavelengthUm, env).snrPenaltyFactor
                                   : 1.0;
    const double snr = prW / (nepW * turbPenalty);
    return (std::isfinite(snr) && snr > 0.0) ? snr : 0.0;
}

double hufnagelValleyCn2(double altitudeM, double windSpeedMs, double turbulence01) noexcept {
    const double h = std::isfinite(altitudeM) ? std::clamp(altitudeM, 0.0, 30000.0) : 0.0;
    const double w = (std::isfinite(windSpeedMs) && windSpeedMs > 0.0) ? std::max(21.0, windSpeedMs) : 21.0;
    const double t01 = std::isfinite(turbulence01) ? std::clamp(turbulence01, 0.0, 1.0) : 0.0;
    // Boundary-layer ground turbulence A: quiet ~4.25e-15, HV-5/7 nominal ~1.7e-14 (t01 ~= 0.28),
    // severe midday thermal convection ~1.7e-13 m^-2/3 (Andrews & Phillips Table 12.1).
    const double A = 1.7e-14 * (0.25 + 9.75 * t01 * t01);
    const double hNorm = h * 1.0e-5;
    const double hNorm10 = std::pow(hNorm, 10.0);
    const double jetTerm = 0.00594 * (w / 27.0) * (w / 27.0) * hNorm10 * std::exp(-h / 1000.0);
    const double freeAtmTerm = 2.7e-16 * std::exp(-h / 1500.0);
    const double blTerm = A * std::exp(-h / 100.0);
    return std::max(0.0, jetTerm + freeAtmTerm + blTerm);
}

OpticalTurbulenceMetrics opticalTurbulenceAlongPath(double rangeM, double hSensorM, double hTargetM,
                                                    double wavelengthUm,
                                                    const sim::EnvironmentState& env) noexcept {
    OpticalTurbulenceMetrics out{};
    if (!std::isfinite(rangeM) || !(rangeM > 1.0) || !std::isfinite(wavelengthUm) || !(wavelengthUm > 0.1)) {
        return out;
    }
    const double t01 = std::isfinite(env.turbulence) ? std::clamp(env.turbulence, 0.0, 1.0) : 0.0;
    const double wMs = (std::isfinite(env.windSpeedMs) && env.windSpeedMs > 0.0) ? env.windSpeedMs : 0.0;
    if (!(t01 > 0.0) && !(wMs > 0.5)) {
        return out; // Exact ideal clear/calm defaults for synthetic zero-turbulence tests
    }
    const double h0 = std::isfinite(hSensorM) ? std::max(0.0, hSensorM) : 0.0;
    const double h1 = std::isfinite(hTargetM) ? std::max(0.0, hTargetM) : 0.0;
    const double lambdaM = wavelengthUm * 1.0e-6;
    const double k = (2.0 * kPi) / lambdaM;

    // 3-point Gauss-Legendre quadrature on u in [0, 1] along the slant path.
    static constexpr double kU[3] = {0.11270166537925831, 0.5, 0.88729833462074169};
    static constexpr double kW[3] = {5.0 / 18.0, 8.0 / 18.0, 5.0 / 18.0};
    // Exact once-initialized quadrature weights eliminating 6 std::pow calls per optical path evaluation.
    static const double kWFried[3] = {
        kW[0] * std::pow(1.0 - kU[0], 5.0 / 3.0),
        kW[1] * std::pow(1.0 - kU[1], 5.0 / 3.0),
        kW[2] * std::pow(1.0 - kU[2], 5.0 / 3.0)};
    static const double kWRytov[3] = {
        kW[0] * std::pow(kU[0] * (1.0 - kU[0]), 5.0 / 6.0),
        kW[1] * std::pow(kU[1] * (1.0 - kU[1]), 5.0 / 6.0),
        kW[2] * std::pow(kU[2] * (1.0 - kU[2]), 5.0 / 6.0)};
    double intFried = 0.0;
    double intRytov = 0.0;
    for (int i = 0; i < 3; ++i) {
        const double hu = h0 + (h1 - h0) * kU[i];
        const double cn2 = hufnagelValleyCn2(hu, wMs, t01);
        intFried += cn2 * kWFried[i];
        intRytov += cn2 * kWRytov[i];
    }
    const double friedIntegral = 0.423 * k * k * rangeM * intFried;
    if (friedIntegral > 1e-18 && std::isfinite(friedIntegral)) {
        out.friedR0M = std::clamp(std::pow(friedIntegral, -0.6), 1.0e-3, 1.0e6);
        out.seeingBlurRad = std::clamp(lambdaM / out.friedR0M, 0.0, 5.0e-3);
    }
    // Spherical-wave Rytov variance (Andrews & Phillips Eq. 8.33): 2.25 * B(11/6,11/6) = 0.5006.
    const double rytov = 2.25 * std::pow(k, 7.0 / 6.0) * std::pow(rangeM, 11.0 / 6.0) * intRytov;
    if (rytov > 0.0 && std::isfinite(rytov)) {
        out.rytovVariance = std::min(rytov, 100.0);
        const double r125 = std::pow(out.rytovVariance, 1.2);
        const double term1 = (0.49 * out.rytovVariance) / std::pow(1.0 + 1.11 * r125, 7.0 / 6.0);
        const double term2 = (0.51 * out.rytovVariance) / std::pow(1.0 + 0.69 * r125, 5.0 / 6.0);
        out.scintillationIndex = std::max(0.0, std::exp(std::min(term1 + term2, 4.0)) - 1.0);
        out.snrPenaltyFactor = 1.0 + 0.35 * std::min(out.scintillationIndex, 3.0);
    }
    return out;
}

std::unique_ptr<Model> makeOpticalSensor(const Card& card, std::uint16_t count) {
    return std::make_unique<OpticalSensor>(card, OpticalClassDefaults{}, count);
}

} // namespace fsim::ms::optical
