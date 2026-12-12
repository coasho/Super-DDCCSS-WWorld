#include "simulation/environment/Carrier.h"

#include "foundation/core/Geodesy.h"
#include "foundation/core/Units.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsim::effects {

namespace {

constexpr double kG = 9.80665;
constexpr double kPi = carrier_math::kPi;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kLbsToKg = 0.45359237;

inline std::uint64_t splitMix64(std::uint64_t& x) noexcept {
    std::uint64_t z = (x += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

inline double randUniform01(std::uint64_t& s) noexcept {
    return static_cast<double>(splitMix64(s) >> 11) * (1.0 / 9007199254740992.0);
}

inline double wrapPi(double a) noexcept { return geo::wrapPi(a); }
inline double wrapTwoPi(double a) noexcept { return geo::wrapTwoPi(a); }

inline double dot3(const double a[3], const double b[3]) noexcept {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline double norm3(const double a[3]) noexcept {
    return std::sqrt(dot3(a, a));
}

} // namespace

// ============================================================================
// CarrierFleet
// ============================================================================

void CarrierFleet::seaStateSpectrumParams(int seaState, double& significantWaveHeightM,
                                          double& peakPeriodS) noexcept {
    // NATO STANAG 4194 / Douglas Sea Scale (0..6)
    static constexpr double kHs[7] = {0.0, 0.10, 0.30, 0.88, 1.88, 3.25, 5.00};
    static constexpr double kTp[7] = {6.0, 5.5,  6.5,  7.5,  8.8,  9.7,  12.4};
    const int idx = std::clamp(seaState, 0, 6);
    significantWaveHeightM = kHs[idx];
    peakPeriodS = kTp[idx];
}

namespace {

struct NavalHullParams {
    double displacementTonnes = 100000.0;
    double maxPowerW = 209.0e6;
    double maxSpeedMs = 16.5;       // ~32 kts flank speed
    double gmTransverseM = 2.85;    // metacentric height GM_T (m)
    double rollLeverM = 8.5;        // vertical distance from CB to CG/center of lateral resistance (m)
    double windFrontAreaM2 = 1750.0;// frontal sail area (hull freeboard + island)
    double windSideAreaM2 = 7400.0; // broadside sail area (freeboard + hangar + island)
    double windRollArmM = 14.5;     // vertical wind pressure arm above center of lateral resistance (m)
};

inline NavalHullParams hullParamsFor(const CarrierGeometry& g) noexcept {
    NavalHullParams p{};
    switch (g.carrierClass) {
    case CarrierClass::FordCvn78:
        p.displacementTonnes = 101600.0;
        p.maxPowerW = 224.0e6;
        p.maxSpeedMs = 16.5;
        p.gmTransverseM = 3.05;
        p.windSideAreaM2 = 7200.0;
        break;
    case CarrierClass::NimitzReaganCvn76:
    case CarrierClass::NimitzCvn68:
        p.displacementTonnes = 100000.0;
        p.maxPowerW = 209.0e6;
        p.maxSpeedMs = 16.3;
        p.gmTransverseM = 2.85;
        p.windSideAreaM2 = 7400.0;
        break;
    case CarrierClass::Type003FujianCv18:
        p.displacementTonnes = 85000.0;
        p.maxPowerW = 180.0e6;
        p.maxSpeedMs = 16.0;
        p.gmTransverseM = 2.75;
        p.windFrontAreaM2 = 1620.0;
        p.windSideAreaM2 = 6800.0;
        break;
    case CarrierClass::Type001LiaoningCv16:
    case CarrierClass::Type002ShandongCv17:
        p.displacementTonnes = 65000.0;
        p.maxPowerW = 147.0e6;
        p.maxSpeedMs = 15.5;
        p.gmTransverseM = 2.55;
        p.windFrontAreaM2 = 1450.0;
        p.windSideAreaM2 = 6100.0;
        break;
    }
    return p;
}

inline int beaufortSeaStateFromWindMs(double windMs) noexcept {
    if (windMs < 1.6) return 0;
    if (windMs < 3.4) return 1;
    if (windMs < 6.5) return 2;
    if (windMs < 10.5) return 3;
    if (windMs < 14.5) return 4;
    if (windMs < 20.5) return 5;
    return 6;
}

} // namespace

void CarrierFleet::initWaveComponents(Entry& e) noexcept {
    double hs = 0.0, tp = 6.0;
    seaStateSpectrumParams(e.effectiveSeaState, hs, tp);
    e.state.seaState = std::clamp(e.effectiveSeaState, 0, 6);
    e.state.significantWaveHeightM = hs;

    if (!(hs > 0.0)) {
        for (auto& w : e.waves) w = WaveComponent{};
        return;
    }

    const double omegaP = kTwoPi / std::max(tp, 2.0);
    const double wMin = 0.55 * omegaP;
    const double wMax = 1.85 * omegaP;
    constexpr std::size_t kN = 8;
    const double dw = (wMax - wMin) / static_cast<double>(kN);

    std::uint64_t rng = e.spec.seed ^ (static_cast<std::uint64_t>(e.state.id) * 0x9E3779B97F4A7C15ull);
    double totalVar = 0.0;
    std::array<double, kN> sVals{};
    for (std::size_t i = 0; i < kN; ++i) {
        const double w = wMin + (static_cast<double>(i) + 0.5) * dw;
        const double ratio = omegaP / w;
        const double r4 = ratio * ratio * ratio * ratio;
        // Bretschneider / Pierson-Moskowitz spectral density
        const double s = (5.0 / 16.0) * hs * hs * (r4 / w) * std::exp(-1.25 * r4);
        sVals[i] = std::max(s, 0.0);
        totalVar += sVals[i] * dw;
        e.waves[i].omegaRadS = w;
        e.waves[i].phaseRad = randUniform01(rng) * kTwoPi;
        // Slight directional spreading (+/- 22 deg) around dominant wave direction
        const double spread = (randUniform01(rng) - 0.5) * 0.76;
        e.waves[i].dirRad = wrapTwoPi(e.effectiveWaveDirRad + spread);
    }
    const double targetVar = (hs * hs) / 16.0;
    const double scale = totalVar > 1e-12 ? std::sqrt(targetVar / totalVar) : 0.0;
    for (std::size_t i = 0; i < kN; ++i) {
        e.waves[i].amplitudeM = scale * std::sqrt(2.0 * sVals[i] * dw);
        e.waves[i].runningPhaseRad = e.waves[i].phaseRad;
    }
}

void CarrierFleet::initEntryDynamics(Entry& e, const EnvState& env) noexcept {
    const NavalHullParams hp = hullParamsFor(e.spec.geometry);
    e.meanLatRad = e.baseLatRad;
    e.meanLonRad = e.baseLonRad;
    e.meanHeadingRad = wrapTwoPi(e.spec.headingRad);
    e.cmdHeadingRad = e.meanHeadingRad;
    e.cmdSpeedMs = std::clamp(e.spec.speedMs, 0.0, hp.maxSpeedMs);
    e.surgeVelMs = e.cmdSpeedMs;
    e.swayVelMs = 0.0;
    e.yawRateRadS = 0.0;
    e.rudderAngleRad = 0.0;
    e.turnHeelRad = 0.0;
    e.turnHeelRateRadS = 0.0;
    const double uRatio = std::clamp(e.surgeVelMs / std::max(hp.maxSpeedMs, 1.0), 0.0, 1.0);
    // Cubic admiralty power law: P ~ u^3
    e.shaftPowerFrac = std::clamp(uRatio * uRatio * uRatio, 0.0, 1.0);
    const int windSea = env.configured ? beaufortSeaStateFromWindMs(env.windSpeedMs + 0.4 * env.windGustMs) : 0;
    e.effectiveSeaState = std::clamp(std::max(e.spec.seaState, windSea), 0, 6);
    e.effectiveWaveDirRad = (env.configured && env.windSpeedMs >= 3.0)
                                ? wrapTwoPi(env.windDirectionDeg * carrier_math::kDegToRad)
                                : wrapTwoPi(e.spec.waveDirectionRad);
    e.waveBlendActive = false;
    initWaveComponents(e);
}

void CarrierFleet::stepEntryHydrodynamics(Entry& e, double dt, const EnvState& env) noexcept {
    if (!(dt > 0.0) || !std::isfinite(dt)) return;
    const NavalHullParams hp = hullParamsFor(e.spec.geometry);
    const double massKg = hp.displacementTonnes * 1000.0;
    const double L = std::max(e.spec.geometry.lengthM, 120.0);
    const double B = std::max(e.spec.geometry.hullWaterlineWidthM, 24.0);
    const double mSurge = massKg * 1.06; // +6% surge added mass
    const double mSway = massKg * 1.85;  // +85% lateral hull added mass
    const double iYaw = massKg * (0.25 * L) * (0.25 * L) * 1.65; // yaw inertia + added inertia

    // Hull hydrodynamic resistance coefficient calibrated so maxPowerW * etaProp balances drag at maxSpeedMs
    const double etaProp = 0.68;
    const double thrustAtFlank = (hp.maxPowerW * etaProp) / std::max(hp.maxSpeedMs, 1.0);
    const double kHullDrag = thrustAtFlank / (hp.maxSpeedMs * hp.maxSpeedMs);

    // Ambient wind vector in NED (wind blows FROM windDirectionDeg -> velocity TOWARD +180 deg)
    const double windFromRad = env.configured ? (env.windDirectionDeg * carrier_math::kDegToRad) : 0.0;
    const double windSpd = env.configured ? std::max(0.0, env.windSpeedMs) : 0.0;
    const double windN = -windSpd * std::cos(windFromRad);
    const double windE = -windSpd * std::sin(windFromRad);

    // Sub-step at <= 0.05 s for stiff numerical stability across arbitrary dt
    const int nSub = std::max(1, static_cast<int>(std::ceil(dt / 0.05)));
    const double h = dt / static_cast<double>(nSub);
    constexpr double kAirRho = 1.225;
    constexpr double kMaxRudderRad = 35.0 * carrier_math::kDegToRad;
    constexpr double kMaxRudderRateRadS = 3.5 * carrier_math::kDegToRad;

    double hs = 0.0, tp = 6.0;
    seaStateSpectrumParams(e.effectiveSeaState, hs, tp);

    for (int sub = 0; sub < nSub; ++sub) {
        const double cPsi = std::cos(e.meanHeadingRad);
        const double sPsi = std::sin(e.meanHeadingRad);

        // Relative wind in ship body axes (+x bow, +y starboard)
        const double shipN = e.surgeVelMs * cPsi - e.swayVelMs * sPsi;
        const double shipE = e.surgeVelMs * sPsi + e.swayVelMs * cPsi;
        const double relWindN = windN - shipN;
        const double relWindE = windE - shipE;
        const double relWx = relWindN * cPsi + relWindE * sPsi;   // +blowing aft->bow (tailwind), -headwind
        const double relWy = -relWindN * sPsi + relWindE * cPsi;  // +blowing port->stbd
        const double relWMag = std::hypot(relWx, relWy);

        // Aerodynamic drag on hull freeboard & island superstructure
        const double fAeroX = (env.configured && windSpd > 0.01) ? (0.5 * kAirRho * 0.90 * hp.windFrontAreaM2 * relWx * relWMag) : 0.0;
        const double fAeroY = (env.configured && windSpd > 0.01) ? (0.5 * kAirRho * 1.05 * hp.windSideAreaM2 * relWy * relWMag) : 0.0;

        // Wave-added surge resistance (head seas increase drag proportional to Hs^2)
        const double relWaveAng = wrapPi(e.effectiveWaveDirRad - e.meanHeadingRad);
        const double fWaveDrag = (hs > 0.05 && e.surgeVelMs > 0.1)
                                     ? (18000.0 * hs * hs * (0.35 + 0.65 * std::max(0.0, std::cos(relWaveAng))) *
                                        std::clamp(e.surgeVelMs / 10.0, 0.2, 1.5))
                                     : 0.0;

        // 1. Propulsion governor + shaft power spool lag (tau = 7.5 s)
        const double uErr = e.cmdSpeedMs - e.surgeVelMs;
        const double eqThrust = kHullDrag * e.cmdSpeedMs * std::abs(e.cmdSpeedMs) + fWaveDrag - fAeroX;
        const double eqPower = std::clamp((eqThrust * std::max(e.cmdSpeedMs, 2.5)) / (hp.maxPowerW * etaProp), 0.0, 1.0);
        const double cmdPower = std::clamp(eqPower + 0.18 * uErr, 0.0, 1.0);
        e.shaftPowerFrac += (cmdPower - e.shaftPowerFrac) * std::min(1.0, h / 7.5);
        const double thrustN = (e.shaftPowerFrac * hp.maxPowerW * etaProp) / std::max(std::abs(e.surgeVelMs), 3.0);

        // 2. Helm PD autopilot -> twin-rudder hydraulic servo (+/-35 deg, 3.5 deg/s)
        const double hdgErr = wrapPi(e.cmdHeadingRad - e.meanHeadingRad);
        const double cmdRudder = std::clamp(2.8 * hdgErr - 55.0 * e.yawRateRadS, -kMaxRudderRad, kMaxRudderRad);
        const double maxDelta = kMaxRudderRateRadS * h;
        e.rudderAngleRad += std::clamp(cmdRudder - e.rudderAngleRad, -maxDelta, maxDelta);

        // 3. Coupled Yasukawa & Yoshimura (2015) MMG hydrodynamic surge / sway / yaw ODEs
        const double uEff = std::max(std::abs(e.surgeVelMs), 1.5);
        // Rudder inflow speed (ambient + 208 MW quad-propeller slipstream) and stern sway/yaw flow straightening
        const double vFlowRudder = std::sqrt(uEff * uEff + 135.0 * std::max(e.shaftPowerFrac, 0.02));
        constexpr double kTR = 0.22;     // MMG steering resistance deduction factor
        constexpr double kAH = 0.28;     // MMG rudder-to-hull lateral interaction factor
        constexpr double kFAlpha = 2.64; // Fujii (MMG 2015 Eq. 11) lift-slope 6.13*Lambda/(Lambda+2.25) for twin rudders
        const double xR = -0.48 * L;     // longitudinal rudder position aft of midship (m)
        const double xH = -0.42 * L;     // longitudinal centre of induced hull lateral force (m)
        const double betaR = std::atan2(e.swayVelMs + xR * e.yawRateRadS, vFlowRudder);
        const double alphaR = e.rudderAngleRad + 0.45 * betaR; // flow-straightened effective rudder angle
        const double fRudderNormal = 0.5 * 1025.0 * 95.0 * kFAlpha * vFlowRudder * vFlowRudder * std::sin(alphaR);
        const double cosDelta = std::cos(e.rudderAngleRad);
        const double sinDelta = std::sin(e.rudderAngleRad);
        // MMG 2015 Eq. (5)-(7): X_R = -(1-t_R) F_N sin(delta), Y_R = -(1+a_H) F_N cos(delta), N_R = -(x_R + a_H x_H) F_N cos(delta)
        const double fRudderDrag = (1.0 - kTR) * std::abs(fRudderNormal * sinDelta);
        const double fRudderSwayY = -(1.0 + kAH) * fRudderNormal * cosDelta;
        const double mYawRudder = -(xR + kAH * xH) * fRudderNormal * cosDelta; // positive rudder -> starboard (+yaw) turn

        // Hydrodynamic surge acceleration (including sway-yaw Coriolis +m*v*r)
        const double fHullX = -kHullDrag * e.surgeVelMs * std::abs(e.surgeVelMs);
        const double uDot = (thrustN + fHullX - fWaveDrag - fRudderDrag + fAeroX + mSway * e.swayVelMs * e.yawRateRadS) / mSurge;

        // Hydrodynamic lateral sway damping & yaw coupling (realistic drift angle ~6-9 deg in hard turn)
        const double yV = -0.5 * 1025.0 * (L * 11.5) * 0.32 * uEff; // linear lateral hull damping
        const double yVQuad = -0.5 * 1025.0 * (L * 11.5) * 0.85 * std::abs(e.swayVelMs);
        const double fSwayY = (yV + yVQuad) * e.swayVelMs - mSurge * e.surgeVelMs * e.yawRateRadS + 0.30 * fRudderSwayY + fAeroY;
        const double vDot = fSwayY / mSway;

        // Hydrodynamic yaw moment: MMG rudder + induced hull moment minus Clarke/MMG hull yaw damping (N'_r = -0.032 -> tactical dia ~1,050 m)
        const double nR = -0.5 * 1025.0 * (L * 11.5) * (0.032 * L * L) * uEff;
        const double nV = -0.5 * 1025.0 * (L * 11.5) * (0.015 * L) * uEff;
        const double rDot = (mYawRudder + nR * e.yawRateRadS + nV * e.swayVelMs) / iYaw;

        // 4. Outward turning heel + steady broadside wind heeling moment (2nd-order roll restoring oscillator)
        // Turning to starboard (+r) creates centrifugal force to port -> outward heel to port (-roll)!
        const double rollStiff = massKg * kG * hp.gmTransverseM;
        const double mTurnRoll = -massKg * (e.surgeVelMs * e.yawRateRadS) * hp.rollLeverM;
        const double mWindRoll = fAeroY * hp.windRollArmM;
        const double targetHeel = std::clamp((mTurnRoll + mWindRoll) / std::max(rollStiff, 1.0), -0.14, 0.14);
        const double rollOmega = kTwoPi / (14.0 * std::sqrt(B / 40.8));
        const double heelAcc = rollOmega * rollOmega * (targetHeel - e.turnHeelRad) - 2.0 * 0.38 * rollOmega * e.turnHeelRateRadS;

        e.surgeVelMs = std::clamp(e.surgeVelMs + uDot * h, 0.0, hp.maxSpeedMs + 0.5);
        e.swayVelMs = std::clamp(e.swayVelMs + vDot * h, -6.0, 6.0);
        e.yawRateRadS = std::clamp(e.yawRateRadS + rDot * h, -0.04, 0.04);
        e.meanHeadingRad = wrapTwoPi(e.meanHeadingRad + e.yawRateRadS * h);
        e.turnHeelRateRadS += heelAcc * h;
        e.turnHeelRad = std::clamp(e.turnHeelRad + e.turnHeelRateRadS * h, -0.16, 0.16);

        // Advance geodetic waterline mean position
        const double nStep = (e.surgeVelMs * std::cos(e.meanHeadingRad) - e.swayVelMs * std::sin(e.meanHeadingRad)) * h;
        const double eStep = (e.surgeVelMs * std::sin(e.meanHeadingRad) + e.swayVelMs * std::cos(e.meanHeadingRad)) * h;
        geo::offsetLatLon(e.meanLatRad, e.meanLonRad, nStep, eStep, e.meanLatRad, e.meanLonRad);

        // Incremental Fossen state-space wave-encounter phase integration (dtheta_i/dt = omega_e,i(t)):
        // prevents multi-radian deck phase jumps during ship turns/speed changes and handles
        // following-seas wave overtaking (signed omega_e crossing zero when U*|cos(rel)| > g/omega).
        if (e.effectiveSeaState > 0 && hs > 0.0) {
            for (WaveComponent& w : e.waves) {
                if (!(w.amplitudeM > 0.0)) continue;
                const double k = (w.omegaRadS * w.omegaRadS) / kG;
                const double omegaESigned = w.omegaRadS + k * e.surgeVelMs * std::cos(wrapPi(w.dirRad - e.meanHeadingRad));
                w.runningPhaseRad = wrapTwoPi(w.runningPhaseRad + omegaESigned * h);
            }
        }
    }
}

void CarrierFleet::evaluateStateAt(Entry& e, double simTimeS, const EnvState& env) noexcept {
    const NavalHullParams hp = hullParamsFor(e.spec.geometry);
    CarrierState& st = e.state;
    st.simTimeS = simTimeS;
    st.steadyHeadingRad = e.meanHeadingRad;
    st.steadySpeedMs = e.surgeVelMs;
    st.geometry = e.spec.geometry;
    st.seaState = e.effectiveSeaState;

    const double cH = std::cos(e.meanHeadingRad);
    const double sH = std::sin(e.meanHeadingRad);
    const double meanNorthMs = e.surgeVelMs * cH - e.swayVelMs * sH;
    const double meanEastMs = e.surgeVelMs * sH + e.swayVelMs * cH;

    // 6-DOF directional wave-spectrum seakeeping with Doppler encounter frequency
    const double L = std::max(st.geometry.lengthM, 100.0);
    const double B = std::max(st.geometry.hullWaterlineWidthM, 20.0);
    const double rollNatPeriodS = 14.0 * std::sqrt(B / 40.8);
    const double pitchNatPeriodS = 9.2 * std::sqrt(L / 332.8);
    const double rollNatOmega = kTwoPi / std::max(rollNatPeriodS, 6.0);
    const double pitchNatOmega = kTwoPi / std::max(pitchNatPeriodS, 5.0);

    double wSurge = 0.0, dWSurge = 0.0;
    double wSway = 0.0, dWSway = 0.0;
    double wHeaveDown = 0.0, dWHeaveDown = 0.0;
    double wRoll = 0.0, dWRoll = 0.0;
    double wPitch = 0.0, dWPitch = 0.0;
    double wYawOff = 0.0, dWYawOff = 0.0;

    if (st.seaState > 0 && st.significantWaveHeightM > 0.0) {
        for (const WaveComponent& w : e.waves) {
            if (!(w.amplitudeM > 0.0)) continue;
            const double k = (w.omegaRadS * w.omegaRadS) / kG;
            const double relAngle = wrapPi(w.dirRad - e.meanHeadingRad);
            const double cosRel = std::cos(relAngle);
            const double sinRel = std::sin(relAngle);
            // Signed deep-water Doppler encounter frequency (Fossen Eq. 8.51; dirRad = meteorological FROM):
            // positive in head/beam/slow following seas, crossing zero and turning negative when the carrier
            // outruns short following waves (U*|cos(rel)| > g/omega). RAO resonance uses |omega_e|.
            const double omegaESigned = w.omegaRadS + k * e.surgeVelMs * cosRel;
            const double omegaEMag = std::max(0.05, std::abs(omegaESigned));
            const double theta = w.runningPhaseRad;
            const double sT = std::sin(theta);
            const double cT = std::cos(theta);

            const double kL = k * L * 0.16;
            const double kB = k * B * 0.22;
            const double heaveRao = 0.42 / (1.0 + 0.14 * kL * kL);
            const double pitchDen = std::hypot(1.0 - (omegaEMag / pitchNatOmega) * (omegaEMag / pitchNatOmega),
                                               0.55 * (omegaEMag / pitchNatOmega));
            const double pitchRao = (0.24 * std::abs(cosRel) + 0.08) / (pitchDen * (1.0 + 0.08 * kL * kL));
            const double rollDen = std::hypot(1.0 - (omegaEMag / rollNatOmega) * (omegaEMag / rollNatOmega),
                                              0.42 * (omegaEMag / rollNatOmega));
            const double rollRao = (0.38 * std::abs(sinRel) + 0.14) / (rollDen * (1.0 + 0.12 * kB * kB));

            const double waveSlope = k * w.amplitudeM;
            const double hAmp = w.amplitudeM * heaveRao;
            const double pAmp = std::min(waveSlope * pitchRao, 0.045);
            const double rAmp = std::min(waveSlope * rollRao, 0.075);
            const double surgeAmp = 0.22 * hAmp * cosRel;
            const double swayAmp = 0.28 * hAmp * sinRel;
            const double yawAmp = 0.10 * waveSlope * sinRel * cosRel;

            wHeaveDown += -hAmp * sT;
            dWHeaveDown += -hAmp * omegaESigned * cT;

            wPitch += pAmp * cT;
            dWPitch += -pAmp * omegaESigned * sT;

            wRoll += rAmp * std::sin(theta + 0.55);
            dWRoll += rAmp * omegaESigned * std::cos(theta + 0.55);

            wSurge += surgeAmp * cT;
            dWSurge += -surgeAmp * omegaESigned * sT;

            wSway += swayAmp * std::sin(theta + 0.4);
            dWSway += swayAmp * omegaESigned * std::cos(theta + 0.4);

            wYawOff += yawAmp * cT;
            dWYawOff += -yawAmp * omegaESigned * sT;
        }
    }

    if (e.waveBlendActive) {
        const double dur = std::max(e.waveBlendDurationS, 0.25);
        const double u = std::clamp((simTimeS - e.waveBlendStartS) / dur, 0.0, 1.0);
        const double w = u * u * u * (u * (u * 6.0 - 15.0) + 10.0);
        const double dw = (30.0 * u * u * (1.0 - u) * (1.0 - u)) / dur;
        auto blendDof = [&](double fromVal, double& val, double& dVal) noexcept {
            const double delta = val - fromVal;
            dVal = dVal * w + delta * dw;
            val = fromVal + delta * w;
        };
        blendDof(e.waveFromSurgeM, wSurge, dWSurge);
        blendDof(e.waveFromSwayM, wSway, dWSway);
        blendDof(e.waveFromHeaveDownM, wHeaveDown, dWHeaveDown);
        blendDof(e.waveFromRollRad, wRoll, dWRoll);
        blendDof(e.waveFromPitchRad, wPitch, dWPitch);
        blendDof(e.waveFromYawOffRad, wYawOff, dWYawOff);
        if (u >= 1.0) e.waveBlendActive = false;
    }

    const double surge = wSurge, dSurge = dWSurge;
    const double sway = wSway, dSway = dWSway;
    const double heaveDown = wHeaveDown, dHeaveDown = dWHeaveDown;
    const double roll = e.turnHeelRad + wRoll, dRoll = e.turnHeelRateRadS + dWRoll;
    const double pitch = wPitch, dPitch = dWPitch;
    const double yawOff = wYawOff, dYawOff = e.yawRateRadS + dWYawOff;

    st.surgeM = surge;
    st.swayM = sway;
    st.heaveDownM = heaveDown;
    st.rollRad = roll;
    st.pitchRad = pitch;
    st.yawRad = wrapTwoPi(e.meanHeadingRad + yawOff);

    // Total geodetic position = hydrodynamically integrated mean track + wave surge/sway
    const double waveN = surge * cH - sway * sH;
    const double waveE = surge * sH + sway * cH;
    geo::offsetLatLon(e.meanLatRad, e.meanLonRad, waveN, waveE, st.latitudeRad, st.longitudeRad);
    st.altitudeMslM = -heaveDown;

    // Linear NED velocity
    st.velocityNedMs[0] = meanNorthMs + dSurge * cH - dSway * sH;
    st.velocityNedMs[1] = meanEastMs + dSurge * sH + dSway * cH;
    st.velocityNedMs[2] = dHeaveDown;

    // Ship body angular rates (p, q, r) from Euler rates
    const double sr = std::sin(roll), cr = std::cos(roll);
    const double sp = std::sin(pitch), cp = std::cos(pitch);
    st.angularRateShipRadS[0] = dRoll - dYawOff * sp;
    st.angularRateShipRadS[1] = dPitch * cr + dYawOff * sr * cp;
    st.angularRateShipRadS[2] = -dPitch * sr + dYawOff * cr * cp;

    // Rotation matrices & WGS-84 ECEF pose/velocity
    carrier_math::eulerToRotationShipToNed(st.rollRad, st.pitchRad, st.yawRad, st.rotationShipToNed);
    double rNedToEcef[9];
    carrier_math::nedToEcefMatrix(st.latitudeRad, st.longitudeRad, rNedToEcef);
    carrier_math::mulMat3(rNedToEcef, st.rotationShipToNed, st.rotationShipToEcef);
    carrier_math::geodeticToEcef(st.latitudeRad, st.longitudeRad, st.altitudeMslM, st.positionEcef);
    carrier_math::mulMat3Vec(rNedToEcef, st.velocityNedMs, st.velocityEcefMs);

    // Additive hydrodynamic & WOD telemetry
    st.commandedHeadingRad = e.cmdHeadingRad;
    st.commandedSpeedMs = e.cmdSpeedMs;
    st.rudderAngleRad = e.rudderAngleRad;
    st.yawRateRadS = e.yawRateRadS;
    st.turnHeelRad = e.turnHeelRad;
    st.shaftPowerFraction = e.shaftPowerFrac;
    st.displacementTonnes = hp.displacementTonnes;
    st.ambientWindSpeedMs = env.configured ? env.windSpeedMs : 0.0;
    st.ambientWindFromDeg = env.configured ? env.windDirectionDeg : 0.0;
    const double wFromRad = st.ambientWindFromDeg * carrier_math::kDegToRad;
    const double ambN = -st.ambientWindSpeedMs * std::cos(wFromRad);
    const double ambE = -st.ambientWindSpeedMs * std::sin(wFromRad);
    const double wodN = ambN - st.velocityNedMs[0];
    const double wodE = ambE - st.velocityNedMs[1];
    // Axial headwind (+blowing from bow toward stern), crosswind (+from starboard toward port)
    // Projected onto instantaneous yawRad (including wave-yaw oscillation) to match CarrierFleet::windOverDeck().
    const double cY = std::cos(st.yawRad);
    const double sY = std::sin(st.yawRad);
    st.windOverDeckHeadMs = -(wodN * cY + wodE * sY);
    st.windOverDeckCrossMs = -(-wodN * sY + wodE * cY);
}

CarrierId CarrierFleet::addCarrier(const CarrierSpec& spec) {
    std::lock_guard<std::mutex> lock(mutex_);
    Entry e{};
    e.spec = spec;
    // If caller left CarrierGeometry at untouched default Nimitz values while naming a
    // specific carrier class/hull (e.g. CV-16, CV-17, CV-18, CVN-76, CVN-78 via C/Python API),
    // resolve its factual class geometry automatically.
    const bool untouchedDefaultGeom =
        (spec.geometry.carrierClass == CarrierClass::NimitzCvn68) &&
        (std::abs(spec.geometry.lengthM - 332.8) < 1e-6) &&
        (std::abs(spec.geometry.flightDeckWidthM - 76.8) < 1e-6) &&
        (std::abs(spec.geometry.deckHeightMslM - 20.1) < 1e-6) &&
        (spec.geometry.catapultCount == 4) &&
        (spec.geometry.wireCount == 4) &&
        (spec.geometry.skiJumpExitAngleDeg == 0.0);
    CarrierClass resolvedClass = CarrierClass::NimitzCvn68;
    if (untouchedDefaultGeom && tryResolveCarrierClass(spec.name, resolvedClass) &&
        resolvedClass != CarrierClass::NimitzCvn68) {
        e.spec.geometry = makeCarrierGeometry(resolvedClass);
    }
    e.spec.speedMs = std::clamp(spec.speedMs, 0.0, 16.5);
    e.spec.seaState = std::clamp(spec.seaState, 0, 6);
    e.baseLatRad = spec.latitudeRad;
    e.baseLonRad = spec.longitudeRad;
    e.state.id = nextId_++;
    e.state.name = spec.name.empty() ? ("CVN-" + std::to_string(e.state.id)) : spec.name;
    e.overlay.carrierId = e.state.id;
    initEntryDynamics(e, env_);
    evaluateStateAt(e, 0.0, env_);
    const CarrierId id = e.state.id;
    carriers_.push_back(std::move(e));
    carrierCount_.store(carriers_.size(), std::memory_order_release);
    return id;
}

bool CarrierFleet::removeCarrier(CarrierId id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = std::find_if(carriers_.begin(), carriers_.end(),
                                 [id](const Entry& e) { return e.state.id == id; });
    if (it == carriers_.end()) return false;
    carriers_.erase(it);
    carrierCount_.store(carriers_.size(), std::memory_order_release);
    return true;
}

void CarrierFleet::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    carriers_.clear();
    carrierCount_.store(0u, std::memory_order_release);
}

void CarrierFleet::step(double dt) {
    if (!(dt >= 0.0) || !std::isfinite(dt)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        if (dt > 0.0) stepEntryHydrodynamics(e, dt, env_);
        e.elapsedS += dt;
        evaluateStateAt(e, e.elapsedS, env_);
    }
}

void CarrierFleet::advanceTo(double simTimeS) {
    if (!std::isfinite(simTimeS)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const double targetT = std::max(0.0, simTimeS);
    for (Entry& e : carriers_) {
        if (targetT + 1e-9 < e.elapsedS) {
            e.elapsedS = 0.0;
            initEntryDynamics(e, env_);
        }
        const double delta = targetT - e.elapsedS;
        if (delta > 0.0) {
            stepEntryHydrodynamics(e, delta, env_);
            e.elapsedS = targetT;
        }
        evaluateStateAt(e, e.elapsedS, env_);
    }
}

void CarrierFleet::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        e.baseLatRad = e.spec.latitudeRad;
        e.baseLonRad = e.spec.longitudeRad;
        e.elapsedS = 0.0;
        e.state.foulDeck = false;
        e.overlay = CarrierVisualOverlayState{};
        e.overlay.carrierId = e.state.id;
        initEntryDynamics(e, env_);
        evaluateStateAt(e, 0.0, env_);
    }
}

bool CarrierFleet::setFoulDeck(CarrierId id, bool foul) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        if (e.state.id == id) {
            e.state.foulDeck = foul;
            if (foul) e.overlay.waveOffLights = true;
            return true;
        }
    }
    return false;
}

bool CarrierFleet::setCourseAndSpeed(CarrierId id, double headingRad, double speedMs) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        if (e.state.id == id) {
            const NavalHullParams hp = hullParamsFor(e.spec.geometry);
            e.cmdHeadingRad = wrapTwoPi(headingRad);
            e.cmdSpeedMs = std::clamp(speedMs, 0.0, hp.maxSpeedMs);
            e.state.commandedHeadingRad = e.cmdHeadingRad;
            e.state.commandedSpeedMs = e.cmdSpeedMs;
            return true;
        }
    }
    return false;
}

void CarrierFleet::setEnvironment(double windDirectionDeg, double windSpeedMs, double windGustMs,
                                  double turbulence, double precipitation) {
    std::lock_guard<std::mutex> lock(mutex_);
    env_.windDirectionDeg = std::isfinite(windDirectionDeg) ? windDirectionDeg : 0.0;
    env_.windSpeedMs = std::isfinite(windSpeedMs) ? std::max(0.0, windSpeedMs) : 0.0;
    env_.windGustMs = std::isfinite(windGustMs) ? std::max(0.0, windGustMs) : 0.0;
    env_.turbulence = std::isfinite(turbulence) ? std::clamp(turbulence, 0.0, 1.0) : 0.0;
    env_.precipitation = std::isfinite(precipitation) ? std::clamp(precipitation, 0.0, 1.0) : 0.0;
    env_.configured = true;
    const int windSea = beaufortSeaStateFromWindMs(env_.windSpeedMs + 0.4 * env_.windGustMs);
    for (Entry& e : carriers_) {
        const int newSea = std::clamp(std::max(e.spec.seaState, windSea), 0, 6);
        const double newDir = (env_.windSpeedMs >= 3.0)
                                  ? wrapTwoPi(env_.windDirectionDeg * carrier_math::kDegToRad)
                                  : wrapTwoPi(e.spec.waveDirectionRad);
        if (newSea != e.effectiveSeaState || std::abs(wrapPi(newDir - e.effectiveWaveDirRad)) > 0.05) {
            // Capture current live 6-DOF wave displacement so the flight deck transitions smoothly
            // over 3.5 s instead of instantaneously teleporting through parked aircraft.
            e.waveFromSurgeM = e.state.surgeM;
            e.waveFromSwayM = e.state.swayM;
            e.waveFromHeaveDownM = e.state.heaveDownM;
            e.waveFromRollRad = e.state.rollRad - e.turnHeelRad;
            e.waveFromPitchRad = e.state.pitchRad;
            e.waveFromYawOffRad = wrapPi(e.state.yawRad - e.meanHeadingRad);
            e.waveBlendStartS = e.elapsedS;
            e.waveBlendDurationS = 3.5;
            e.waveBlendActive = true;

            e.effectiveSeaState = newSea;
            e.effectiveWaveDirRad = newDir;
            initWaveComponents(e);
        }
        evaluateStateAt(e, e.elapsedS, env_);
    }
}

std::size_t CarrierFleet::carrierCount() const noexcept {
    return carrierCount_.load(std::memory_order_acquire);
}

bool CarrierFleet::carrierState(CarrierId id, CarrierState& out) const noexcept {
    if (carrierCount_.load(std::memory_order_acquire) == 0u) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Entry& e : carriers_) {
        if (e.state.id == id) {
            out = e.state;
            return true;
        }
    }
    return false;
}

bool CarrierFleet::primaryCarrierState(CarrierState& out) const noexcept {
    if (carrierCount_.load(std::memory_order_acquire) == 0u) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (carriers_.empty()) return false;
    out = carriers_.front().state;
    return true;
}

bool CarrierFleet::nearestCarrierState(const double posEcef[3], double latRad, double lonRad,
                                       CarrierState& out) const noexcept {
    if (carrierCount_.load(std::memory_order_acquire) == 0u) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (carriers_.empty()) return false;
    if (carriers_.size() == 1u) {
        out = carriers_.front().state;
        return true;
    }
    const bool haveEcef = posEcef != nullptr &&
                          std::isfinite(posEcef[0]) && std::isfinite(posEcef[1]) && std::isfinite(posEcef[2]) &&
                          (posEcef[0] * posEcef[0] + posEcef[1] * posEcef[1] + posEcef[2] * posEcef[2]) > 1e10;
    const Entry* best = &carriers_.front();
    double bestDist2 = std::numeric_limits<double>::infinity();
    for (const Entry& e : carriers_) {
        double local[3] = {0.0, 0.0, 0.0};
        carrier_math::geodeticToShipLocal(e.state, latRad, lonRad, e.state.geometry.deckHeightMslM, local);
        if (e.state.geometry.isPointOnDeck(local[0], local[1])) {
            out = e.state;
            return true;
        }
        double d2 = 0.0;
        if (haveEcef) {
            const double dx = posEcef[0] - e.state.positionEcef[0];
            const double dy = posEcef[1] - e.state.positionEcef[1];
            const double dz = posEcef[2] - e.state.positionEcef[2];
            d2 = dx * dx + dy * dy + dz * dz;
        } else {
            d2 = local[0] * local[0] + local[1] * local[1];
        }
        if (d2 < bestDist2) {
            bestDist2 = d2;
            best = &e;
        }
    }
    out = best->state;
    return true;
}

bool CarrierFleet::sampleDeckContact(double latRad, double lonRad, double altMslM,
                                     DeckContactSample& out) const noexcept {
    if (carrierCount_.load(std::memory_order_acquire) == 0u) {
        out = DeckContactSample{};
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Entry& e : carriers_) {
        DeckContactSample s = carrier_math::sampleDeckContactGeodetic(e.state, latRad, lonRad, altMslM);
        if (s.onDeckFootprint) {
            out = s;
            return true;
        }
    }
    out = DeckContactSample{};
    return false;
}

bool CarrierFleet::sampleDeckContactEcef(const double /*posEcef*/[3], double latRad, double lonRad,
                                         double altMslM, DeckContactSample& out) const noexcept {
    return sampleDeckContact(latRad, lonRad, altMslM, out);
}

bool CarrierFleet::deckElevationAt(double latRad, double lonRad, double& deckMslOut) const noexcept {
    if (carrierCount_.load(std::memory_order_acquire) == 0u) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Entry& e : carriers_) {
        const DeckContactSample s = carrier_math::sampleDeckContactGeodetic(
            e.state, latRad, lonRad, e.state.geometry.deckHeightMslM + 10.0);
        if (s.onDeckFootprint) {
            deckMslOut = s.deckHeightMslM;
            return true;
        }
    }
    return false;
}

bool CarrierFleet::windOverDeck(CarrierId id, const double ambientWindNed[3], double wodNedOut[3],
                                double& headwindMs, double& crosswindMs) const noexcept {
    CarrierState st;
    if (id == kNoCarrier) {
        if (!primaryCarrierState(st)) return false;
    } else if (!carrierState(id, st)) {
        return false;
    }
    // Air velocity relative to the moving ship deck in NED
    wodNedOut[0] = ambientWindNed[0] - st.velocityNedMs[0];
    wodNedOut[1] = ambientWindNed[1] - st.velocityNedMs[1];
    wodNedOut[2] = ambientWindNed[2] - st.velocityNedMs[2];

    const double bowN = std::cos(st.yawRad);
    const double bowE = std::sin(st.yawRad);
    const double stbdN = -bowE;
    const double stbdE = bowN;
    // Headwind blows aft (opposite bow); positive crosswind blows from starboard to port
    headwindMs = -(wodNedOut[0] * bowN + wodNedOut[1] * bowE);
    crosswindMs = -(wodNedOut[0] * stbdN + wodNedOut[1] * stbdE);
    return true;
}

void CarrierFleet::sampleBurbleWindNed(double latRad, double lonRad, double altMslM,
                                       const double ambientWindNed[3],
                                       double burbleOutNed[3]) const noexcept {
    burbleOutNed[0] = burbleOutNed[1] = burbleOutNed[2] = 0.0;
    if (carrierCount_.load(std::memory_order_acquire) == 0u) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Entry& e : carriers_) {
        const CarrierState& st = e.state;
        const double midLat = 0.5 * (st.latitudeRad + latRad);
        const double dN = (latRad - st.latitudeRad) * carrier_math::kEarthMeanR;
        const double dE = (lonRad - st.longitudeRad) * carrier_math::kEarthMeanR * std::cos(midLat);
        if (dN * dN + dE * dE > 700.0 * 700.0) continue;

        double local[3];
        carrier_math::geodeticToShipLocal(st, latRad, lonRad, altMslM, local);
        // Distance aft of stern ramp (ramp at x = -166.4 m)
        const double aftDist = st.geometry.rampStartXM - local[0]; // + behind ramp
        const double hAboveDeck = -st.geometry.deckHeightMslM - local[2];
        if (aftDist < -25.0 || aftDist > 420.0 || std::abs(local[1]) > 55.0 ||
            hAboveDeck < -12.0 || hAboveDeck > 65.0) {
            continue;
        }

        // Compute Wind-Over-Deck headwind magnitude driving the superstructure separation wake
        const double wodN = ambientWindNed[0] - st.velocityNedMs[0];
        const double wodE = ambientWindNed[1] - st.velocityNedMs[1];
        const double bowN = std::cos(st.yawRad);
        const double bowE = std::sin(st.yawRad);
        const double uWod = std::max(0.0, -(wodN * bowN + wodE * bowE));
        if (uWod < 1.0) continue;

        // Smooth C1 longitudinal wake bell peaking ~90 m behind the stern ramp
        double envX = 0.0;
        if (aftDist >= 0.0) {
            const double r = aftDist / 90.0;
            envX = r * std::exp(1.0 - r);
        } else {
            // Smooth fade-in just over the stern ramp edge (-25..0 m)
            const double u = (aftDist + 25.0) / 25.0;
            envX = 0.25 * u * u * (3.0 - 2.0 * u);
        }
        // Lateral Gaussian envelope centered near angled centerline / starboard island wake
        const double yOff = local[1] - 4.0;
        const double envY = std::exp(-0.5 * (yOff / 24.0) * (yOff / 24.0));
        // Vertical envelope peaking ~10 m above flight deck
        const double zOff = hAboveDeck - 10.0;
        const double envZ = std::exp(-0.5 * (zOff / 22.0) * (zOff / 22.0));
        const double env = envX * envY * envZ;
        if (env < 1e-4) continue;

        // Deterministic turbulent shedding eddy modulation (Strouhal f ~ 0.18 * U / H_hull)
        const double strouhal = 0.18 * uWod / 25.0;
        const double eddy = 1.0 + 0.18 * std::sin(kTwoPi * strouhal * st.simTimeS + 0.04 * aftDist);

        // Burble: net downdraft (+down in NED) + forward air entrainment (headwind deficit behind stern)
        const double downMs = 0.14 * uWod * env * eddy;
        const double deficitMs = 0.12 * uWod * env;
        const double sideMs = 0.03 * uWod * env * std::cos(kTwoPi * strouhal * 0.7 * st.simTimeS + 0.03 * aftDist);

        const double stbdN = -bowE;
        const double stbdE = bowN;
        burbleOutNed[0] += deficitMs * bowN + sideMs * stbdN;
        burbleOutNed[1] += deficitMs * bowE + sideMs * stbdE;
        burbleOutNed[2] += downMs;
    }
}

std::vector<CarrierState> CarrierFleet::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<CarrierState> out;
    out.reserve(carriers_.size());
    for (const Entry& e : carriers_) out.push_back(e.state);
    return out;
}

CarrierVisualOverlayState CarrierFleet::visualOverlay(CarrierId id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Entry& e : carriers_) {
        if (e.state.id == id || (id == kNoCarrier)) return e.overlay;
    }
    return CarrierVisualOverlayState{};
}

void CarrierFleet::updateVisualWire(CarrierId id, int wire1To4, bool engaged,
                                    const double hookShipLocal[3], double tensionN) {
    if (wire1To4 < 1 || wire1To4 > static_cast<int>(CarrierGeometry::kWireCount)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        if (e.state.id == id) {
            const std::size_t idx = static_cast<std::size_t>(wire1To4 - 1);
            e.overlay.wireEngaged[idx] = engaged;
            e.overlay.wireTensionN[idx] = engaged ? tensionN : 0.0;
            if (engaged && hookShipLocal) {
                e.overlay.wireHookShipLocal[idx] = {hookShipLocal[0], hookShipLocal[1], hookShipLocal[2]};
            }
            return;
        }
    }
}

void CarrierFleet::updateVisualCatapult(CarrierId id, int cat0To3, bool firing, double progress01) {
    if (cat0To3 < 0 || cat0To3 >= static_cast<int>(CarrierGeometry::kCatapultCount)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        if (e.state.id == id) {
            const std::size_t idx = static_cast<std::size_t>(cat0To3);
            e.overlay.catapultFiring[idx] = firing;
            e.overlay.catapultShuttleProgress[idx] = std::clamp(progress01, 0.0, 1.0);
            return;
        }
    }
}

void CarrierFleet::updateVisualIflols(CarrierId id, double meatballNorm, bool waveOff, bool cutLights) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Entry& e : carriers_) {
        if (e.state.id == id) {
            e.overlay.meatballNorm = std::clamp(meatballNorm, -1.0, 1.0);
            e.overlay.waveOffLights = waveOff || e.state.foulDeck;
            e.overlay.cutLights = cutLights;
            return;
        }
    }
}

// ============================================================================
// CarrierGroundProvider
// ============================================================================

CarrierGroundProvider::CarrierGroundProvider(std::shared_ptr<const CarrierFleet> fleet,
                                             std::shared_ptr<const sim::GroundProvider> baseGround)
    : fleet_(std::move(fleet)),
      base_(baseGround ? std::move(baseGround) : std::make_shared<sim::FlatGround>(0.0)),
      baseMoving_(dynamic_cast<const sim::MovingGroundProviderV1*>(base_.get())) {}

double CarrierGroundProvider::heightAboveEllipsoidM(double latitudeRad, double longitudeRad) const {
    double deckH = 0.0;
    if (fleet_ && fleet_->deckElevationAt(latitudeRad, longitudeRad, deckH)) return deckH;
    return base_->heightAboveEllipsoidM(latitudeRad, longitudeRad);
}

std::optional<double> CarrierGroundProvider::knownHeightAboveEllipsoidM(double latitudeRad,
                                                                        double longitudeRad) const {
    double deckH = 0.0;
    if (fleet_ && fleet_->deckElevationAt(latitudeRad, longitudeRad, deckH)) return deckH;
    return base_->knownHeightAboveEllipsoidM(latitudeRad, longitudeRad);
}

void CarrierGroundProvider::profile(double lat0, double lon0, double lat1, double lon1,
                                    int n, double spacingM, double* out) const {
    base_->profile(lat0, lon0, lat1, lon1, n, spacingM, out);
    if (!fleet_ || fleet_->carrierCount() == 0 || n <= 0 || !out) return;
    sim::GroundProvider::greatCircle(lat0, lon0, lat1, lon1, n, [&](int i, double lat, double lon) {
        double deckH = 0.0;
        if (fleet_->deckElevationAt(lat, lon, deckH)) out[i] = std::max(out[i], deckH);
    });
}

double CarrierGroundProvider::pointHeightAboveEllipsoidM(double latitudeRad, double longitudeRad) const {
    double deckH = 0.0;
    if (fleet_ && fleet_->carrierCount() > 0 && fleet_->deckElevationAt(latitudeRad, longitudeRad, deckH)) return deckH;
    return base_->pointHeightAboveEllipsoidM(latitudeRad, longitudeRad);
}

double CarrierGroundProvider::resolutionM() const noexcept {
    return fleet_ && fleet_->carrierCount() > 0 ? 1.0 : base_->resolutionM();
}

bool CarrierGroundProvider::sampleMovingGroundV1(double latitudeRad, double longitudeRad, double altMslM,
                                                 sim::MovingGroundSampleV1& out) const noexcept {
    out = sim::MovingGroundSampleV1{};
    if (fleet_ && fleet_->carrierCount() > 0 && altMslM <= 200.0) {
        DeckContactSample sample{};
        if (fleet_->sampleDeckContact(latitudeRad, longitudeRad, altMslM, sample) && sample.isCarrierDeck) {
            out.active = true;
            out.heightAboveEllipsoidM = sample.deckHeightMslM;
            for (int k = 0; k < 3; ++k) {
                out.normalEcef[k] = sample.deckNormalEcef[k];
                out.velocityEcefMs[k] = sample.deckVelocityEcefMs[k];
                out.angularVelEcefRadS[k] = sample.deckAngularVelEcefRadS[k];
                out.velocityNedMs[k] = sample.deckVelocityNedMs[k];
            }
            return true;
        }
    }
    if (baseMoving_) {
        return baseMoving_->sampleMovingGroundV1(latitudeRad, longitudeRad, altMslM, out);
    }
    return false;
}

// ============================================================================
// CarrierDeckEffect
// ============================================================================

CarrierDeckEffectConfig CarrierDeckEffectConfig::forAircraft(std::string_view aircraftId) noexcept {
    CarrierDeckEffectConfig cfg{};
    // Strip optional "jsbsim:" prefix and normalize lowercase alphanumeric stem
    if (const auto colon = aircraftId.rfind(':'); colon != std::string_view::npos) {
        aircraftId = aircraftId.substr(colon + 1);
    }
    char buf[32]{};
    std::size_t n = 0;
    for (char c : aircraftId) {
        if (n + 1 >= sizeof(buf)) break;
        if (c >= 'A' && c <= 'Z') buf[n++] = static_cast<char>(c - 'A' + 'a');
        else if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) buf[n++] = c;
    }
    const std::string_view key(buf, n);
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    if (key == "fa18c") {
        // Synchronized 1:1 with fa18c.glb measured aft keel belly (z=+0.541 m at x=-4.65 m)
        // and real F/A-18C ~7.0 ft (2.15 m) arresting shank sitting flush at the aft nozzle exit (x=-6.80 m).
        cfg.hookPivotBodyM[0] = -4.65; cfg.hookPivotBodyM[1] = 0.0; cfg.hookPivotBodyM[2] = 0.520;
        cfg.hookLengthM = 2.15;
        cfg.hookMaxDeployRad = 56.0 * kDeg;
        cfg.referenceMassKg = 16000.0;
    } else if (key == "ea18g") {
        // Synchronized 1:1 with ea18g.glb measured aft keel belly (z=+0.884 m at x=-4.65 m)
        // and aft nozzle exit (x=-6.66 m).
        cfg.hookPivotBodyM[0] = -4.65; cfg.hookPivotBodyM[1] = 0.0; cfg.hookPivotBodyM[2] = 0.865;
        cfg.hookLengthM = 2.10;
        cfg.hookMaxDeployRad = 56.0 * kDeg;
        cfg.referenceMassKg = 21500.0;
    } else if (key == "su33" || key == "j15") {
        cfg.hookPivotBodyM[0] = -5.50; cfg.hookPivotBodyM[1] = 0.0; cfg.hookPivotBodyM[2] = 0.070;
        cfg.hookLengthM = 2.80;
        cfg.hookMaxDeployRad = 55.0 * kDeg;
        cfg.referenceMassKg = 24500.0;
    } else if (key == "f14d") {
        cfg.hookPivotBodyM[0] = -5.30; cfg.hookPivotBodyM[1] = 0.0; cfg.hookPivotBodyM[2] = 0.650;
        cfg.hookLengthM = 2.60;
        cfg.hookMaxDeployRad = 55.0 * kDeg;
        cfg.referenceMassKg = 25000.0;
    } else if (key == "rafalem") {
        cfg.hookPivotBodyM[0] = -4.40; cfg.hookPivotBodyM[1] = 0.0; cfg.hookPivotBodyM[2] = 0.455;
        cfg.hookLengthM = 2.20;
        cfg.hookMaxDeployRad = 52.0 * kDeg;
        cfg.referenceMassKg = 15500.0;
    } else if (key == "f35c") {
        cfg.hookPivotBodyM[0] = -4.50; cfg.hookPivotBodyM[1] = 0.0; cfg.hookPivotBodyM[2] = 0.365;
        cfg.hookLengthM = 2.35;
        cfg.hookMaxDeployRad = 52.0 * kDeg;
        cfg.referenceMassKg = 22000.0;
    }
    return cfg;
}

CarrierDeckEffect::CarrierDeckEffect(std::shared_ptr<CarrierFleet> fleet,
                                     const CarrierDeckEffectConfig& config)
    : fleet_(std::move(fleet)), cfg_(config) {}

void CarrierDeckEffect::onReset() {
    std::lock_guard<std::mutex> lock(mutex_);
    tel_ = CarrierDeckTelemetry{};
    hookCommanded_ = false;
    hookCmdAngleRad_ = 0.0;
    hookAngleRad_ = 0.0;
    hookAngleRateRadS_ = 0.0;
    fireRequested_ = false;
    tensionTimerS_ = 0.0;
    holdbackChargeTimerS_ = 0.0;
    holdbackReleaseLoadN_ = 0.0;
    calibratedMeanShuttleForceN_ = 0.0;
    holdbackLoading_ = false;
    strokeStartS_ = -1.0;
    strokeStartSpeedMs_ = 0.0;
    wireEngageSpeedMs_ = 0.0;
    wireEngageAlongM_ = 0.0;
    arrestRetractTimerS_ = 0.0;
    prevHookValid_ = false;
    prevSimTimeS_ = -1.0;
    weightCached_ = false;
    weightLbs_ = {};
}

void CarrierDeckEffect::armCatapult(int catIndex, double targetEndAirspeedMs) {
    std::lock_guard<std::mutex> lock(mutex_);
    tel_.catapultIndex = std::clamp(catIndex, 0, static_cast<int>(CarrierGeometry::kCatapultCount) - 1);
    tel_.catapultPhase = CatapultPhase::Hookup;
    tel_.catapultStrokeM = 0.0;
    tel_.catapultForceN = 0.0;
    tel_.catapultPeakG = 0.0;
    tel_.catapultEndAirspeedMs = 0.0;
    tel_.catapultStrokeDurationS = 0.0;
    tel_.wheelChocksEngaged = false;
    tel_.holdbackTensionN = 0.0;
    if (targetEndAirspeedMs > 30.0) cfg_.targetCatapultEndAirspeedMs = targetEndAirspeedMs;
    fireRequested_ = false;
    tensionTimerS_ = 0.0;
    holdbackChargeTimerS_ = 0.0;
    holdbackReleaseLoadN_ = 0.0;
    calibratedMeanShuttleForceN_ = 0.0;
    holdbackLoading_ = false;
    strokeStartS_ = -1.0;
}

void CarrierDeckEffect::armStobarSpot(int spotIndex) {
    armCatapult(std::clamp(spotIndex, 0, static_cast<int>(CarrierGeometry::kMaxStobarSpots) - 1), 0.0);
}

void CarrierDeckEffect::fireCatapult() {
    std::lock_guard<std::mutex> lock(mutex_);
    fireRequested_ = true;
}

void CarrierDeckEffect::releaseWheelChocks() {
    fireCatapult();
}

void CarrierDeckEffect::abortCatapult() {
    std::lock_guard<std::mutex> lock(mutex_);
    tel_.catapultPhase = CatapultPhase::Aborted;
    tel_.catapultForceN = 0.0;
    tel_.wheelChocksEngaged = false;
    tel_.holdbackTensionN = 0.0;
    fireRequested_ = false;
    holdbackLoading_ = false;
    if (fleet_ && tel_.carrierId != kNoCarrier && tel_.catapultIndex >= 0) {
        fleet_->updateVisualCatapult(tel_.carrierId, tel_.catapultIndex, false, 0.0);
    }
}

void CarrierDeckEffect::setHookCommand(bool deploy, bool immediate) {
    std::lock_guard<std::mutex> lock(mutex_);
    hookCommanded_ = deploy;
    if (immediate) {
        tel_.hookDeployed01 = deploy ? 1.0 : 0.0;
        hookCmdAngleRad_ = deploy ? cfg_.hookMaxDeployRad : 0.0;
        hookAngleRad_ = hookCmdAngleRad_;
        hookAngleRateRadS_ = 0.0;
    }
    if (deploy) {
        if (tel_.arrestPhase == ArrestPhase::Stowed || tel_.arrestPhase == ArrestPhase::Released ||
            tel_.arrestPhase == ArrestPhase::Bolter) {
            tel_.arrestPhase = ArrestPhase::Deployed;
            tel_.wireCaught = 0;
            tel_.wireRunoutM = 0.0;
            tel_.wireCableTensionN = 0.0;
            tel_.bolterDetected = false;
        }
    } else {
        if (tel_.arrestPhase == ArrestPhase::Deployed || tel_.arrestPhase == ArrestPhase::Bolter) {
            tel_.arrestPhase = ArrestPhase::Stowed;
        } else if (tel_.arrestPhase == ArrestPhase::Arrested) {
            if (fleet_ && tel_.carrierId != kNoCarrier && tel_.wireCaught >= 1) {
                fleet_->updateVisualWire(tel_.carrierId, tel_.wireCaught, false, nullptr, 0.0);
            }
            tel_.arrestPhase = ArrestPhase::Released;
            tel_.wireCaught = 0;
            tel_.wireCableTensionN = 0.0;
        }
    }
}

void CarrierDeckEffect::releaseArrestment() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fleet_ && tel_.carrierId != kNoCarrier && tel_.wireCaught >= 1) {
        fleet_->updateVisualWire(tel_.carrierId, tel_.wireCaught, false, nullptr, 0.0);
    }
    tel_.arrestPhase = hookCommanded_ ? ArrestPhase::Deployed : ArrestPhase::Stowed;
    tel_.wireCaught = 0;
    tel_.wireRunoutM = 0.0;
    tel_.wireCableTensionN = 0.0;
    tel_.bolterDetected = false;
}

CarrierDeckTelemetry CarrierDeckEffect::telemetry() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return tel_;
}

void CarrierDeckEffect::apply(EffectContext& ctx) {
    if (!fleet_ || fleet_->carrierCount() == 0) return;

    std::lock_guard<std::mutex> lock(mutex_);
    const sim::VehicleState& s = ctx.state;
    const double dt = std::max(ctx.dt, 1e-4);

    // Resolve target carrier: explicit config first, then active engaged/launching ship, then nearest ship in fleet.
    CarrierState carrier{};
    bool haveCarrier = false;
    if (cfg_.carrierId != kNoCarrier) {
        haveCarrier = fleet_->carrierState(cfg_.carrierId, carrier);
    }
    if (!haveCarrier && tel_.carrierId != kNoCarrier &&
        (tel_.catapultPhase == CatapultPhase::Hookup ||
         tel_.catapultPhase == CatapultPhase::Tension ||
         tel_.catapultPhase == CatapultPhase::Stroke ||
         tel_.arrestPhase == ArrestPhase::Engaged ||
         tel_.arrestPhase == ArrestPhase::Arrested)) {
        haveCarrier = fleet_->carrierState(tel_.carrierId, carrier);
    }
    if (!haveCarrier) {
        haveCarrier = fleet_->nearestCarrierState(s.positionEcef, s.latitudeRad, s.longitudeRad, carrier);
    }
    if (!haveCarrier) return;
    tel_.carrierId = carrier.id;

    // Crashed or diverged wrecks must immediately release any engaged arresting wire
    // and never apply live catapult, holdback, or hook forces.
    if (s.crashed || s.diverged) {
        if (tel_.wireCaught >= 1) {
            fleet_->updateVisualWire(carrier.id, tel_.wireCaught, false, nullptr, 0.0);
        }
        tel_.catapultForceN = 0.0;
        tel_.holdbackTensionN = 0.0;
        tel_.wireCableTensionN = 0.0;
        tel_.wheelChocksEngaged = false;
        prevHookValid_ = false;
        return;
    }

    // Cache live aircraft mass from JSBSim
    if (!weightCached_) {
        weightLbs_ = ctx.property("inertia/weight-lbs");
        weightCached_ = true;
    }
    double massKg = cfg_.referenceMassKg;
    if (weightLbs_.valid()) {
        const double w = weightLbs_.get() * kLbsToKg;
        if (std::isfinite(w) && w > 500.0 && w < 500000.0) massKg = w;
    }

    // Ambient wind vector in NED (meteorological windDirectionDeg = FROM)
    const double windDirRad = units::degreesToRadians(ctx.environment.windDirectionDeg);
    const double ambientWindNed[3] = {
        -ctx.environment.windSpeedMs * std::cos(windDirRad),
        -ctx.environment.windSpeedMs * std::sin(windDirRad),
        0.0
    };

    // 1. Stern ramp burble airwake downdraft
    tel_.burbleDownMs = 0.0;
    if (cfg_.enableBurble) {
        double burbleNed[3] = {0.0, 0.0, 0.0};
        fleet_->sampleBurbleWindNed(s.latitudeRad, s.longitudeRad, s.altitudeMslM,
                                    ambientWindNed, burbleNed);
        if (norm3(burbleNed) > 1e-4) {
            ctx.addWindNed(burbleNed[0], burbleNed[1], burbleNed[2]);
            tel_.burbleDownMs = burbleNed[2];
        }
    }

    // Sample exact 6-DOF moving deck beneath aircraft CG
    const bool wetDeck = ctx.environment.precipitation > 0.05;
    const DeckContactSample deck = carrier_math::sampleDeckContactGeodetic(
        carrier, s.latitudeRad, s.longitudeRad, s.altitudeMslM, wetDeck);
    tel_.onCarrierDeck = deck.onDeckFootprint && (s.onGround || deck.heightAboveDeckM < 3.0);

    // Relative velocity wrt moving deck point in NED
    const double vRelNed[3] = {
        s.velocityNedMs[0] - deck.deckVelocityNedMs[0],
        s.velocityNedMs[1] - deck.deckVelocityNedMs[1],
        s.velocityNedMs[2] - deck.deckVelocityNedMs[2]
    };
    tel_.relativeDeckSpeedMs = std::hypot(vRelNed[0], vRelNed[1]);

    // Body <-> NED rotation matrix from aircraft Euler angles
    double rBodyToNed[9];
    carrier_math::eulerToRotationShipToNed(s.eulerRad[0], s.eulerRad[1], s.eulerRad[2], rBodyToNed);

    auto addNedForceAsBody = [&](const double fNed[3], double fBodyOut[3]) {
        carrier_math::mulMat3TVec(rBodyToNed, fNed, fBodyOut);
        ctx.addForceBody(fBodyOut[0], fBodyOut[1], fBodyOut[2]);
    };

    // Total live engine thrust (N) and maximum live throttle across all engines
    double totalThrustN = 0.0;
    double throttleMax = 0.0;
    for (int i = 0; i < std::min(s.engineCount, sim::VehicleState::kMaxEngines); ++i) {
        if (std::isfinite(s.thrustN[i]) && s.thrustN[i] > 0.0) totalThrustN += s.thrustN[i];
        if (std::isfinite(s.throttlePosition[i]) && s.throttlePosition[i] > throttleMax) throttleMax = s.throttlePosition[i];
    }

    // ------------------------------------------------------------------------
    // 2. Physical CATOBAR (Steam C-13 / EMALS) & STOBAR Wheel-Chock Launch
    // ------------------------------------------------------------------------
    tel_.launchSystem = carrier.geometry.launchSystem;
    if (tel_.catapultPhase == CatapultPhase::Hookup ||
        tel_.catapultPhase == CatapultPhase::Tension ||
        tel_.catapultPhase == CatapultPhase::Stroke) {
        const bool isStobar = (carrier.geometry.launchSystem == LaunchSystemKind::StobarSkiJump) ||
                              (carrier.geometry.activeCatapultCount() == 0);
        if (isStobar) {
            // STOBAR hydraulic wheel-chock holdbacks (PLAN Type 001 Liaoning / Type 002 Shandong):
            // Retractable wheel blocks restrain main gear at spot C1/C2 (105 m) or C3 (195 m)
            // while engines spool to full AB; once dropped, ZERO external catapult thrust is applied
            // and the aircraft accelerates under own jet thrust up the 3-D curved ski-jump ramp.
            const auto spot = carrier.geometry.stobarSpot(static_cast<std::size_t>(std::max(tel_.catapultIndex, 0)));
            const double eSpotShip[3] = {std::cos(spot.headingOffsetRad), std::sin(spot.headingOffsetRad), 0.0};
            double eSpotNed[3];
            carrier_math::mulMat3Vec(carrier.rotationShipToNed, eSpotShip, eSpotNed);

            const double dxShip = deck.shipLocalPosM[0] - spot.startX;
            const double dyShip = deck.shipLocalPosM[1] - spot.startY;
            const double sSpot = dxShip * eSpotShip[0] + dyShip * eSpotShip[1];
            const double vAlong = dot3(vRelNed, eSpotNed);
            tel_.catapultStrokeM = std::max(0.0, sSpot);

            if (tel_.catapultPhase == CatapultPhase::Hookup || tel_.catapultPhase == CatapultPhase::Tension) {
                tel_.wheelChocksEngaged = true;
                tel_.catapultForceN = 0.0;
                if (throttleMax >= 0.85 || fireRequested_) {
                    tel_.catapultPhase = CatapultPhase::Tension;
                    tensionTimerS_ += dt;
                }
                // Mechanical hydraulic wheel-chock pocket resists forward thrust while raised;
                // lateral restraint and weight support come natively from JSBSim FGLGear on the moving deck.
                const double fChock = std::clamp(-totalThrustN - massKg * (32.0 * sSpot + 12.0 * vAlong),
                                                 -3.0 * massKg * kG, 1.5 * massKg * kG);
                const double fNed[3] = {fChock * eSpotNed[0], fChock * eSpotNed[1], fChock * eSpotNed[2]};
                double fBody[3];
                addNedForceAsBody(fNed, fBody);
                tel_.holdbackTensionN = std::max(0.0, -fChock);

                const bool readyToDropChocks = (fireRequested_ && tensionTimerS_ >= 0.15) ||
                                               (throttleMax >= 0.90 && tensionTimerS_ >= 0.45);
                if (readyToDropChocks) {
                    tel_.catapultPhase = CatapultPhase::Stroke;
                    tel_.wheelChocksEngaged = false;
                    tel_.holdbackTensionN = 0.0;
                    strokeStartS_ = ctx.simTime;
                    strokeStartSpeedMs_ = std::max(0.0, vAlong);
                }
            } else if (tel_.catapultPhase == CatapultPhase::Stroke) {
                // Wheel chocks dropped flush into deck: pure own-engine takeoff run up the 3-D ski-jump!
                const double runT = std::max(0.0, ctx.simTime - strokeStartS_);
                tel_.wheelChocksEngaged = false;
                tel_.holdbackTensionN = 0.0;
                tel_.catapultForceN = 0.0;
                tel_.catapultStrokeDurationS = runT;
                const double gLong = std::max(0.0, s.accelerationBodyMs2[0] / kG);
                tel_.catapultPeakG = std::max(tel_.catapultPeakG, gLong);

                if (sSpot >= spot.runLengthM - 0.5 || !deck.onDeckFootprint || (!s.onGround && sSpot > 35.0)) {
                    tel_.catapultPhase = CatapultPhase::Released;
                    tel_.catapultEndAirspeedMs = s.airspeedTrueMs;
                }
            }
        } else {
            // CATOBAR physical launch: mechanical holdback bar release threshold + open-loop
            // steam C-13 cylinder adiabatic expansion OR EMALS flat linear-motor thrust profile.
            tel_.wheelChocksEngaged = false;
            const auto cat = carrier.geometry.catapultTrack(static_cast<std::size_t>(std::max(tel_.catapultIndex, 0)));
            const double eCatShip[3] = {std::cos(cat.headingOffsetRad), std::sin(cat.headingOffsetRad), 0.0};
            const double eLatShip[3] = {-std::sin(cat.headingOffsetRad), std::cos(cat.headingOffsetRad), 0.0};
            double eCatNed[3], eLatNed[3];
            carrier_math::mulMat3Vec(carrier.rotationShipToNed, eCatShip, eCatNed);
            carrier_math::mulMat3Vec(carrier.rotationShipToNed, eLatShip, eLatNed);

            const double dxShip = deck.shipLocalPosM[0] - cat.startX;
            const double dyShip = deck.shipLocalPosM[1] - cat.startY;
            const double sCat = dxShip * eCatShip[0] + dyShip * eCatShip[1];
            const double yCat = dxShip * eLatShip[0] + dyShip * eLatShip[1];
            const double vAlong = dot3(vRelNed, eCatNed);
            const double vLat = dot3(vRelNed, eLatNed);
            const double catHeadingNed = wrapTwoPi(carrier.yawRad + cat.headingOffsetRad);
            const double yawErr = wrapPi(catHeadingNed - s.eulerRad[2]);

            tel_.catapultStrokeM = std::max(0.0, sCat);

            if (tel_.catapultPhase == CatapultPhase::Hookup || tel_.catapultPhase == CatapultPhase::Tension) {
                if (throttleMax >= 0.85 || fireRequested_) {
                    tel_.catapultPhase = CatapultPhase::Tension;
                    tensionTimerS_ += dt;
                }
                // Mechanical holdback fitting calibrated release load (e.g. ~290 kN for 16 t F/A-18C).
                holdbackReleaseLoadN_ = std::max(1.45 * totalThrustN, 1.95 * massKg * kG);

                const bool triggerFire = (fireRequested_ && tensionTimerS_ >= 0.15) ||
                                         (throttleMax >= 0.88 && tensionTimerS_ >= 0.35);
                if (triggerFire) {
                    holdbackLoading_ = true;
                    holdbackChargeTimerS_ += dt;
                }
                // Pre-release steam valve / EMALS stator energization pulls forward against holdback bar.
                const double chargeFrac = holdbackLoading_ ? std::clamp(holdbackChargeTimerS_ / 0.10, 0.0, 1.25) : 0.0;
                const double shuttlePreloadN = chargeFrac * holdbackReleaseLoadN_;
                const double axialTensionN = totalThrustN + shuttlePreloadN;

                if (holdbackLoading_ && axialTensionN >= holdbackReleaseLoadN_) {
                    // Holdback bar reaches calibrated release tension and snaps cleanly to zero!
                    // Weight Board calibrates cylinder pressure / EMALS current ONCE at release
                    // from gross weight & WOD; zero closed-loop velocity tracking during stroke.
                    const double strokeLen = std::max(cat.strokeM, 50.0);
                    const double wodHead = (deck.deckVelocityNedMs[0] - ambientWindNed[0]) * eCatNed[0] +
                                           (deck.deckVelocityNedMs[1] - ambientWindNed[1]) * eCatNed[1];
                    const double massScale = std::sqrt(std::clamp(massKg / std::max(cfg_.referenceMassKg, 1000.0), 0.75, 1.55));
                    // Calibrate catapult end-speed for non-standard ambient air density (hot/low-pressure days
                    // require higher TAS for identical lift/CAS margin off the bow; exact 1.0 at ISA sea level).
                    const double tSl = (std::isfinite(ctx.environment.temperatureSeaLevelK) &&
                                        ctx.environment.temperatureSeaLevelK > 180.0 &&
                                        ctx.environment.temperatureSeaLevelK < 340.0)
                                           ? ctx.environment.temperatureSeaLevelK
                                           : 288.15;
                    const double pSl = (std::isfinite(ctx.environment.pressureSeaLevelPa) &&
                                        ctx.environment.pressureSeaLevelPa > 50000.0 &&
                                        ctx.environment.pressureSeaLevelPa < 120000.0)
                                           ? ctx.environment.pressureSeaLevelPa
                                           : 101325.0;
                    const double rhoDensityScale = (tSl == 288.15 && pSl == 101325.0)
                                                       ? 1.0
                                                       : std::sqrt(std::clamp(1.225 / (pSl / (287.05287 * tSl)), 0.78, 1.32));
                    const double targetAirspeed =
                        std::max(cfg_.targetCatapultEndAirspeedMs, cfg_.targetCatapultEndAirspeedMs * massScale) * rhoDensityScale;
                    const double targetDeckEndSpeed = std::max(54.0, targetAirspeed - std::max(wodHead, 0.0));
                    const double v0 = std::max(vAlong, 0.0);

                    const double fKineticMean = 0.5 * massKg * std::max(targetDeckEndSpeed * targetDeckEndSpeed - v0 * v0, 0.0) / strokeLen;
                    // Account for open-loop mean aero drag + tire rolling resistance minus aircraft engine thrust
                    const double fAeroRollLossEst = 0.14 * massKg * kG;
                    const double fRawMean = fKineticMean + fAeroRollLossEst - 0.75 * totalThrustN;
                    const double fEnergyCap = (carrier.geometry.maxLaunchEnergyJ > 1.0e6)
                                                  ? (carrier.geometry.maxLaunchEnergyJ / strokeLen)
                                                  : (4.5 * massKg * kG);
                    calibratedMeanShuttleForceN_ = std::clamp(fRawMean, 1.15 * massKg * kG, std::min(fEnergyCap, 4.4 * massKg * kG));

                    tel_.catapultPhase = CatapultPhase::Stroke;
                    tel_.holdbackTensionN = 0.0;
                    holdbackLoading_ = false;
                    strokeStartS_ = ctx.simTime;
                    strokeStartSpeedMs_ = v0;
                } else {
                    // Holdback rod restrains nose gear at shuttle start while nose gear rides in track slot
                    const double fRestrain = std::clamp(-totalThrustN - massKg * (42.0 * sCat + 15.0 * vAlong),
                                                        -5.0 * massKg * kG, 3.0 * massKg * kG);
                    const double fSlotLat = std::clamp(-massKg * (35.0 * yCat + 12.0 * vLat),
                                                       -3.0 * massKg * kG, 3.0 * massKg * kG);
                    const double fNed[3] = {
                        fRestrain * eCatNed[0] + fSlotLat * eLatNed[0],
                        fRestrain * eCatNed[1] + fSlotLat * eLatNed[1],
                        fRestrain * eCatNed[2] + fSlotLat * eLatNed[2]
                    };
                    double fBody[3];
                    addNedForceAsBody(fNed, fBody);
                    const double yawTorque = std::clamp(massKg * 16.0 * yawErr - massKg * 5.0 * s.angularRateBodyRadS[2],
                                                        -2.0e5, 2.0e5);
                    ctx.addMomentBody(0.0, 0.0, yawTorque);
                    tel_.holdbackTensionN = axialTensionN;
                    tel_.catapultForceN = shuttlePreloadN;
                }
            } else if (tel_.catapultPhase == CatapultPhase::Stroke) {
                const double strokeT = std::max(0.0, ctx.simTime - strokeStartS_);
                const double strokeLen = std::max(cat.strokeM, 50.0);
                const double xi = std::clamp(sCat / strokeLen, 0.0, 1.0);

                // Open-loop physical force profile (NO velocity-tracking error feedback):
                //  - Steam C-13: rapid 0.08 s valve opening, 1.38x early cylinder pressure peak, adiabatic expansion decay to 0.66x.
                //  - EMALS LIM: smooth 0.15 s inverter ramp-in, flat 1.04x constant-force plateau, lower peak airframe G.
                double profile = 1.0;
                if (carrier.geometry.launchSystem == LaunchSystemKind::SteamCatapult) {
                    const double valveRamp = strokeT < 0.08 ? std::sin(0.5 * kPi * (strokeT / 0.08)) : 1.0;
                    const double expansion = 1.38 - 0.72 * xi;
                    const double waterBrake = xi > 0.96 ? std::max(0.0, (1.0 - xi) / 0.04) : 1.0;
                    profile = valveRamp * expansion * waterBrake;
                } else {
                    const double currentRamp = strokeT < 0.15 ? std::sin(0.5 * kPi * (strokeT / 0.15)) : 1.0;
                    const double eddyBrake = xi > 0.96 ? std::max(0.0, (1.0 - xi) / 0.04) : 1.0;
                    profile = currentRamp * 1.04 * eddyBrake;
                }

                const double fShuttle = std::clamp(calibratedMeanShuttleForceN_ * profile, 0.0, 5.0 * massKg * kG);
                // Nose launch-bar rail slot keeps nose gear tracking the catapult channel
                const double fLat = std::clamp(-massKg * (35.0 * yCat + 12.0 * vLat),
                                               -3.0 * massKg * kG, 3.0 * massKg * kG);
                const double fNed[3] = {
                    fShuttle * eCatNed[0] + fLat * eLatNed[0],
                    fShuttle * eCatNed[1] + fLat * eLatNed[1],
                    fShuttle * eCatNed[2] + fLat * eLatNed[2]
                };
                double fBody[3];
                addNedForceAsBody(fNed, fBody);

                const double yawTorque = std::clamp(massKg * 18.0 * yawErr - massKg * 6.0 * s.angularRateBodyRadS[2],
                                                    -2.5e5, 2.5e5);
                ctx.addMomentBody(0.0, 0.0, yawTorque);

                tel_.holdbackTensionN = 0.0;
                tel_.catapultForceN = fShuttle;
                tel_.catapultStrokeDurationS = strokeT;
                const double gLong = (fShuttle + totalThrustN) / (massKg * kG);
                tel_.catapultPeakG = std::max(tel_.catapultPeakG, gLong);
                fleet_->updateVisualCatapult(carrier.id, tel_.catapultIndex, true, xi);

                // Release at shuttle brake end or bow edge
                if (sCat >= strokeLen || !deck.onDeckFootprint) {
                    tel_.catapultPhase = CatapultPhase::Released;
                    tel_.catapultEndAirspeedMs = s.airspeedTrueMs;
                    tel_.catapultForceN = 0.0;
                    fleet_->updateVisualCatapult(carrier.id, tel_.catapultIndex, false, 1.0);
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // 3. Genuine 2nd-Order Tailhook Arm ODE, Deck Contact/Friction/Bounce &
    //    Strict Physical 3/4-Wire Mk 7 / AAG Arrestment Physics
    // ------------------------------------------------------------------------
    const double maxAng = std::max(cfg_.hookMaxDeployRad, 0.25);
    const double cmdRateRadS = cfg_.hookDeployRatePerS * maxAng;
    const double desiredAngleRad = hookCommanded_ ? maxAng : 0.0;
    if (hookCmdAngleRad_ < desiredAngleRad) {
        hookCmdAngleRad_ = std::min(desiredAngleRad, hookCmdAngleRad_ + cmdRateRadS * dt);
    } else if (hookCmdAngleRad_ > desiredAngleRad) {
        hookCmdAngleRad_ = std::max(desiredAngleRad, hookCmdAngleRad_ - cmdRateRadS * dt);
    }

    // 2nd-order hydraulic hold-down actuator, directional rebound snubber & steel deck contact ODE:
    // Models forged steel shank inertia (I_hook ~ 18 kg*m^2), pressurized nitrogen/hydraulic
    // hold-down spring-damper pressing the shoe onto the non-skid steel deck, directional rebound
    // check-valve snubber (MIL-A-18717 anti-hook-skip damping), realistic low-restitution steel-on-deck
    // contact normal reaction (skipping only on extreme pancake impacts), and Coulomb deck friction.
    constexpr double kHookInertiaKgM2 = 18.0;
    constexpr double kHoldOmega = 9.0;          // rad/s hold-down actuator frequency
    constexpr double kHoldZeta = 0.92;          // damped hydraulic hold-down actuator
    const double kHold = kHookInertiaKgM2 * kHoldOmega * kHoldOmega;
    const double cHold = 2.0 * kHoldZeta * kHoldOmega * kHookInertiaKgM2;
    constexpr double cReboundSnubber = 880.0;   // N*m*s/rad hydraulic upward-recoil snubber orifice
    const double kDeckContact = 16000.0;        // N*m/rad steel-on-deck unilateral normal contact stiffness
    const double cDeckContact = 1650.0;         // N*m*s/rad inelastic steel-deck impact damping

    const int nHookSub = std::max(2, static_cast<int>(std::ceil(dt / 0.005)));
    const double subDt = dt / static_cast<double>(nHookSub);
    double deckNormalAccumN = 0.0;
    double hookShip[3] = {0.0, 0.0, 0.0};
    double prevSubHDeck = 0.0;
    bool prevSubHValid = false;
    for (int sub = 0; sub < nHookSub; ++sub) {
        const double depFrac = std::clamp(hookAngleRad_ / maxAng, 0.0, 1.0);
        carrier_math::tailhookTipInCarrierFrame(s, carrier, cfg_.hookPivotBodyM, cfg_.hookLengthM,
                                                depFrac, maxAng, hookShip);
        const double hDeck = -carrier.geometry.deckHeightMslM - hookShip[2];
        const double effArm = std::max(cfg_.hookLengthM * std::cos(hookAngleRad_), 0.35);
        double tauNet = kHold * (hookCmdAngleRad_ - hookAngleRad_) - cHold * hookAngleRateRadS_;
        // Directional hydraulic snubber damps upward bounce when hook is commanded deployed
        if (hookCommanded_ && hookAngleRateRadS_ < 0.0) {
            tauNet -= cReboundSnubber * hookAngleRateRadS_;
        }
        // Unilateral steel flight-deck contact normal reaction when shoe touches non-skid deck
        const bool overDeck = carrier.geometry.isPointOnDeck(hookShip[0], hookShip[1]);
        if (overDeck && hDeck < 0.0 && hookAngleRad_ > 0.04) {
            const double penM = -hDeck;
            const double penAng = penM / effArm;
            const double penRateRadS = prevSubHValid
                                           ? std::clamp((prevSubHDeck - hDeck) / (subDt * effArm), -12.0, 12.0)
                                           : std::max(0.0, hookAngleRateRadS_);
            const double tauContact = -(kDeckContact * penAng + cDeckContact * std::max(0.0, penRateRadS));
            tauNet += tauContact;
            deckNormalAccumN += std::clamp(-tauContact / std::max(cfg_.hookLengthM, 0.5), 0.0, 18000.0);
        }
        prevSubHDeck = hDeck;
        prevSubHValid = true;
        const double angAcc = std::clamp(tauNet / kHookInertiaKgM2, -90.0, 90.0);
        hookAngleRateRadS_ = std::clamp(hookAngleRateRadS_ + angAcc * subDt, -10.0, 10.0);
        hookAngleRad_ += hookAngleRateRadS_ * subDt;
        // Enforce unilateral steel deck geometric barrier with low steel-on-steel restitution (~0.10)
        if (overDeck && hookAngleRad_ > 0.04) {
            const double depAfter = std::clamp(hookAngleRad_ / maxAng, 0.0, 1.0);
            double chkShip[3] = {0.0, 0.0, 0.0};
            carrier_math::tailhookTipInCarrierFrame(s, carrier, cfg_.hookPivotBodyM, cfg_.hookLengthM,
                                                    depAfter, maxAng, chkShip);
            const double hAfter = -carrier.geometry.deckHeightMslM - chkShip[2];
            if (hAfter < 0.0) {
                const double corrAng = (-hAfter) / std::max(cfg_.hookLengthM * std::cos(hookAngleRad_), 0.35);
                hookAngleRad_ = std::max(0.0, hookAngleRad_ - corrAng);
                // Low-restitution inelastic deck contact: preserve small skip only on hard slams
                if (hookAngleRateRadS_ > 0.0) {
                    hookAngleRateRadS_ = -0.10 * hookAngleRateRadS_;
                } else {
                    hookAngleRateRadS_ = std::max(hookAngleRateRadS_, -0.35);
                }
            }
        }
        if (hookAngleRad_ < 0.0) {
            hookAngleRad_ = 0.0;
            if (hookAngleRateRadS_ < 0.0) hookAngleRateRadS_ = 0.0;
        } else if (hookAngleRad_ > maxAng) {
            hookAngleRad_ = maxAng;
            if (hookAngleRateRadS_ > 0.0) hookAngleRateRadS_ = 0.0;
        }
    }
    tel_.hookDeployed01 = std::clamp(hookAngleRad_ / maxAng, 0.0, 1.0);

    // Final post-contact live tailhook shoe position in carrier ship-body frame (never penetrates below deck)
    carrier_math::tailhookTipInCarrierFrame(s, carrier, cfg_.hookPivotBodyM, cfg_.hookLengthM,
                                            tel_.hookDeployed01, maxAng, hookShip);
    if (carrier.geometry.isPointOnDeck(hookShip[0], hookShip[1])) {
        const double deckZ = -carrier.geometry.deckHeightMslM;
        if (hookShip[2] > deckZ) hookShip[2] = deckZ;
    }
    for (int k = 0; k < 3; ++k) tel_.hookTipShipLocal[k] = hookShip[k];

    // Physical Coulomb steel-on-non-skid sliding friction drag & nose-down moment while hook drags on deck
    const double meanDeckNormalN = deckNormalAccumN / static_cast<double>(nHookSub);
    if (meanDeckNormalN > 50.0 && tel_.relativeDeckSpeedMs > 1.0) {
        const double dragN = std::clamp(0.28 * meanDeckNormalN, 0.0, 6500.0);
        const double vMag = std::max(tel_.relativeDeckSpeedMs, 1.0);
        const double fFricNed[3] = {
            -dragN * (vRelNed[0] / vMag),
            -dragN * (vRelNed[1] / vMag),
            0.0
        };
        double fFricBody[3];
        addNedForceAsBody(fFricNed, fFricBody);
        double mFricBody[3];
        carrier_math::cross3(cfg_.hookPivotBodyM, fFricBody, mFricBody);
        ctx.addMomentBody(0.15 * mFricBody[0], 0.15 * mFricBody[1], 0.25 * mFricBody[2]);
    }

    double hookAlongM = 0.0, hookCrossM = 0.0;
    carrier.geometry.shipToAngled(hookShip[0], hookShip[1], hookAlongM, hookCrossM);
    const double hookHeightAboveDeckM = -carrier.geometry.deckHeightMslM - hookShip[2];

    const double aAng = carrier.geometry.angledDeckRad();
    const double eAngShip[3] = {std::cos(aAng), std::sin(aAng), 0.0};
    double eAngNed[3];
    carrier_math::mulMat3Vec(carrier.rotationShipToNed, eAngShip, eAngNed);
    const double vAlongAngled = dot3(vRelNed, eAngNed);

    const std::size_t nWires = carrier.geometry.activeWireCount();

    // Continuous swept segment test against active cross-deck pendants (raised ~0.12 m on wire supports;
    // strictly requires actuator commanded deployed, hook clear of stowed recess, AND physical shoe
    // intersection heightAtWire <= 0.24 m — ZERO midair capture! Note: when dragging on deck at high
    // landing pitch, the steel deck supports the shank at a shallow ~8..25 deg angle so hookDeployed01
    // naturally drops below 0.45 while hookCmdAngleRad_ remains fully deployed).
    if (tel_.arrestPhase == ArrestPhase::Deployed &&
        hookCmdAngleRad_ >= 0.60 * maxAng && hookAngleRad_ >= 0.05 &&
        tel_.catapultPhase == CatapultPhase::Idle && prevHookValid_ &&
        s.simTime > prevSimTimeS_ && (s.simTime - prevSimTimeS_) < 0.25 &&
        vAlongAngled > 10.0) {
        for (std::size_t w = 0; w < nWires; ++w) {
            const double sWire = carrier.geometry.wireStationAlongM(w);
            if (prevHookAlongM_ <= sWire + 0.25 && hookAlongM >= sWire - 0.12 &&
                hookAlongM > prevHookAlongM_ + 1e-4) {
                const double frac = std::clamp((sWire - prevHookAlongM_) / (hookAlongM - prevHookAlongM_), 0.0, 1.0);
                const double crossAtWire = prevHookCrossM_ + frac * (hookCrossM - prevHookCrossM_);
                const double heightAtWire = prevHookHeightM_ + frac * (hookHeightAboveDeckM - prevHookHeightM_);
                if (std::abs(crossAtWire) <= carrier.geometry.wireHalfSpanM &&
                    heightAtWire >= -0.20 && heightAtWire <= 0.24 && deck.heightAboveDeckM >= -0.5) {
                    tel_.arrestPhase = ArrestPhase::Engaged;
                    tel_.wireCaught = static_cast<int>(w) + 1;
                    tel_.wireRunoutM = std::max(0.0, hookAlongM - sWire);
                    tel_.wirePeakG = 0.0;
                    tel_.bolterDetected = false;
                    wireEngageSpeedMs_ = std::max(vAlongAngled, 15.0);
                    wireEngageAlongM_ = sWire;
                    arrestRetractTimerS_ = 0.0;
                    break;
                }
            }
        }
    }

    // Bolter detection: touched down on angled deck past last wire (or hook stowed past target wire)
    const double bolterStationM = (tel_.arrestPhase == ArrestPhase::Stowed)
                                      ? carrier.geometry.wireStationAlongM(carrier.geometry.targetWireIdx()) + 3.0
                                      : carrier.geometry.wireStationAlongM(nWires - 1) + 4.5;
    if ((tel_.arrestPhase == ArrestPhase::Deployed || tel_.arrestPhase == ArrestPhase::Stowed) &&
        tel_.catapultPhase == CatapultPhase::Idle &&
        deck.onDeckFootprint && (s.onGround || deck.heightAboveDeckM < 3.0) &&
        deck.angledAlongM > bolterStationM &&
        vAlongAngled > 18.0) {
        tel_.arrestPhase = ArrestPhase::Bolter;
        tel_.bolterDetected = true;
    }

    // Engaged Arresting Gear: Physical Twin V-Cable Runout Tension & Retraction/Unhook
    if (tel_.arrestPhase == ArrestPhase::Engaged && tel_.wireCaught >= 1) {
        const std::size_t wIdx = static_cast<std::size_t>(tel_.wireCaught - 1);
        const auto wire = carrier.geometry.wireEndpoints(wIdx);
        const double pL[3] = {wire.portX, wire.portY, wire.portZ};
        const double pR[3] = {wire.stbdX, wire.stbdY, wire.stbdZ};
        const double pH[3] = {
            hookShip[0],
            hookShip[1],
            std::min(hookShip[2], -carrier.geometry.deckHeightMslM)
        };

        const double dL[3] = {pL[0] - pH[0], pL[1] - pH[1], pL[2] - pH[2]};
        const double dR[3] = {pR[0] - pH[0], pR[1] - pH[1], pR[2] - pH[2]};
        const double lenL = std::max(norm3(dL), 0.25);
        const double lenR = std::max(norm3(dR), 0.25);
        const double uL[3] = {dL[0] / lenL, dL[1] / lenL, dL[2] / lenL};
        const double uR[3] = {dR[0] / lenR, dR[1] / lenR, dR[2] / lenR};
        const double uSumShip[3] = {uL[0] + uR[0], uL[1] + uR[1], std::max(0.0, uL[2] + uR[2])};

        const double xRun = std::max(0.0, hookAlongM - wire.alongM);
        tel_.wireRunoutM = xRun;

        const double targetRunout = std::max(cfg_.targetWireRunoutM, 50.0);
        const double xRem = std::max(targetRunout - xRun, 6.0);
        const double ramp = std::tanh(std::max(xRun, 0.35) / 4.5);

        // Physical hydraulic constant-runout orifice / AAG electro-mechanical brake cable tension:
        // Velocity-squared kinetic-energy absorption over remaining runout + viscous fluid damping
        // + engine thrust reaction. Naturally decays to zero as relative deck speed reaches rest.
        const double vPos = std::max(vAlongAngled, 0.0);
        const double fLong = ramp * (massKg * vPos * vPos / (2.0 * xRem) +
                                     0.95 * totalThrustN + 0.14 * massKg * vPos);
        const double uLongAft = std::max(-(uSumShip[0] * eAngShip[0] + uSumShip[1] * eAngShip[1]), 0.22);
        const double rawTensionPerLeg = fLong / uLongAft;

        // Physical Mk 7 Mod 3 / AAG purchase-cable limits (344 ft = 104.85 m max runout + stretch margin;
        // 1-7/16" 6x31 wire breaking strength ~215 klbf / 956 kN, operational parting cap 1.15 MN once
        // the V-bight has formed past initial sheave-slack transient xRun >= 8 m) and airborne climb-out
        // separation: prevents infinite elastic wire stretch off the angled deck!
        constexpr double kMaxPurchaseRunoutM = 112.0;
        constexpr double kWirePartingTensionN = 1.15e6;
        if (xRun > kMaxPurchaseRunoutM || (xRun >= 8.0 && rawTensionPerLeg > kWirePartingTensionN) ||
            (deck.heightAboveDeckM > 15.0 && xRun > 20.0)) {
            tel_.arrestPhase = ArrestPhase::Bolter;
            tel_.bolterDetected = true;
            tel_.wireCableTensionN = 0.0;
            fleet_->updateVisualWire(carrier.id, tel_.wireCaught, false, nullptr, 0.0);
        } else {
        const double tensionPerLeg = std::clamp(rawTensionPerLeg, 0.0, 4.8 * massKg * kG);

        const double fCableShip[3] = {
            tensionPerLeg * uSumShip[0],
            tensionPerLeg * uSumShip[1],
            tensionPerLeg * uSumShip[2]
        };
        double fCableNed[3];
        carrier_math::mulMat3Vec(carrier.rotationShipToNed, fCableShip, fCableNed);

        // Pure physical cable tension force (twin V-legs naturally center lateral offset;
        // native JSBSim FGLGear tires on the moving deck provide all wheel cornering & rolling drag).
        double fBody[3];
        addNedForceAsBody(fCableNed, fBody);

        // Exact physical moment about CG from tailhook pivot (roll/pitch scaled for hinged shank damper)
        double mCableBody[3];
        carrier_math::cross3(cfg_.hookPivotBodyM, fBody, mCableBody);
        ctx.addMomentBody(0.20 * mCableBody[0], 0.15 * mCableBody[1], 0.70 * mCableBody[2]);

        tel_.wireCableTensionN = tensionPerLeg;
        const double decelG = std::max(0.0, (fLong - totalThrustN) / (massKg * kG));
        tel_.wirePeakG = std::max(tel_.wirePeakG, decelG);
        fleet_->updateVisualWire(carrier.id, tel_.wireCaught, true, pH, tensionPerLeg);

        // Transition to Arrested once forward runout stops; cable then retracts & unhooks cleanly
        if (vAlongAngled <= 0.8 && xRun >= 8.0) {
            tel_.arrestPhase = ArrestPhase::Arrested;
            tel_.wireCableTensionN = 0.0;
            arrestRetractTimerS_ = 0.0;
        }
        }
    } else if (tel_.arrestPhase == ArrestPhase::Arrested) {
        // ZERO synthetic holding force: aircraft rests on the moving 6-DOF deck strictly
        // via JSBSim's native FGLGear wheel brakes and tire static friction!
        // Retract and unhook the cross-deck pendant cleanly after arrestment stop.
        arrestRetractTimerS_ += dt;
        tel_.wireCableTensionN = 0.0;
        if (tel_.wireCaught >= 1) {
            if (arrestRetractTimerS_ < 0.45) {
                const double slackTension = 1200.0 * (1.0 - arrestRetractTimerS_ / 0.45);
                fleet_->updateVisualWire(carrier.id, tel_.wireCaught, true, hookShip, slackTension);
            } else {
                fleet_->updateVisualWire(carrier.id, tel_.wireCaught, false, nullptr, 0.0);
            }
        }
    }

    // Latch swept hook sample for next substep
    prevHookValid_ = true;
    prevHookAlongM_ = hookAlongM;
    prevHookCrossM_ = hookCrossM;
    prevHookHeightM_ = hookHeightAboveDeckM;
    prevSimTimeS_ = s.simTime;
}

} // namespace fsim::effects
