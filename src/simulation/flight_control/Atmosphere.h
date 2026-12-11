#pragma once

// The ICAO / U.S. Standard Atmosphere 1976 (0..51 km), for what a command's speed
// means at the altitude it names (docs/architecture/modules/simulation/vehicle-interface.md, 4.3):
// compressible Pitot calibrated airspeed (ICAO Doc 7488 / NASA RP-1046 isentropic Saint-Venant
// subsonic & Rayleigh normal-shock Pitot supersonic equations) or Mach turned into true airspeed.

#include <algorithm>
#include <cmath>

namespace fsim::control::isa {

inline constexpr double kSeaLevelDensity = 1.225;       ///< kg/m3
inline constexpr double kSeaLevelTemperature = 288.15;  ///< K
inline constexpr double kGasConstant = 287.053;         ///< J/(kg K), dry air
inline constexpr double kGamma = 1.4;
inline constexpr double kLapse = 0.0065;                ///< K/m, to the tropopause
inline constexpr double kTropopause = 11000.0;          ///< m
inline constexpr double kG0 = 9.80665;
inline constexpr double kSeaLevelSoundSpeed = 340.2940650819523; ///< sqrt(kGamma * kGasConstant * kSeaLevelTemperature), m/s

/// Temperature, K, at a geopotential altitude, m (U.S. Standard Atmosphere 1976 / ICAO Doc 7488, 0..51 km).
inline double temperature(double altitudeM) noexcept {
    const double h = std::clamp(altitudeM, -1000.0, 51000.0);
    if (h <= kTropopause) return kSeaLevelTemperature - kLapse * h;
    constexpr double kT11 = kSeaLevelTemperature - kLapse * kTropopause; // 216.65 K
    if (h <= 20000.0) return kT11;
    if (h <= 32000.0) return kT11 + 0.0010 * (h - 20000.0);
    if (h <= 47000.0) return (kT11 + 12.0) + 0.0028 * (h - 32000.0);
    return kT11 + 54.0; // 270.65 K stratopause (47..51 km)
}

/// Density over sea level's, at an altitude (U.S. Standard Atmosphere 1976, 0..51 km).
inline double densityRatio(double altitudeM) noexcept {
    const double h = std::clamp(altitudeM, -1000.0, 51000.0);
    constexpr double kExp0 = kG0 / (kLapse * kGasConstant); // 5.25588
    if (h <= kTropopause) {
        const double t = kSeaLevelTemperature - kLapse * h;
        return std::pow(t / kSeaLevelTemperature, kExp0 - 1.0);
    }
    constexpr double kT11 = kSeaLevelTemperature - kLapse * kTropopause; // 216.65 K
    const double rho11 = std::pow(kT11 / kSeaLevelTemperature, kExp0 - 1.0);
    if (h <= 20000.0) return rho11 * std::exp(-kG0 * (h - kTropopause) / (kGasConstant * kT11));
    const double rho20 = rho11 * std::exp(-kG0 * (20000.0 - kTropopause) / (kGasConstant * kT11));
    constexpr double kExp2 = -kG0 / (0.0010 * kGasConstant);
    if (h <= 32000.0) {
        const double t = kT11 + 0.0010 * (h - 20000.0);
        return rho20 * std::pow(t / kT11, kExp2 - 1.0);
    }
    constexpr double kT32 = kT11 + 12.0; // 228.65 K
    const double rho32 = rho20 * std::pow(kT32 / kT11, kExp2 - 1.0);
    constexpr double kExp3 = -kG0 / (0.0028 * kGasConstant);
    if (h <= 47000.0) {
        const double t = kT32 + 0.0028 * (h - 32000.0);
        return rho32 * std::pow(t / kT32, kExp3 - 1.0);
    }
    constexpr double kT47 = kT32 + 42.0; // 270.65 K
    const double rho47 = rho32 * std::pow(kT47 / kT32, kExp3 - 1.0);
    return rho47 * std::exp(-kG0 * (h - 47000.0) / (kGasConstant * kT47));
}

/// Static pressure over sea level's, delta = P(h) / P0 (U.S. Standard Atmosphere 1976, 0..51 km).
inline double pressureRatio(double altitudeM) noexcept {
    return densityRatio(altitudeM) * (temperature(altitudeM) / kSeaLevelTemperature);
}

/// The speed of sound, m/s, at an altitude.
inline double speedOfSound(double altitudeM) noexcept { return std::sqrt(kGamma * kGasConstant * temperature(altitudeM)); }

/// Compressible Pitot impact pressure ratio q_c / P_static for Mach M (gamma = 1.4).
/// Subsonic (M <= 1): isentropic Saint-Venant equation (1 + 0.2 M^2)^3.5 - 1.
/// Supersonic (M > 1): Rayleigh supersonic Pitot normal-shock equation 166.92158 M^7 / (7 M^2 - 1)^2.5 - 1
/// (ICAO Doc 7488 / NASA RP-1046 Gracey 1980).
inline double impactPressureRatio(double mach) noexcept {
    if (!std::isfinite(mach) || !(mach > 0.0)) return mach <= 0.0 ? 0.0 : mach;
    const double m2 = mach * mach;
    if (mach <= 1.0) {
        return std::pow(1.0 + 0.2 * m2, 3.5) - 1.0;
    }
    constexpr double kRayleighCoeff = 166.92158009316826; // (1.2^3.5) * (6^2.5) = 6^6 / 5^3.5
    const double m4 = m2 * m2;
    const double m7 = m4 * m2 * mach;
    const double d = 7.0 * m2 - 1.0;
    return kRayleighCoeff * m7 / (d * d * std::sqrt(d)) - 1.0;
}

/// Exact inverse of impactPressureRatio(M): Mach number from Pitot impact pressure ratio q_c / P_static.
/// Closed-form subsonic inverse for q_c/P <= (1.2)^3.5 - 1; 6-step log-Newton Rayleigh inverse for supersonic flow.
inline double machFromImpactPressureRatio(double qcOverP) noexcept {
    if (!std::isfinite(qcOverP) || !(qcOverP > 0.0)) return qcOverP <= 0.0 ? 0.0 : qcOverP;
    constexpr double kSonicQcOverP = 0.8929291587378541; // (1 + 0.2)^3.5 - 1
    if (qcOverP <= kSonicQcOverP) {
        return std::sqrt(5.0 * (std::pow(qcOverP + 1.0, 2.0 / 7.0) - 1.0));
    }
    constexpr double kRayleighCoeff = 166.92158009316826;
    constexpr double kAsymptoticScale = 1.287559732756452; // kRayleighCoeff / 7^2.5
    const double targetRatio = qcOverP + 1.0;
    const double logTarget = std::log(targetRatio);
    const double logC = std::log(kRayleighCoeff);
    double m = std::max(1.001, std::sqrt(targetRatio / kAsymptoticScale));
    for (int it = 0; it < 6; ++it) {
        const double m2 = m * m;
        const double d = 7.0 * m2 - 1.0;
        const double g = logC + 7.0 * std::log(m) - 2.5 * std::log(d) - logTarget;
        const double mGp = 7.0 * (2.0 * m2 - 1.0) / d; // M * dg/dM in [7/6, 2)
        m *= std::exp(-g / mGp);
        if (m < 1.0) m = 1.0;
    }
    return m;
}

/// Compressible calibrated airspeed (m/s) from true airspeed at given static pressure ratio delta = P/P0 and sound speed a.
inline double calibratedFromTrueAt(double tasMs, double pressureRatioDelta, double localSoundSpeedMs) noexcept {
    if (!std::isfinite(tasMs) || !(tasMs > 0.0)) return tasMs;
    if (!(pressureRatioDelta > 0.0) || !(localSoundSpeedMs > 0.0)) return tasMs;
    const double qcOverP0 = impactPressureRatio(tasMs / localSoundSpeedMs) * pressureRatioDelta;
    return kSeaLevelSoundSpeed * machFromImpactPressureRatio(qcOverP0);
}

/// Compressible true airspeed (m/s) from calibrated airspeed at given static pressure ratio delta = P/P0 and sound speed a.
inline double trueFromCalibratedAt(double casMs, double pressureRatioDelta, double localSoundSpeedMs) noexcept {
    if (!std::isfinite(casMs) || !(casMs > 0.0)) return casMs;
    if (!(pressureRatioDelta > 0.0) || !(localSoundSpeedMs > 0.0)) return casMs;
    const double qcOverP = impactPressureRatio(casMs / kSeaLevelSoundSpeed) / pressureRatioDelta;
    return localSoundSpeedMs * machFromImpactPressureRatio(qcOverP);
}

/// A true airspeed at an ISA altitude as a compressible Pitot calibrated airspeed (ICAO Doc 7488 / NASA RP-1046).
inline double calibratedFromTrue(double tasMs, double altitudeM) noexcept {
    return calibratedFromTrueAt(tasMs, pressureRatio(altitudeM), speedOfSound(altitudeM));
}

/// A calibrated airspeed at an ISA altitude as a compressible true airspeed (ICAO Doc 7488 / NASA RP-1046).
inline double trueFromCalibrated(double casMs, double altitudeM) noexcept {
    return trueFromCalibratedAt(casMs, pressureRatio(altitudeM), speedOfSound(altitudeM));
}

} // namespace fsim::control::isa
