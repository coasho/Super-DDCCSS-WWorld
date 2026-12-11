#pragma once

// The ICAO standard atmosphere, for what a command's speed means at the
// altitude it names (docs/architecture/modules/simulation/vehicle-interface.md, 4.3): a calibrated airspeed
// or a Mach number turned into a true airspeed there, before the aircraft is
// at it. Below 20 km; the equivalent airspeed stands in for the calibrated.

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

/// The speed of sound, m/s, at an altitude.
inline double speedOfSound(double altitudeM) noexcept { return std::sqrt(kGamma * kGasConstant * temperature(altitudeM)); }

/// A true airspeed at an altitude as a calibrated one (equivalent: tas sqrt(sigma)).
inline double calibratedFromTrue(double tasMs, double altitudeM) noexcept { return tasMs * std::sqrt(densityRatio(altitudeM)); }
/// A calibrated airspeed at an altitude as a true one.
inline double trueFromCalibrated(double casMs, double altitudeM) noexcept { return casMs / std::sqrt(densityRatio(altitudeM)); }

} // namespace fsim::control::isa
