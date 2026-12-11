#pragma once
// Rain's attenuation of a radio path: ITU-R P.838-3's specific attenuation
// (its equations (1)-(5) and the constants of its tables 1-4), along the part
// of the path below the rain height.

namespace fsim::ms::rf {

/// P.838-3's power-law coefficients at a frequency, path elevation and
/// polarisation tilt (0 horizontal, pi/2 vertical, pi/4 circular).
struct RainCoefficients {
    double k = 0.0;
    double alpha = 0.0;
};

/// k_H, alpha_H, k_V, alpha_V from equations (2) and (3), 1 .. 1000 GHz.
void rainCoefficientsHV(double fGhz, double& kH, double& alphaH, double& kV, double& alphaV) noexcept;
/// Equations (4) and (5): for a path at `elevationRad`, polarised at `tiltRad` from the horizontal.
RainCoefficients rainCoefficients(double fGhz, double elevationRad, double tiltRad) noexcept;
/// Equation (1): the specific attenuation (dB/km) in rain of `rateMmH`.
double rainSpecificDbPerKm(double fGhz, double rateMmH, double elevationRad, double tiltRad) noexcept;

/// Recommendation ITU-R P.840-8/9 double-Debye liquid-water cloud/fog specific attenuation
/// coefficient K_l(f, T) in (dB/km)/(g/m^3), valid 0.5 .. 200 GHz, T in [233.15, 313.15] K.
double cloudSpecificCoeffDbKmPerGm3(double fGhz, double temperatureK = 273.15) noexcept;

/// Recommendation ITU-R P.840-8/9 specific attenuation gamma_c = K_l(f, T) * M (dB/km)
/// for cloud/fog liquid water density `liquidWaterDensityGm3` (g/m^3).
double cloudSpecificDbPerKm(double fGhz, double liquidWaterDensityGm3, double temperatureK = 273.15) noexcept;

} // namespace fsim::ms::rf
