#include "simulation/mission_systems/damage/Debris.h"

#include <algorithm>

namespace fsim::ms::damage {

void geodetic(const V3& p, double& lat, double& lon, double& h) noexcept {
    constexpr double a = 6378137.0, f = 1.0 / 298.257223563, b = a * (1.0 - f), e2 = f * (2.0 - f), ep2 = e2 / (1.0 - e2);
    const double r = std::hypot(p.x, p.y);
    lon = std::atan2(p.y, p.x);
    const double th = std::atan2(p.z * a, r * b);
    lat = std::atan2(p.z + ep2 * b * std::pow(std::sin(th), 3), r - e2 * a * std::pow(std::cos(th), 3));
    const double sl = std::sin(lat), cl = std::cos(lat), N = a / std::sqrt(1.0 - e2 * sl * sl);
    h = r * cl + (p.z + e2 * N * sl) * sl - N;
}

double standardDensity(double h) noexcept {
    // U.S. Standard Atmosphere 1976 / ICAO Doc 7488: troposphere (0-11 km), lower/middle/upper stratosphere (11-51 km).
    constexpr double T0 = 288.15, p0 = 101325.0, L = 0.0065, R = 287.05287, g = 9.80665;
    const double hc = std::clamp(h, -500.0, 51000.0);
    if (hc <= 11000.0) {
        const double T = T0 - L * hc;
        return p0 * std::pow(T / T0, g / (L * R)) / (R * T);
    }
    constexpr double T11 = 216.65;
    const double p11 = p0 * std::pow(T11 / T0, g / (L * R));
    if (hc <= 20000.0) {
        return p11 * std::exp(-g * (hc - 11000.0) / (R * T11)) / (R * T11);
    }
    const double p20 = p11 * std::exp(-g * 9000.0 / (R * T11));
    if (hc <= 32000.0) {
        const double T = T11 + 0.0010 * (hc - 20000.0);
        return p20 * std::pow(T / T11, -g / (0.0010 * R)) / (R * T);
    }
    constexpr double T32 = 228.65;
    const double p32 = p20 * std::pow(T32 / T11, -g / (0.0010 * R));
    if (hc <= 47000.0) {
        const double T = T32 + 0.0028 * (hc - 32000.0);
        return p32 * std::pow(T / T32, -g / (0.0028 * R)) / (R * T);
    }
    constexpr double T47 = 270.65;
    const double p47 = p32 * std::pow(T47 / T32, -g / (0.0028 * R));
    return p47 * std::exp(-g * (hc - 47000.0) / (R * T47)) / (R * T47);
}

} // namespace fsim::ms::damage
