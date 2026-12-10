#include "simulation/mission_systems/radar/Detection.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace fsim::ms::radar {

Fluctuation fluctuationOf(double ratio) noexcept {
    if (!(ratio > 1.25)) return Fluctuation::Steady;
    if (ratio < 1.75) return Fluctuation::DominantScatterer;
    return Fluctuation::Rayleigh;
}

double marcumQ(double a, double b) noexcept {
    // Q1(a, b) = P(noncentral chi-square(df=2, ncp=a^2) > b^2)
    //          = sum_{j=0}^inf Pois(j; lambda) * Q(j + 1, x),  lambda = a^2/2, x = b^2/2.
    // Evaluated via O(sqrt(lambda)) exact recurrence from the Poisson mode (2 lgamma calls total,
    // zero O(lambda) scan, int64 indices to prevent Windows 32-bit long overflow), with Simon-Alouini
    // tail bounds and Temme/Rice O(1) asymptotic for extreme a > 4500.
    if (!std::isfinite(a) || !std::isfinite(b)) return 0.0;
    if (b <= 0.0) return 1.0;
    if (a <= 0.0) return std::exp(-0.5 * b * b);
    if (a - b > 10.0) return 1.0; // Upper tail: 1 - Q1 < 1e-22
    // Exact Simon & Alouini (2000) bound: Q1(a, b) <= exp(-(b - a)^2 / 2) for all b > a >= 0.
    if (b - a > 38.0) return 0.0; // Strictly underflows IEEE-754 double (< 1e-313)
    if (a > 4500.0) {
        // Rice(a, 1) -> N(a + 1/(2a), 1) with O(a^-3) < 1e-11 skewness error.
        const double z = (b - a - 0.5 / a) * 0.70710678118654752440;
        return std::clamp(0.5 * std::erfc(z), 0.0, 1.0);
    }
    const double lambda = 0.5 * a * a;
    const double x = 0.5 * b * b;
    const double logLam = std::log(lambda);
    const double logX = std::log(x);
    const auto mode = static_cast<std::int64_t>(std::floor(lambda));
    const double dMode = static_cast<double>(mode);

    // Compute Q(mode + 1, x) = e^{-x} sum_{i=0}^{mode} x^i / i! in O(sqrt(x)) without lgamma loops:
    // if mode <= floor(x), sum downward from mode; if mode > floor(x), sum complementary tail upward
    // from mode + 1 and subtract from 1.0 (eliminates both O(mode) scan and cancellation near 1).
    const auto xMode = static_cast<std::int64_t>(std::floor(x));
    const double logTMode = dMode * logX - x - std::lgamma(dMode + 1.0);
    const double tMode = (logTMode > -745.0) ? std::exp(logTMode) : 0.0;
    double qMode = 0.0;
    if (mode <= xMode) {
        double term = tMode;
        qMode = term;
        for (std::int64_t i = mode; i > 0; --i) {
            term *= static_cast<double>(i) / x;
            qMode += term;
            if (term <= qMode * 1e-17) break;
        }
        qMode = std::min(qMode, 1.0);
    } else {
        double term = (logTMode > -745.0)
                          ? (tMode * x / (dMode + 1.0))
                          : std::exp((dMode + 1.0) * logX - x - std::lgamma(dMode + 2.0));
        double tail = 0.0;
        for (std::int64_t i = mode + 1; i < mode + 200000; ++i) {
            tail += term;
            if (term <= tail * 1e-17 || term == 0.0) break;
            term *= x / static_cast<double>(i + 1);
        }
        qMode = std::clamp(1.0 - tail, 0.0, 1.0);
    }

    const double pMode = std::exp(dMode * logLam - lambda - std::lgamma(dMode + 1.0));
    double total = pMode * qMode;

    // Sum upwards from j = mode + 1 via exact recurrence p_j = p_{j-1} * lambda / j, t_j = t_{j-1} * x / j.
    double p = pMode;
    double q = qMode;
    double tUp = tMode;
    for (std::int64_t j = mode + 1; j < mode + 200000; ++j) {
        const double dj = static_cast<double>(j);
        p *= lambda / dj;
        tUp *= x / dj;
        q = std::min(1.0, q + tUp);
        const double contrib = p * q;
        total += contrib;
        if (j > mode + 5 && p <= total * 1e-17 && p < 1e-300) break;
        if (j > mode + 5 && p < 1e-17 && contrib <= total * 1e-17) break;
    }

    // Sum downwards from j = mode - 1 via exact recurrence p_j = p_{j+1} * (j+1) / lambda.
    p = pMode;
    q = qMode;
    double tDown = tMode;
    for (std::int64_t j = mode - 1; j >= 0; --j) {
        const double dj1 = static_cast<double>(j + 1);
        p *= dj1 / lambda;
        q = std::max(0.0, q - tDown);
        tDown *= dj1 / x;
        const double contrib = p * q;
        total += contrib;
        if (mode - j > 5 && p < 1e-17 && contrib <= total * 1e-17) break;
    }

    return std::clamp(total, 0.0, 1.0);
}

double probabilityOfDetection(double snr, double pfa, Fluctuation f) noexcept {
    snr = std::max(snr, 0.0);
    pfa = std::clamp(pfa, 1e-15, 0.5);
    const double t = -std::log(pfa);
    switch (f) {
    case Fluctuation::Rayleigh: return std::pow(pfa, 1.0 / (1.0 + snr));
    case Fluctuation::DominantScatterer: {
        const double h = 1.0 + 0.5 * snr;
        return std::min(1.0, (1.0 + snr * t / (2.0 * h * h)) * std::exp(-t / h));
    }
    case Fluctuation::Steady: break;
    }
    return marcumQ(std::sqrt(2.0 * snr), std::sqrt(2.0 * t));
}

double requiredSnr(double pd, double pfa, Fluctuation f) noexcept {
    pd = std::clamp(pd, 1e-6, 0.999999);
    double lo = 0.0, hi = 1e9;
    for (int i = 0; i < 200; ++i) { // (bisection in log: Pd rises with S)
        const double mid = lo <= 0.0 ? hi * 1e-12 : std::sqrt(lo * hi);
        if (probabilityOfDetection(mid, pfa, f) < pd) lo = mid;
        else hi = mid;
        if (lo > 0.0 && hi / lo < 1.0 + 1e-9) break;
    }
    return hi;
}

} // namespace fsim::ms::radar
