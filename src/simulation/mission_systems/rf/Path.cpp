#include "simulation/mission_systems/rf/Path.h"

#include "foundation/core/Geodesy.h"
#include "fsim/GroundProvider.h"
#include "simulation/mission_systems/rf/Ntia.h"
#include "simulation/mission_systems/rf/Rain.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace fsim::ms::rf {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLight = 299792458.0;
constexpr double kA = 6378137.0;               // WGS-84
constexpr double kE2 = 6.69437999014e-3;
constexpr double kEffectiveRadiusM = 6371e3 * 4.0 / 3.0; // the median effective earth (k = 4/3)
constexpr double kP528MinM = 1.5, kP528MaxM = 20000.0;
constexpr double kItmMinM = 0.5, kItmMaxM = 3000.0;

/// Unit east, north, up at a geodetic point.
void enu(double lat, double lon, double e[3], double n[3], double u[3]) noexcept {
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    e[0] = -so, e[1] = co, e[2] = 0.0;
    n[0] = -sl * co, n[1] = -sl * so, n[2] = cl;
    u[0] = cl * co, u[1] = cl * so, u[2] = sl;
}

double dot(const double a[3], const double b[3]) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

void lookAngles(const Terminal& from, const double d[3], double& elevation, double& azimuth) noexcept {
    double e[3], n[3], u[3];
    enu(from.latitudeRad, from.longitudeRad, e, n, u);
    const double de = dot(d, e), dn = dot(d, n), du = dot(d, u);
    elevation = std::atan2(du, std::hypot(de, dn));
    azimuth = geo::wrapTwoPi(std::atan2(de, dn));
}

} // namespace

void geodeticToEcef(double lat, double lon, double h, double out[3]) noexcept {
    const double s = std::sin(lat), c = std::cos(lat);
    const double nr = kA / std::sqrt(1.0 - kE2 * s * s);
    out[0] = (nr + h) * c * std::cos(lon);
    out[1] = (nr + h) * c * std::sin(lon);
    out[2] = (nr * (1.0 - kE2) + h) * s;
}

double effectiveEarthRadiusM(double surfaceRefractivityN) noexcept {
    if (!std::isfinite(surfaceRefractivityN) || std::fabs(surfaceRefractivityN - 301.0) <= 1e-9) {
        return kEffectiveRadiusM; // Exact 0-ULP 4/3 Earth median atmosphere at N_s = 301 N-units
    }
    constexpr double kMeanEarthRadiusM = 6371e3;
    // ITU-R P.453-14 / Bean & Dutton (NBS TN 101) lower-troposphere gradient:
    //   Delta_N = -7.32 * exp(0.005577 * N_s)  [N-units/km]
    //   k = 1 / (1 + R_E_km * 1e-6 * Delta_N)
    const double ns = std::clamp(surfaceRefractivityN, 200.0, 450.0);
    const double deltaNPerKm = -7.32 * std::exp(0.005577 * ns);
    const double denom = 1.0 + 6371.0e-6 * deltaNPerKm;
    const double k = (denom > 0.25) ? std::clamp(1.0 / denom, 0.85, 4.0) : 4.0;
    return kMeanEarthRadiusM * k;
}

double knifeEdgeLossDb(double v) noexcept {
    if (v <= -0.78) return 0.0;
    const double w = v - 0.1;
    return 6.9 + 20.0 * std::log10(std::sqrt(w * w + 1.0) + w); // P.526-15 (31)
}

double bullingtonDb(const double* h, int n, double spacing, double hts, double hrs, double lambda, double re) noexcept {
    if (n < 3) return 0.0;
    const double d = spacing * (n - 1);
    const double ce = 1.0 / re;
    // (the effective earth's bulge added to the terrain: c_e d_i (d - d_i) / 2)
    auto bulged = [&](int i) { const double di = spacing * i; return h[i] + ce * di * (d - di) / 2.0; };
    double stim = -std::numeric_limits<double>::infinity();
    for (int i = 1; i < n - 1; ++i) stim = std::max(stim, (bulged(i) - hts) / (spacing * i)); // (22)
    const double str = (hrs - hts) / d;                                                        // (23)
    double srim = -std::numeric_limits<double>::infinity();
    for (int i = 1; i < n - 1; ++i) srim = std::max(srim, (bulged(i) - hrs) / (d - spacing * i));
    double luc;
    if (stim < str || stim + srim <= 0.0) { // line of sight (or grazing): the edge of the largest v (24), (25)
        double vmax = -std::numeric_limits<double>::infinity();
        for (int i = 1; i < n - 1; ++i) {
            const double di = spacing * i;
            const double above = bulged(i) - (hts * (d - di) + hrs * di) / d;
            vmax = std::max(vmax, above * std::sqrt(2.0 * d / (lambda * di * (d - di))));
        }
        luc = knifeEdgeLossDb(vmax);
    } else { // beyond: the Bullington point where the two horizon rays cross (26)-(29)
        const double dbp = std::clamp((hrs - hts + srim * d) / (stim + srim), 1e-3, d - 1e-3);
        const double vb = (hts + stim * dbp - (hts * (d - dbp) + hrs * dbp) / d) * std::sqrt(2.0 * d / (lambda * dbp * (d - dbp)));
        luc = knifeEdgeLossDb(vb);
    }
    return luc + (1.0 - std::exp(-luc / 6.0)) * (10.0 + 0.02 * d / 1000.0); // (30)
}

namespace {

/// Bullington's ending once the profile's statistics are known: the two horizon slopes, the line of sight's largest
/// height above it (`amax`, its knife edge's), and how the diffraction parameter is found where that is needed.
template <class VMax>
double bullingtonEnd(double stim, double srim, double amax, double d, double hts, double hrs, double lambda, VMax&& vmaxOf) noexcept {
    const double str = (hrs - hts) / d; // (23)
    double luc;
    if (stim < str || stim + srim <= 0.0) { // line of sight (or grazing): the edge of the largest v (24), (25)
        // v_i = above_i sqrt(2 d / (lambda d_i (d - d_i))): its weight is least at the middle, sqrt(8 / (lambda d)); with
        // every point below the line (amax < 0) v <= amax x that least weight - below -0.78, no loss, whatever the rest
        const double least = std::sqrt(8.0 / (lambda * d));
        luc = amax < 0.0 && amax * least <= -0.78 ? 0.0 : knifeEdgeLossDb(vmaxOf());
    } else { // beyond: the Bullington point where the two horizon rays cross (26)-(29)
        const double dbp = std::clamp((hrs - hts + srim * d) / (stim + srim), 1e-3, d - 1e-3);
        const double vb = (hts + stim * dbp - (hts * (d - dbp) + hrs * dbp) / d) * std::sqrt(2.0 * d / (lambda * dbp * (d - dbp)));
        luc = knifeEdgeLossDb(vb);
    }
    return luc + (1.0 - std::exp(-luc / 6.0)) * (10.0 + 0.02 * d / 1000.0); // (30)
}

} // namespace

double bullingtonFastDb(const double* h, int n, double spacing, double hts, double hrs, double lambda, double re) noexcept {
    if (n < 3) return 0.0;
    const double d = spacing * (n - 1);
    const double ce = 1.0 / re;
    // one pass: each slope's largest ratio kept as numerator / denominator (both denominators positive: compared by
    // cross-multiplying, no division a point), and the largest height above the line of sight
    double sNum = -std::numeric_limits<double>::infinity(), sDen = 1.0, rNum = sNum, rDen = 1.0, amax = sNum;
    const double invD = 1.0 / d;
    for (int i = 1; i < n - 1; ++i) {
        const double di = spacing * i, rest = d - di;
        const double b = h[i] + ce * di * rest / 2.0;
        const double sn = b - hts, rn = b - hrs;
        if (sn * sDen > sNum * di) sNum = sn, sDen = di;
        if (rn * rDen > rNum * rest) rNum = rn, rDen = rest;
        amax = std::max(amax, b - (hts * rest + hrs * di) * invD);
    }
    return bullingtonEnd(sNum / sDen, rNum / rDen, amax, d, hts, hrs, lambda, [&] {
        double vmax = -std::numeric_limits<double>::infinity();
        for (int i = 1; i < n - 1; ++i) {
            const double di = spacing * i;
            const double above = h[i] + ce * di * (d - di) / 2.0 - (hts * (d - di) + hrs * di) / d;
            vmax = std::max(vmax, above * std::sqrt(2.0 * d / (lambda * di * (d - di))));
        }
        return vmax;
    });
}

double bullingtonFlatDb(int n, double spacing, double hts, double hrs, double lambda, double re) noexcept {
    if (n < 3) return 0.0;
    const double d = spacing * (n - 1);
    const double ce = 1.0 / re;
    auto bulge = [&](int i) { const double di = spacing * i; return ce * di * (d - di) / 2.0; };
    // the grid maximum of a function concave in d_i: at one of the samples about its continuous optimum x (or an end)
    auto best = [&](double x, auto&& f) {
        const int lo = std::clamp(static_cast<int>(std::floor(x / spacing)), 1, n - 2);
        double m = std::max(f(1), f(n - 2));
        for (int i = std::max(1, lo - 1); i <= std::min(n - 2, lo + 2); ++i) m = std::max(m, f(i));
        return m;
    };
    // (b_i - h) / d_i = ce (d - d_i) / 2 - h / d_i: concave for h > 0, its optimum at sqrt(2 h / ce); the receiver's mirrored
    auto slope = [&](int i) { return (bulge(i) - hts) / (spacing * i); };
    auto slopeR = [&](int i) { return (bulge(i) - hrs) / (d - spacing * i); };
    auto above = [&](int i) { const double di = spacing * i; return bulge(i) - (hts * (d - di) + hrs * di) / d; };
    const double stim = hts > 0.0 ? best(std::sqrt(2.0 * hts / ce), slope) : slope(1);
    const double srim = hrs > 0.0 ? best(d - std::sqrt(2.0 * hrs / ce), slopeR) : slopeR(n - 2);
    const double amax = best(d / 2.0 + (hts - hrs) / (ce * d), above); // (a concave quadratic in d_i)
    return bullingtonEnd(stim, srim, amax, d, hts, hrs, lambda, [&] {
        auto vAt = [&](int i) noexcept {
            const double di = spacing * i;
            return above(i) * std::sqrt(2.0 * d / (lambda * di * (d - di)));
        };
        double vmax = -std::numeric_limits<double>::infinity();
        if (n <= 32) {
            for (int i = 1; i < n - 1; ++i) vmax = std::max(vmax, vAt(i));
            return vmax;
        }
        auto checkNeighborhood = [&](int center) noexcept {
            const int lo = std::max(1, center - 2);
            const int hi = std::min(n - 2, center + 2);
            for (int i = lo; i <= hi; ++i) vmax = std::max(vmax, vAt(i));
        };
        // Endpoints and midpoint always checked.
        checkNeighborhood(1);
        checkNeighborhood(n - 2);
        checkNeighborhood((n - 1) / 2);
        // Let t = d_i / d in (0,1), w = t / (1 - t) > 0, u = sqrt(w) > 0, C = ce * d^2 / 2.
        // v(t) = sqrt(2 / (lambda * d)) * (C * u / (1 + u^2) - hts / u - hrs * u).
        // Stationary points satisfy dv/du = 0 <=> cubic P(w) = a3 w^3 + a2 w^2 + a1 w + a0 = 0.
        const double C = 0.5 * ce * d * d;
        const double a3 = -hrs;
        const double a2 = hts - 2.0 * hrs - C;
        const double a1 = 2.0 * hts - hrs + C;
        const double a0 = hts;
        auto testRoot = [&](double w) noexcept {
            if (!std::isfinite(w) || !(w > 0.0)) return;
            // Two Newton polish steps on P(w) to machine precision.
            for (int iter = 0; iter < 2; ++iter) {
                const double pw = ((a3 * w + a2) * w + a1) * w + a0;
                const double dpw = (3.0 * a3 * w + 2.0 * a2) * w + a1;
                if (std::fabs(dpw) > 0.0) {
                    const double nw = w - pw / dpw;
                    if (std::isfinite(nw) && nw > 0.0) w = nw;
                }
            }
            const double t = w / (1.0 + w);
            const int idx = std::clamp(static_cast<int>(std::floor(t * (n - 1))), 1, n - 2);
            checkNeighborhood(idx);
        };
        const double scale = std::max({1.0, std::fabs(a2), std::fabs(a1), std::fabs(a0)});
        if (std::fabs(a3) <= 1e-18 * scale) {
            const double qScale = std::max({1.0, std::fabs(a1), std::fabs(a0)});
            if (std::fabs(a2) <= 1e-18 * qScale) {
                if (std::fabs(a1) > 0.0) testRoot(-a0 / a1);
            } else {
                const double disc = a1 * a1 - 4.0 * a2 * a0;
                if (disc >= 0.0) {
                    const double sq = std::sqrt(disc);
                    const double q = -0.5 * (a1 + std::copysign(sq, a1));
                    if (q != 0.0) {
                        testRoot(q / a2);
                        testRoot(a0 / q);
                    } else {
                        testRoot((-a1 - sq) / (2.0 * a2));
                        testRoot((-a1 + sq) / (2.0 * a2));
                    }
                }
            }
        } else {
            const double b = a2 / a3, c = a1 / a3, d0 = a0 / a3;
            const double p = c - b * b / 3.0;
            const double q = (2.0 * b * b * b - 9.0 * b * c + 27.0 * d0) / 27.0;
            const double disc = 0.25 * q * q + (p * p * p) / 27.0;
            const double shift = b / 3.0;
            if (disc > 0.0) {
                const double sq = std::sqrt(disc);
                testRoot(std::cbrt(-0.5 * q + sq) + std::cbrt(-0.5 * q - sq) - shift);
            } else if (p < 0.0) {
                const double rad = 2.0 * std::sqrt(-p / 3.0);
                const double phi = std::acos(std::clamp(3.0 * q / (p * rad), -1.0, 1.0)) / 3.0;
                testRoot(rad * std::cos(phi) - shift);
                testRoot(rad * std::cos(phi + 2.0 * kPi / 3.0) - shift);
                testRoot(rad * std::cos(phi + 4.0 * kPi / 3.0) - shift);
            } else {
                testRoot(-shift);
            }
        }
        return vmax;
    });
}

void preparePath(double frequencyHz) {
    if (frequencyHz > 0.0) ntia::prepare(std::clamp(frequencyHz / 1e6, 100.0, 30000.0)); // (as computePath hands P.528 its frequency)
}

namespace {

PathResult computePathCore(const Terminal& a, const Terminal& b, const PathOptions& o,
                           const double* externalProfile, int externalN, double externalSpacing,
                           bool useExternalFlat, double externalFlatH) {
    PathResult r;
    const double lambda = kLight / o.frequencyHz;
    double pa[3], pb[3];
    geodeticToEcef(a.latitudeRad, a.longitudeRad, a.heightM, pa);
    geodeticToEcef(b.latitudeRad, b.longitudeRad, b.heightM, pb);
    const double dv[3] = {pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]};
    r.slantRangeM = std::sqrt(dot(dv, dv));
    const double slant = std::max(r.slantRangeM, 1e-3);
    for (int i = 0; i < 3; ++i) r.directionEcef[i] = dv[i] / slant;
    const double back[3] = {-r.directionEcef[0], -r.directionEcef[1], -r.directionEcef[2]};
    lookAngles(a, r.directionEcef, r.elevationRad[0], r.azimuthRad[0]);
    lookAngles(b, back, r.elevationRad[1], r.azimuthRad[1]);
    r.groundRangeM = geo::distanceM(a.latitudeRad, a.longitudeRad, b.latitudeRad, b.longitudeRad);
    r.freeSpaceDb = 20.0 * std::log10(4.0 * kPi * slant / lambda);

    // The terrain profile along the great circle (sea level without a ground).
    const double d = r.groundRangeM;
    int n = 3;
    double spacing = 0.0;
    if (externalProfile || useExternalFlat) {
        n = std::clamp(externalN, 3, 2001);
        spacing = externalSpacing > 0.0 ? externalSpacing : (d / (n - 1));
    } else {
        spacing = o.profileSpacingM > 0.0 ? o.profileSpacingM : 30.0;
        if (o.profileSpacingM <= 0.0 && o.ground) spacing = std::max(30.0, std::min(o.ground->resolutionM(), 1000.0));
        n = std::clamp(static_cast<int>(std::ceil(d / spacing)) + 1, 3, 2001);
        spacing = d / (n - 1);
    }
    const double effRadiusM = effectiveEarthRadiusM(o.surfaceRefractivity);
    const double rise = (b.heightM - a.heightM) / std::max(d, 1e-9), bulge = 1.0 / (2.0 * effRadiusM);
    double stackProfile[2001];
    bool hasProfile = false;
    bool profileAllEqual = false;
    double flatGroundH = 0.0;
    double s0 = 0.0, s1 = 0.0, groundA = a.heightM, groundB = b.heightM;
    if (externalProfile && d > 0.0) {
        hasProfile = true;
        double sy = 0.0, sxy = 0.0;
        const double hFirst = std::max(0.0, externalProfile[0]);
        bool allEq = true;
        for (int i = 0; i < n; ++i) {
            const double h = std::max(0.0, externalProfile[i]);
            stackProfile[i] = h;
            if (h != hFirst) allEq = false;
            if (i > 0 && i < n - 1) {
                const double di = spacing * i;
                const double ray = a.heightM + rise * di - di * (d - di) * bulge;
                r.clearanceM = std::min(r.clearanceM, ray - h);
            }
            sy += h, sxy += static_cast<double>(i) * h;
        }
        profileAllEqual = allEq;
        if (allEq) {
            flatGroundH = hFirst;
            s0 = s1 = hFirst;
            groundA = a.heightM - hFirst;
            groundB = b.heightM - hFirst;
        } else {
            const double nn = static_cast<double>(n);
            const double sx = nn * (nn - 1.0) / 2.0, sxx = (nn - 1.0) * nn * (2.0 * nn - 1.0) / 6.0;
            const double den = nn * sxx - sx * sx;
            const double slope = den > 0.0 ? (nn * sxy - sx * sy) / den : 0.0;
            const double intercept = (sy - slope * sx) / nn;
            s0 = std::min(intercept, stackProfile[0]);
            s1 = std::min(intercept + slope * (nn - 1.0), stackProfile[n - 1]);
            groundA = a.heightM - stackProfile[0];
            groundB = b.heightM - stackProfile[n - 1];
        }
    } else if (!useExternalFlat && o.ground && d > 0.0 && std::isfinite(o.ground->resolutionM())) {
        hasProfile = true;
        std::fill_n(stackProfile, n, 0.0);
        o.ground->profile(a.latitudeRad, a.longitudeRad, b.latitudeRad, b.longitudeRad, n, spacing, stackProfile);
        // One pass: the sea's surface under the ground, the straight ray's clearance of the terrain in the 4/3 earth, and the
        // least-squares line's sums (smoothSurface's, in its order)
        double sy = 0.0, sxy = 0.0;
        const double hFirst = std::max(0.0, stackProfile[0]);
        bool allEq = true;
        for (int i = 0; i < n; ++i) {
            double& h = stackProfile[i];
            h = std::max(0.0, h);
            if (h != hFirst) allEq = false;
            if (i > 0 && i < n - 1) {
                const double di = spacing * i;
                const double ray = a.heightM + rise * di - di * (d - di) * bulge;
                r.clearanceM = std::min(r.clearanceM, ray - h);
            }
            sy += h, sxy += static_cast<double>(i) * h;
        }
        profileAllEqual = allEq;
        if (allEq) {
            flatGroundH = hFirst;
            s0 = s1 = hFirst;
            groundA = a.heightM - hFirst;
            groundB = b.heightM - hFirst;
        } else {
            // The terminals over the profile's smooth surface (P.526-15 4.5.4) - P.528's heights.
            const double nn = static_cast<double>(n);
            const double sx = nn * (nn - 1.0) / 2.0, sxx = (nn - 1.0) * nn * (2.0 * nn - 1.0) / 6.0; // (sums of i and i^2: exact)
            const double den = nn * sxx - sx * sx;
            const double slope = den > 0.0 ? (nn * sxy - sx * sy) / den : 0.0;
            const double intercept = (sy - slope * sx) / nn;
            s0 = std::min(intercept, stackProfile[0]);
            s1 = std::min(intercept + slope * (nn - 1.0), stackProfile[n - 1]); // (no terminal below the surface's ground)
            groundA = a.heightM - stackProfile[0];
            groundB = b.heightM - stackProfile[n - 1];
        }
    } else {
        // Constant-height flat ground (or sea level without a ground): ray(di) - flatH is strictly convex in di.
        // Exact discrete minimum over i in [1, n - 2] lies at an endpoint or adjacent to xStar = 0.5 * (d - rise / bulge).
        if (useExternalFlat) {
            flatGroundH = std::max(0.0, externalFlatH);
            s0 = s1 = flatGroundH;
            groundA = a.heightM - flatGroundH;
            groundB = b.heightM - flatGroundH;
        } else if (o.ground && d > 0.0) {
            flatGroundH = std::max(0.0, o.ground->pointHeightAboveEllipsoidM(a.latitudeRad, a.longitudeRad));
            s0 = s1 = flatGroundH;
            groundA = a.heightM - flatGroundH;
            groundB = b.heightM - flatGroundH;
        }
        auto rayAt = [&](int i) noexcept {
            const double di = spacing * i;
            return a.heightM + rise * di - di * (d - di) * bulge - flatGroundH;
        };
        r.clearanceM = std::min(r.clearanceM, std::min(rayAt(1), rayAt(n - 2)));
        if (spacing > 0.0) {
            const double xStar = 0.5 * (d - rise / bulge);
            const int lo = std::clamp(static_cast<int>(std::floor(xStar / spacing)), 1, n - 2);
            for (int i = std::max(1, lo - 1); i <= std::min(n - 2, lo + 2); ++i)
                r.clearanceM = std::min(r.clearanceM, rayAt(i));
        }
    }
    r.terrainMasked = r.clearanceM < 0.0;
    if (o.skipLossIfMasked && r.terrainMasked) {
        return r;
    }
    const double hte = std::max(a.heightM - s0, kP528MinM), hre = std::max(b.heightM - s1, kP528MinM);

    const double fMhz = o.frequencyHz / 1e6;
    const bool itmFits = o.model == PathModel::Itm && fMhz >= 20.0 && fMhz <= 20000.0 && d >= 1000.0 && d <= 2000e3 &&
                         groundA >= kItmMinM && groundA <= kItmMaxM && groundB >= kItmMinM && groundB <= kItmMaxM;
    if (itmFits) {
        double pfl[2003];
        pfl[0] = n - 1, pfl[1] = spacing;
        if (hasProfile) std::copy(stackProfile, stackProfile + n, pfl + 2);
        else std::fill(pfl + 2, pfl + 2 + n, flatGroundH);
        ntia::ItmResult itm;
        r.code = ntia::itmP2p(groundA, groundB, pfl, o.climate, o.surfaceRefractivity, fMhz, o.polarization, o.permittivity,
                              o.conductivity, 0x0 /* single message */, o.timePercent, 50.0, 50.0, itm);
        r.viaItm = true;
        r.mode = static_cast<PathMode>(std::clamp(itm.mode, 1, 3));
        r.gasDb = ntia::p676SlantIntegralDb(o.frequencyHz / 1e9, slant / 1000.0, a.heightM / 1000.0, b.heightM / 1000.0);
        r.basicDb = itm.lossDb + r.gasDb;
    } else {
        // P.528: the lower terminal first
        const double lo = std::min(hte, hre), hi = std::max(hte, hre);
        ntia::P528Result p;
        r.code = ntia::p528(d / 1000.0, std::min(lo, kP528MaxM), std::min(hi, kP528MaxM), std::clamp(fMhz, 100.0, 30000.0),
                            o.polarization, std::clamp(o.timePercent, 1.0, 99.0), p);
        if (r.code == 0 || r.code == 11) {
            r.mode = static_cast<PathMode>(std::clamp(p.mode, 1, 3));
            r.basicDb = p.lossDb;
            r.gasDb = p.gasDb;
        } else { // (outside P.528's inputs: free space and the gases)
            r.gasDb = ntia::p676SlantIntegralDb(o.frequencyHz / 1e9, slant / 1000.0, a.heightM / 1000.0, b.heightM / 1000.0);
            r.basicDb = r.freeSpaceDb + r.gasDb;
        }
        // Smooth-earth refractive horizon shift relative to P.528's fixed k=4/3 median atmosphere
        // (exact 0-ULP no-op at N_s = 301; lowers diffraction loss in maritime super-refraction ducts
        // and raises it in dry sub-refraction while strictly preserving free-space + gas lower bound).
        if (effRadiusM != kEffectiveRadiusM && d > 100.0) {
            const double smoothRefr = bullingtonFlatDb(n, spacing, hte, hre, lambda, effRadiusM);
            const double smoothStd = bullingtonFlatDb(n, spacing, hte, hre, lambda, kEffectiveRadiusM);
            r.basicDb = std::max(r.freeSpaceDb + r.gasDb, r.basicDb + (smoothRefr - smoothStd));
        }
        // The terrain's excess over the smooth earth: delta-Bullington (P.526-15 4.5.4)
        if (!hasProfile || profileAllEqual) {
            if (groundA == hte && groundB == hre) {
                r.terrainDb = 0.0;
            } else {
                const double actual = bullingtonFlatDb(n, spacing, groundA, groundB, lambda, effRadiusM);
                const double smooth = bullingtonFlatDb(n, spacing, hte, hre, lambda, effRadiusM);
                r.terrainDb = std::max(0.0, actual - smooth);
            }
        } else {
            const double actual = bullingtonFastDb(stackProfile, n, spacing, a.heightM, b.heightM, lambda, effRadiusM);
            const double smooth = bullingtonFlatDb(n, spacing, hte, hre, lambda, effRadiusM);
            r.terrainDb = std::max(0.0, actual - smooth);
        }
    }

    // Exact 4/3-Earth convex-parabola fraction of the slant path lying below `ceilingM`
    // (ITU-R P.618 / P.838-3 / P.840-9 / Doviak & Zrnic Eq. 2.28):
    //   h(s) = lowH + ((highH - lowH) / d) * s - s * (d - s) / (2 * R_e) = A*s^2 + B*s + lowH.
    // Evaluated on sorted (lowH, highH) for exact path reciprocity, capturing long-range
    // air-to-air rays dipping into the rain/cloud layer via Earth curvature.
    auto curvedFractionBelow = [&](double ceilingM) noexcept -> double {
        const double lowH = std::min(a.heightM, b.heightM), highH = std::max(a.heightM, b.heightM);
        if (d <= 1.0) {
            if (lowH >= ceilingM) return 0.0;
            return (highH <= ceilingM) ? 1.0 : (ceilingM - lowH) / std::max(highH - lowH, 1e-9);
        }
        const double A = bulge; // 1 / (2 * kEffectiveRadiusM) > 0
        const double B = (highH - lowH) / d - A * d;
        const double C = lowH - ceilingM;
        const double disc = B * B - 4.0 * A * C;
        if (!(disc > 0.0)) return 0.0;
        const double sqrtD = std::sqrt(disc);
        double rootS1 = 0.0, rootS2 = 0.0;
        if (B == 0.0) {
            rootS1 = -0.5 * sqrtD / A;
            rootS2 = 0.5 * sqrtD / A;
        } else {
            const double q = -0.5 * (B + std::copysign(sqrtD, B));
            const double r1 = q / A;
            const double r2 = (q != 0.0) ? (C / q) : 0.0;
            rootS1 = std::min(r1, r2);
            rootS2 = std::max(r1, r2);
        }
        const double loS = std::clamp(rootS1, 0.0, d);
        const double hiS = std::clamp(rootS2, 0.0, d);
        return std::clamp((hiS - loS) / d, 0.0, 1.0);
    };

    if (o.rainRateMmH > 0.0) {
        const double fraction = curvedFractionBelow(o.rainHeightM);
        if (fraction > 0.0) {
            const double elevation = std::fabs(a.heightM <= b.heightM ? r.elevationRad[0] : r.elevationRad[1]); // (at the lower end)
            const double tilt = o.polarization == 1 ? kPi / 2.0 : 0.0;
            r.rainDb = rainSpecificDbPerKm(o.frequencyHz / 1e9, o.rainRateMmH, elevation, tilt) * slant * fraction / 1000.0;
        }
    }
    if (o.cloudLwcGm3 > 0.0 && o.cloudTopM > o.cloudBaseM) {
        // Because h(s) is convex, {h <= cloudBaseM} is a subset of {h <= cloudTopM}, so the exact
        // path measure inside [cloudBaseM, cloudTopM] equals fractionBelow(top) - fractionBelow(base),
        // even when a curved ray dips below cloudBaseM and traverses the cloud deck twice.
        const double cloudFrac = std::clamp(curvedFractionBelow(o.cloudTopM) - curvedFractionBelow(o.cloudBaseM), 0.0, 1.0);
        if (cloudFrac > 0.0) {
            r.cloudDb = cloudSpecificDbPerKm(o.frequencyHz / 1e9, o.cloudLwcGm3, o.cloudTempK) * slant * cloudFrac / 1000.0;
        }
    }
    r.totalDb = r.basicDb + r.terrainDb + r.rainDb + r.cloudDb;
    return r;
}

} // namespace

PathResult computePath(const Terminal& a, const Terminal& b, const PathOptions& o) {
    return computePathCore(a, b, o, nullptr, 0, 0.0, false, 0.0);
}

PathResult computePathFromProfile(const Terminal& a, const Terminal& b, const PathOptions& o,
                                  const double* heightsM, int n, double spacingM, double flatHeightM) {
    return computePathCore(a, b, o, heightsM, n, spacingM, heightsM == nullptr, flatHeightM);
}

} // namespace fsim::ms::rf
