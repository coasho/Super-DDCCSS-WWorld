#pragma once
// Explicit measurement-level residual error mechanisms. Equipment coefficients
// require independent calibration; these equations do not supply those data.
#include "simulation/mission_systems/radar/Signal.h"
#include <array>
#include <cmath>
#include <complex>
#include <limits>
#include <algorithm>
#include <stdexcept>

namespace fsim::ms::radar {

struct ErrorParameters {
    double azimuthBiasRad=0,elevationBiasRad=0;
    double radomeAzimuthSlope=0,radomeElevationSlope=0;
    double driftStdRad=0,correlationS=60;
    double glintExtentFraction=0;
    double reflectionCoefficient=0,multipathStdRad=0;
    bool valid()const noexcept {
        for(double v:{azimuthBiasRad,elevationBiasRad,radomeAzimuthSlope,radomeElevationSlope,driftStdRad,
                      correlationS,glintExtentFraction,reflectionCoefficient,multipathStdRad})if(!std::isfinite(v))return false;
        return driftStdRad>=0&&correlationS>0&&glintExtentFraction>=0&&std::fabs(reflectionCoefficient)<=1&&multipathStdRad>=0;
    }
    bool enabled()const noexcept {
        return azimuthBiasRad!=0||elevationBiasRad!=0||radomeAzimuthSlope!=0||radomeElevationSlope!=0||
               driftStdRad>0||glintExtentFraction>0||reflectionCoefficient!=0;
    }
};

class MeasurementErrors {
public:
    explicit MeasurementErrors(ErrorParameters p={},std::uint64_t seed=1):p_(p),stream_(seed){if(!p.valid())throw std::invalid_argument("Invalid radar residual-error model");}
    void reseed(std::uint64_t seed){stream_.reseed(seed);time_=std::numeric_limits<double>::quiet_NaN();drift_={};}
    void advance(double time) {
        if(!p_.enabled())return;
        if(p_.driftStdRad>0) {
            const double rho=std::isfinite(time_)?std::exp(-std::max(0.,time-time_)/p_.correlationS):0.;
            const double sigma=p_.driftStdRad*std::sqrt(std::max(0.,1-rho*rho));
            if(sigma>0)for(double& b:drift_)b=rho*b+sigma*stream_.normal();
        }
        time_=time;
    }
    std::array<double,2> bias(double az,double el,double range,double extentRmsM) {
        std::array<double,2> out={p_.azimuthBiasRad+p_.radomeAzimuthSlope*az+drift_[0],
                                  p_.elevationBiasRad+p_.radomeElevationSlope*el+drift_[1]};
        const double sigma=glintSigma(range,extentRmsM);
        if(sigma>0)for(double& b:out) {
            // Student-t4 normalized to unit variance: a finite-variance,
            // heavy-tailed extended-target residual, not white thermal noise.
            double chi=0;for(int i=0;i<4;++i){const double n=stream_.normal();chi+=n*n;}
            if(!(chi>0))b=std::numeric_limits<double>::quiet_NaN();
            else b+=sigma*std::sqrt(2/chi)*stream_.normal();
        }
        return out;
    }
    double glintSigma(double range,double extentRmsM)const noexcept {
        return range>0&&extentRmsM>0?p_.glintExtentFraction*extentRmsM/range:0.;
    }
    double angularVariance(double range,double extentRmsM,bool multipath)const noexcept {
        const double g=glintSigma(range,extentRmsM);
        return g*g+p_.driftStdRad*p_.driftStdRad+(multipath?p_.multipathStdRad*p_.multipathStdRad:0.);
    }
    /// Coherent direct/image arrival centroid. Propagation power remains owned
    /// by the radio-path model; this models the unresolved angular residual.
    static bool reflectedDirection(const std::array<double,3>& direct,const std::array<double,3>& image,
                                   double pathDifference,double wavelength,double reflection,std::array<double,3>& out) {
        if(!(wavelength>0)||!std::isfinite(pathDifference)||!std::isfinite(reflection)||std::fabs(reflection)>1)return false;
        constexpr double tau=6.2831853071795864769;
        const std::complex<double> echo=std::polar(1.,std::remainder(tau*pathDifference/wavelength,tau))*reflection;
        const auto total=1.+echo;
        if(!(std::norm(total)>std::numeric_limits<double>::epsilon()))return false; // null: no valid angle estimate
        const double weight=(echo/total).real();double norm=0;
        for(std::size_t i=0;i<3;++i){out[i]=direct[i]+weight*(image[i]-direct[i]);norm+=out[i]*out[i];}
        if(!(norm>0)||!std::isfinite(norm))return false;
        for(double& v:out)v/=std::sqrt(norm);
        return true;
    }

    /// Pierson-Moskowitz fully-developed sea surface RMS wave height sigma_h (m) from 10 m wind speed U_10 (m/s):
    ///   m_0 = (alpha / (4 * beta)) * U_10^4 / g^2,  alpha = 8.1e-3, beta = 0.74, g = 9.80665 m/s^2
    ///   sigma_h = sqrt(m_0) = 0.005334 * U_10^2 (H_s = 4 * sigma_h, capped at 14 m WMO Sea State 9).
    /// Returns 0.0 for calm air (U_10 <= 0), preserving smooth-surface regressions bit-for-bit.
    static double seaRmsHeightFromWindM(double windSpeedMs) noexcept {
        if (!std::isfinite(windSpeedMs) || !(windSpeedMs > 0.0)) return 0.0;
        constexpr double kAlpha = 8.1e-3;
        constexpr double kBeta = 0.74;
        constexpr double kG = 9.80665;
        const double coeff = std::sqrt(kAlpha / (4.0 * kBeta)) / kG; // ~0.00533434 s^2/m
        return std::min(3.5, coeff * windSpeedMs * windSpeedMs);
    }

    /// Miller-Brown-Vegh (1984) / Blake (1986) rough-surface coherent specular reflection attenuation factor:
    ///   g = 2 * pi * sigma_h * sin(psi) / lambda,   x = 2 * g^2
    ///   rho_s = exp(-x) * I_0(x) in (0, 1].
    /// Uses exact std::cyl_bessel_i for x <= 20 and Abramowitz & Stegun 9.7.1 asymptotic expansion for x > 20
    /// to avoid overflow/underflow at high frequency or rough sea states.
    static double roughSurfaceSpecularFactor(double rmsHeightM, double sinGrazing, double wavelengthM) noexcept {
        if (!std::isfinite(rmsHeightM) || !std::isfinite(sinGrazing) || !std::isfinite(wavelengthM)) return 1.0;
        if (!(rmsHeightM > 0.0) || !(sinGrazing > 0.0) || !(wavelengthM > 0.0)) return 1.0;
        constexpr double kTwoPi = 6.2831853071795864769;
        const double g = kTwoPi * rmsHeightM * std::clamp(sinGrazing, 0.0, 1.0) / wavelengthM;
        const double x = 2.0 * g * g;
        if (!(x > 1e-12)) return 1.0;
        if (x <= 20.0) {
            const double val = std::exp(-x) * std::cyl_bessel_i(0.0, x);
            return std::isfinite(val) ? std::clamp(val, 0.0, 1.0) : 1.0;
        }
        const double invX = 1.0 / x;
        const double series = 1.0 + invX * (0.125 + invX * (0.0703125 + invX * 0.0732421875));
        const double val = series / std::sqrt(kTwoPi * x);
        return std::isfinite(val) ? std::clamp(val, 0.0, 1.0) : 0.0;
    }

    /// ITU-R P.453-14 (Smith-Weintraub) surface radio refractivity N_s (N-units = (n - 1) * 1e6):
    ///   N_s = (77.6 / T) * (P_hPa + 4810 * e_hPa / T)
    /// with Buck/Magnus saturation water-vapor pressure e_s(T) scaled by relative humidity in [0, 1].
    /// Typical standard atmosphere (288.15 K, 101325 Pa, RH=0.60) yields N_s ~= 318.8 N-units.
    static double surfaceRefractivityN(double tempSeaLevelK, double pressureSeaLevelPa,
                                       double relativeHumidity01) noexcept {
        const double tK = (std::isfinite(tempSeaLevelK) && tempSeaLevelK > 180.0 && tempSeaLevelK < 340.0)
                              ? tempSeaLevelK
                              : 288.15;
        const double pHpa = (std::isfinite(pressureSeaLevelPa) && pressureSeaLevelPa > 20000.0 && pressureSeaLevelPa < 120000.0)
                                ? (pressureSeaLevelPa * 0.01)
                                : 1013.25;
        const double rh = std::clamp(std::isfinite(relativeHumidity01) ? relativeHumidity01 : 0.5, 0.0, 1.0);
        const double tC = tK - 273.15;
        // ITU-R P.453-14 Eq. (2) / Buck saturation vapor pressure over liquid water (hPa)
        const double eSatHpa = 6.1121 * std::exp((17.502 * tC) / std::max(tC + 240.97, 1.0));
        const double eHpa = rh * eSatHpa;
        const double ns = (77.6 / tK) * (pHpa + (4810.0 * eHpa) / tK);
        return std::isfinite(ns) ? std::clamp(ns, 50.0, 600.0) : 315.0;
    }

    /// ITU-R P.527-6 double-Debye complex relative permittivity (eps' - j*eps'') for Earth surfaces.
    /// Seawater uses exact ITU-R P.527-6 salinity/temperature polynomials (default T = 15 C, S = 35 ppt);
    /// average land uses ITU-R P.527-6 medium-dry ground (eps_r = 15, sigma = 0.005 S/m).
    static std::complex<double> surfaceComplexPermittivity(double frequencyHz, bool seawater,
                                                           double tempC = 15.0, double salinityPpt = 35.0) noexcept {
        const double fGHz = std::max(1.0e-4, (std::isfinite(frequencyHz) && frequencyHz > 0.0) ? (frequencyHz * 1.0e-9) : 10.0);
        if (!seawater) {
            return {15.0, -(18.0 * 0.005) / fGHz};
        }
        const double t = std::clamp(std::isfinite(tempC) ? tempC : 15.0, -2.0, 40.0);
        const double s = std::clamp(std::isfinite(salinityPpt) ? salinityPpt : 35.0, 0.0, 45.0);
        const double theta = 300.0 / (t + 273.15) - 1.0;
        const double epsS = 77.66 + 103.3 * theta;
        const double eps1 = 0.0671 * epsS;
        const double epsInf = 3.52 - 7.52 * theta;
        const double f1 = 20.20 - 146.4 * theta + 316.0 * theta * theta;
        const double f2 = 39.8 * f1;

        const double epsSs = epsS * std::exp(-3.33330e-3 * s + 4.74868e-6 * s * s);
        const double eps1s = eps1 * std::exp(-6.28908e-3 * s + 1.76032e-4 * s * s - 9.22144e-5 * t * s);
        const double epsInfs = epsInf * (1.0 + s * (-2.04265e-3 + 1.57883e-4 * t));
        const double t2 = t * t, t3 = t2 * t, t4 = t2 * t2;
        const double f1s = std::max(1.0e-3, f1 * (1.0 + s * (2.3232e-3 - 7.9208e-5 * t + 3.6764e-6 * t2 +
                                                             3.5594e-7 * t3 + 8.9795e-9 * t4)));
        const double f2s = std::max(1.0e-2, f2 * (1.0 + s * (-1.99723e-2 + 1.81176e-4 * t)));

        const double sigma35 = 2.903602 + 8.607e-2 * t + 4.738817e-4 * t2 - 2.991e-6 * t3 + 4.3047e-9 * t4;
        const double s2 = s * s;
        const double r15 = (s * (37.5109 + 5.45216 * s + 1.4409e-2 * s2)) / (1004.75 + 182.283 * s + s2);
        const double alpha0 = (6.9431 + 3.2841 * s - 9.9486e-2 * s2) / (84.850 + 69.024 * s + s2);
        const double alpha1 = 49.843 - 0.2276 * s + 1.98e-3 * s2;
        const double rt15 = 1.0 + (alpha0 * (t - 15.0)) / std::max(alpha1 + t, 1.0);
        const double sigmaSw = std::max(0.0, sigma35 * r15 * rt15);

        const double r1 = fGHz / f1s, r2 = fGHz / f2s;
        const double d1 = 1.0 + r1 * r1, d2 = 1.0 + r2 * r2;
        const double epsRe = (epsSs - eps1s) / d1 + (eps1s - epsInfs) / d2 + epsInfs;
        const double epsIm = (r1 * (epsSs - eps1s)) / d1 + (r2 * (eps1s - epsInfs)) / d2 + (18.0 * sigmaSw) / fGHz;
        return {epsRe, -epsIm};
    }

    /// Exact complex Fresnel specular reflection coefficient Gamma(psi, pol) for grazing angle sin(psi) in [0, 1].
    /// `polarizationRad` follows Spec::polarizationRad: 0 = Vertical (V-pol, exhibits pseudo-Brewster dip),
    /// pi/2 = Horizontal (H-pol). Time convention e^{+j omega t}, eps_c = eps' - j*eps''.
    static std::complex<double> fresnelReflection(double sinGrazing, double frequencyHz,
                                                  double polarizationRad, bool seawater) noexcept {
        if (!std::isfinite(sinGrazing) || !(sinGrazing >= 0.0)) return {-1.0, 0.0};
        const double s = std::clamp(sinGrazing, 0.0, 1.0);
        const double c2 = std::max(0.0, 1.0 - s * s);
        const std::complex<double> eps = surfaceComplexPermittivity(frequencyHz, seawater);
        std::complex<double> u = std::sqrt(eps - c2);
        if (u.real() < 0.0) u = -u;
        const std::complex<double> gammaH = (s - u) / (s + u);
        const std::complex<double> epsS = eps * s;
        const std::complex<double> gammaV = (epsS - u) / (epsS + u);
        const double pol = std::isfinite(polarizationRad) ? polarizationRad : 0.0;
        const double cp = std::cos(pol), sp = std::sin(pol);
        return (cp * cp) * gammaV + (sp * sp) * gammaH;
    }

    /// Blake (1986) Ch. 6 / Barton (2013) Ch. 6 coherent two-way multipath propagation SNR delta 40*log10(F) (dB):
    ///   r_eff = g_img_over_dir * D * rho_s * Gamma * exp(-j * 2*pi * deltaR / lambda)
    ///   F = max(0.22, |1 + r_eff|)  -> deltaSnrDb in [-26.3 dB horizon null, +12.04 dB lobe peak].
    static double twoWayMultipathSnrDb(double pathDifferenceM, double wavelengthM,
                                       std::complex<double> fresnelGamma, double divergenceD,
                                       double roughnessRhoS, double imageOverDirectVoltage) noexcept {
        if (!std::isfinite(pathDifferenceM) || !std::isfinite(wavelengthM) || !(wavelengthM > 0.0) ||
            !std::isfinite(divergenceD) || !std::isfinite(roughnessRhoS) || !std::isfinite(imageOverDirectVoltage)) {
            return 0.0;
        }
        const double scale = std::clamp(divergenceD, 0.0, 1.0) * std::clamp(roughnessRhoS, 0.0, 1.0) *
                             std::clamp(imageOverDirectVoltage, 0.0, 1.5);
        if (!(scale > 1.0e-4)) return 0.0;
        constexpr double kTwoPi = 6.2831853071795864769;
        const double phase = std::remainder(-kTwoPi * pathDifferenceM / wavelengthM, kTwoPi);
        const std::complex<double> rEff = scale * fresnelGamma * std::polar(1.0, phase);
        const double f = std::max(0.22, std::abs(1.0 + rEff));
        const double deltaDb = 40.0 * std::log10(f);
        return std::isfinite(deltaDb) ? std::clamp(deltaDb, -26.5, 12.05) : 0.0;
    }

    /// Tropospheric apparent radar elevation bending bias delta_el (rad >= 0, upward toward local Earth zenith)
    /// for a slant ray in a Bean & Dutton (1966) / Blake (1986) exponential refractivity atmosphere
    /// N(h) = N_s * exp(-c_e * h), c_e = 0.136 km^-1 (H_s = 7.35 km):
    ///   delta_el = 1e-6 * c_e * N_s * cos(el) * int_0^R (1 - s/R) * exp(-c_e * h(s)) ds
    /// Evaluated via 3-point Gauss-Legendre quadrature (exact to < 1e-6 across 0..500 km, zero horizon singularity).
    static double troposphericElevationBendingRad(double hSensorM, double hTargetM, double slantRangeM,
                                                  double surfaceRefractivityNs) noexcept {
        if (!std::isfinite(hSensorM) || !std::isfinite(hTargetM) || !std::isfinite(slantRangeM) ||
            !std::isfinite(surfaceRefractivityNs) || !(slantRangeM > 1.0) || !(surfaceRefractivityNs > 0.0)) {
            return 0.0;
        }
        constexpr double kCePerM = 0.136e-3; // CRPL exponential scale decay (1 / 7.353 km)
        constexpr double kEarthR = 6371000.0;
        const double h1 = std::max(0.0, hSensorM);
        const double h2 = std::max(0.0, hTargetM);
        const double dh = h2 - h1;
        const double sinEl = std::clamp(dh / slantRangeM, -1.0, 1.0);
        const double cosEl = std::sqrt(std::max(0.0, 1.0 - sinEl * sinEl));
        if (!(cosEl > 1e-6)) return 0.0;
        // 3-point Gauss-Legendre nodes & weights mapped to u = s / R in [0, 1].
        static constexpr double kU[3] = {0.11270166537925831, 0.5, 0.88729833462074169};
        static constexpr double kW[3] = {0.27777777777777778, 0.44444444444444444, 0.27777777777777778};
        const double bulgeMid = (slantRangeM * slantRangeM * cosEl * cosEl) / (2.0 * kEarthR);
        double integral = 0.0;
        for (int i = 0; i < 3; ++i) {
            const double u = kU[i];
            const double hu = std::max(0.0, h1 + u * dh + u * (1.0 - u) * bulgeMid);
            integral += kW[i] * (1.0 - u) * std::exp(-std::min(kCePerM * hu, 50.0));
        }
        const double biasRad = 1.0e-6 * kCePerM * surfaceRefractivityNs * cosEl * slantRangeM * integral;
        return std::isfinite(biasRad) ? std::clamp(biasRad, 0.0, 0.025) : 0.0;
    }
private:
    ErrorParameters p_;
    signal::Stream stream_;
    std::array<double,2> drift_{};
    double time_=std::numeric_limits<double>::quiet_NaN();
};

} // namespace fsim::ms::radar
