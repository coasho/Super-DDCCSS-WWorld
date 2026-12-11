#pragma once
// Two-mode continuous-time IMM using the existing nonlinear UKF components.
// Mixing and probability update: Bar-Shalom et al. (2001), independently
// comparable with FilterPy IMMEstimator (MIT). No equipment parameters are fitted
// here. q and the mean model sojourn are explicit caller inputs.
#include "simulation/mission_systems/track/Filters.h"
#include <array>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>

namespace fsim::ms::track {

class Imm {
public:
    Imm(const Gaussian& initial, const ConstantVelocity& quiet,
        const ConstantVelocity& maneuver, double sojournS)
        : states_{initial, initial}, models_{quiet, maneuver}, sojournS_(sojournS) {
        if (!std::isfinite(sojournS_) || sojournS_ <= 0) throw std::invalid_argument("IMM sojourn must be positive");
        for (const auto& m : models_) for (double q : m.q)
            if (!std::isfinite(q) || q < 0) throw std::invalid_argument("IMM diffusion must be nonnegative");
    }

    void predictTo(double t) {
        if (!std::isfinite(t) || t < states_[0].t) throw std::invalid_argument("IMM prediction time moved backwards");
        const double stay = .5 + .5 * std::exp(-2 * (t - states_[0].t) / sojournS_);
        const double transition[2][2] = {{stay,1-stay},{1-stay,stay}};
        const auto old = states_;
        const auto prior = probabilities_;
        for (std::size_t j=0;j<2;++j) {
            const double c = prior[0]*transition[0][j]+prior[1]*transition[1][j];
            if (!(c>0)) {
                states_[j]=predict(old[j],t,models_[j]);
                probabilities_[j]=0;
                continue;
            }
            states_[j] = predict(reduce({old[0],old[1]},
                {prior[0]*transition[0][j]/c,prior[1]*transition[1][j]/c}),t,models_[j]);
            probabilities_[j] = c;
        }
    }

    bool observe(const Meas& z, const RadarMeasurement& model, Filter filter) {
        std::array<Gaussian,2> posterior;
        std::array<double,2> logs;
        for (std::size_t j=0;j<2;++j) {
            const auto mp = predictMeasurement(states_[j],model,filter);
            MeasCovar l;
            if (!cholesky(mp.s,l) || !update(states_[j],mp,z,posterior[j])) return false;
            const auto d = RadarMeasurement::difference(z,mp.z);
            double logdet=0,quadratic=0;Meas whitened;
            for (std::size_t k=0;k<4;++k) {
                double v=d.a[k];for(std::size_t i=0;i<k;++i)v-=l(k,i)*whitened.a[i];
                whitened.a[k]=v/l(k,k);quadratic+=whitened.a[k]*whitened.a[k];logdet+=2*std::log(l(k,k));
            }
            logs[j]=std::log(probabilities_[j])-.5*(quadratic+logdet+4*std::log(2*kPi));
        }
        const double peak=std::max(logs[0],logs[1]);
        const double a=std::exp(logs[0]-peak),b=std::exp(logs[1]-peak);
        if (!std::isfinite(a+b) || !(a+b>0)) return false;
        states_=posterior;
        // A zero posterior is legal; the next positive-time transition can
        // make that model reachable again. No arbitrary likelihood floor.
        probabilities_={a/(a+b),b/(a+b)};
        return true;
    }

    /// Bar-Shalom IMM-JPDA mode-bank update: updates each mode j with its mode-conditioned JPDA
    /// marginal-weighted Gaussian mixture (preserving spread-of-innovations covariance) and updates
    /// mode probabilities mu_k^j from the mode-conditioned composite association likelihood.
    /// `measurements` and `models` correspond to validated detections (length m >= 0); `weights` has
    /// length m + 1 with `weights[0]` = missed-detection marginal beta_0 and `weights[1..m]` = beta_i.
    bool observeJpda(const std::vector<Meas>& measurements, const std::vector<RadarMeasurement>& models,
                     const std::vector<double>& weights, double pd, double pg, double clutterDensity,
                     double gateChiSq, Filter filter) {
        const std::size_t m = measurements.size();
        if (models.size() != m || weights.size() != m + 1) return false;
        if (m == 0) {
            // Pure missed detection: retain predicted mode states and Markov-predicted mode priors.
            return true;
        }
        const double cz = kPi * kPi / 2.0;
        const double missLik = std::max(1.0 - pd * pg, 1e-12);
        std::array<Gaussian, 2> posterior;
        std::array<double, 2> modeLogLik{};
        for (std::size_t j = 0; j < 2; ++j) {
            std::vector<Gaussian> comps;
            comps.reserve(m + 1);
            comps.push_back(states_[j]); // i = 0: missed detection retains mode j prior
            double logCompMax = -std::numeric_limits<double>::infinity();
            std::vector<double> logTerms;
            logTerms.reserve(m + 1);
            if (weights[0] > 0.0) {
                const double lt0 = std::log(weights[0]) + std::log(missLik);
                logTerms.push_back(lt0);
                logCompMax = std::max(logCompMax, lt0);
            }
            for (std::size_t i = 0; i < m; ++i) {
                const auto mp = predictMeasurement(states_[j], models[i], filter);
                Gaussian g = states_[j];
                MeasCovar l;
                const bool ok = cholesky(mp.s, l) && update(states_[j], mp, measurements[i], g);
                comps.push_back(g);
                if (!ok || !(weights[i + 1] > 0.0)) continue;
                const auto d = RadarMeasurement::difference(measurements[i], mp.z);
                double logdet = 0.0, quadratic = 0.0;
                Meas whitened;
                for (std::size_t k = 0; k < 4; ++k) {
                    double v = d.a[k];
                    for (std::size_t r = 0; r < k; ++r) v -= l(k, r) * whitened.a[r];
                    whitened.a[k] = v / l(k, k);
                    quadratic += whitened.a[k] * whitened.a[k];
                    logdet += 2.0 * std::log(l(k, k));
                }
                double logPdf = -0.5 * (quadratic + logdet + 4.0 * std::log(2.0 * kPi)) + std::log(std::max(pd, 1e-12));
                if (clutterDensity >= 0.0) {
                    logPdf -= std::log(std::max(clutterDensity, 1e-30));
                } else {
                    logPdf += std::log(cz * gateChiSq * gateChiSq * std::exp(0.5 * logdet) / static_cast<double>(m));
                }
                const double lti = std::log(weights[i + 1]) + logPdf;
                logTerms.push_back(lti);
                logCompMax = std::max(logCompMax, lti);
            }
            posterior[j] = reduce(comps, weights);
            if (!std::isfinite(logCompMax)) {
                modeLogLik[j] = -std::numeric_limits<double>::infinity();
            } else {
                double sumExp = 0.0;
                for (double lt : logTerms) sumExp += std::exp(lt - logCompMax);
                modeLogLik[j] = std::log(std::max(probabilities_[j], 1e-30)) + logCompMax + std::log(std::max(sumExp, 1e-30));
            }
        }
        const double peak = std::max(modeLogLik[0], modeLogLik[1]);
        if (std::isfinite(peak)) {
            const double a = std::exp(modeLogLik[0] - peak);
            const double b = std::exp(modeLogLik[1] - peak);
            if (std::isfinite(a + b) && (a + b) > 0.0) {
                probabilities_ = {a / (a + b), b / (a + b)};
            }
        }
        states_ = posterior;
        return true;
    }

    Gaussian state() const { return reduce({states_[0],states_[1]},{probabilities_[0],probabilities_[1]}); }
    const std::array<Gaussian,2>& modes() const noexcept { return states_; }
    const std::array<double,2>& probabilities() const noexcept { return probabilities_; }

private:
    std::array<Gaussian,2> states_;
    std::array<ConstantVelocity,2> models_;
    std::array<double,2> probabilities_{.5,.5};
    double sojournS_;
};

} // namespace fsim::ms::track
