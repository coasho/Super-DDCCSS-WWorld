#include "simulation/flight/AirframeIcing.h"

#include <algorithm>
#include <cmath>

namespace fsim::sim {

namespace {
constexpr double kFreezeK = 273.15;
constexpr double kIceDensityKgM3 = 850.0; // Mixed rime/glaze leading-edge ice density (kg/m^3)
} // namespace

double AirframeIcing::staticTemperatureK(double altitudeMslM, double seaLevelTempK) noexcept {
    const double h = std::clamp(std::isfinite(altitudeMslM) ? altitudeMslM : 0.0, -500.0, 32000.0);
    const double t0 = std::clamp(std::isfinite(seaLevelTempK) ? seaLevelTempK : 288.15, 220.0, 330.0);
    if (h <= 11000.0) return std::max(180.0, t0 - 0.0065 * h);
    const double t11 = std::max(180.0, t0 - 0.0065 * 11000.0);
    if (h <= 20000.0) return t11;
    return t11 + 0.001 * (h - 20000.0);
}

double AirframeIcing::recoveryTemperatureK(double staticTempK, double mach) noexcept {
    const double ts = std::max(150.0, std::isfinite(staticTempK) ? staticTempK : 288.15);
    const double m = std::clamp(std::isfinite(mach) ? mach : 0.0, 0.0, 8.0);
    // Turbulent flat-plate/wing recovery factor r = Pr^(1/3) ~= 0.89, (gamma-1)/2 = 0.2 -> 0.178 * M^2
    return ts * (1.0 + 0.178 * m * m);
}

double AirframeIcing::supercooledLwcGm3(double altitudeMslM, double staticTempK,
                                        double cloudCover, double cloudBaseM, double precipitation) noexcept {
    if (!std::isfinite(staticTempK) || staticTempK >= kFreezeK || staticTempK <= 233.15) {
        return 0.0; // Above 0 C: liquid (non-freezing); below -40 C: homogeneous glaciation (dry ice crystals)
    }
    const double cc = std::isfinite(cloudCover) ? std::clamp(cloudCover, 0.0, 1.0) : 0.0;
    const double pr = std::isfinite(precipitation) ? std::clamp(precipitation, 0.0, 1.0) : 0.0;
    if (!(cc > 0.0) && !(pr > 0.0)) return 0.0;

    const double cb = std::isfinite(cloudBaseM) ? std::max(0.0, cloudBaseM) : 2000.0;
    const double h = std::isfinite(altitudeMslM) ? altitudeMslM : 0.0;

    // FAA 14 CFR Part 25 Appendix C temperature scaling: peak supercooled LWC near -2..-10 C,
    // decaying steadily through mixed-phase -15..-30 C to zero by -40 C.
    const double tC = staticTempK - kFreezeK; // in (-40, 0)
    double tempScale = 1.0;
    if (tC < -5.0) {
        tempScale = std::clamp(std::exp((tC + 5.0) / 16.0), 0.0, 1.0);
        if (tC < -30.0) {
            tempScale *= std::clamp((tC + 40.0) / 10.0, 0.0, 1.0);
        }
    }

    double lwc = 0.0;
    if (cc > 0.0) {
        const double thickM = 800.0 + 2200.0 * cc;
        const double cloudTopM = cb + thickM;
        if (h >= cb && h <= cloudTopM) {
            // Peak cloud LWC up to 0.80 g/m^3 for dense overcast/cumuliform clouds (Part 25 App C Continuous Max)
            const double baseCloudLwc = 0.15 * cc + 0.65 * cc * cc;
            lwc += baseCloudLwc * tempScale;
        }
    }
    if (pr > 0.0) {
        const double rainTopM = std::clamp(cb + 1500.0, 1000.0, 8000.0);
        if (h <= rainTopM) {
            // Supercooled freezing rain / drizzle (SLD) envelope below cloud top
            const double sldTempScale = std::clamp(1.0 + tC / 18.0, 0.15, 1.0);
            lwc += 0.60 * std::pow(pr, 1.2) * sldTempScale;
        }
    }
    return std::clamp(lwc, 0.0, 1.6);
}

void AirframeIcing::configure(IceProtectionClass protection, double refWingAreaM2) noexcept {
    spec_ = AirframeIcingSpec{};
    spec_.protection = protection;
    spec_.refWingAreaM2 = std::clamp(std::isfinite(refWingAreaM2) ? refWingAreaM2 : 28.0, 1.0, 600.0);
    reset();
}

void AirframeIcing::reset() noexcept {
    state_ = AirframeIcingState{};
    glazeShare_ = 0.0;
}

void AirframeIcing::step(const AirframeIcingEnv& env, double dtS) noexcept {
    if (!std::isfinite(dtS) || !(dtS > 0.0)) return;
    // Exact O(1) fast-path when clear air and ice-free: zero overhead on clear missions.
    if (!(env.cloudCover > 0.0) && !(env.precipitation > 0.0) && !hasIce()) {
        state_.lwcGm3 = 0.0;
        state_.icingActive = false;
        state_.glazeRegime = false;
        state_.deltaCd = 0.0;
        state_.liftLossFrac = 0.0;
        state_.severity01 = 0.0;
        return;
    }

    const double ts = staticTemperatureK(env.altitudeMslM, env.seaLevelTempK);
    const double tRec = recoveryTemperatureK(ts, env.mach);
    state_.recoveryTempK = tRec;

    const double lwc = supercooledLwcGm3(env.altitudeMslM, ts, env.cloudCover, env.cloudBaseM, env.precipitation);
    state_.lwcGm3 = lwc;

    const double tas = std::max(0.0, std::isfinite(env.airspeedTrueMs) ? env.airspeedTrueMs : 0.0);
    state_.icingActive = false;
    state_.glazeRegime = false;

    if (tRec > kFreezeK) {
        // Warm ambient air or high-Mach ram aerodynamic heating melts/sheds accumulated ice.
        if (state_.iceThicknessM > 0.0) {
            const double excessK = tRec - kFreezeK;
            // ~0.15 mm/s per 10 K above freezing plus airflow shear shedding at high airspeed
            const double meltRateMs = (1.5e-5 * excessK) * (1.0 + 0.004 * tas);
            state_.iceThicknessM = std::max(0.0, state_.iceThicknessM - meltRateMs * dtS);
            if (state_.iceThicknessM <= 1e-6) {
                state_.iceThicknessM = 0.0;
                glazeShare_ = 0.0;
            }
        }
    } else if (!env.onGround && lwc > 0.0 && tas > 5.0) {
        // Compute effective LWC after anti-ice thermal evaporation (BleedThermal evaporates up to 0.45 g/m^3).
        double effLwc = lwc;
        if (env.antiIceActive && spec_.protection == IceProtectionClass::BleedThermal) {
            effLwc = std::max(0.0, lwc - 0.45);
        }
        if (effLwc > 0.0) {
            const double lwcKgM3 = effLwc * 1e-3;
            const double rateMs = (spec_.collectionEfficiency * lwcKgM3 * tas) / kIceDensityKgM3;
            const double prevThick = state_.iceThicknessM;
            double nextThick = std::min(spec_.maxThicknessM, prevThick + rateMs * dtS);

            // Pneumatic de-ice boots cycle when accretion reaches 6 mm, shedding down to 2.5 mm residual roughness.
            if (env.antiIceActive && spec_.protection == IceProtectionClass::DeIceBoots && nextThick > 0.006) {
                nextThick = 0.0025;
            }
            state_.iceThicknessM = nextThick;
            state_.icingActive = true;

            // Glaze ice dominates when leading-edge recovery temperature is between -8 C and 0 C.
            const double tRecC = tRec - kFreezeK;
            const double instantGlaze = std::clamp((tRecC + 12.0) / 8.0, 0.0, 1.0);
            state_.glazeRegime = (instantGlaze > 0.5);
            const double added = std::max(0.0, nextThick - prevThick);
            if (nextThick > 1e-9 && added > 0.0) {
                glazeShare_ = (glazeShare_ * prevThick + instantGlaze * added) / nextThick;
            }
        }
    }

    // Bragg, Broeren & Blumenthal (2005) aerodynamic penalties: glaze horn formations impart up to ~1.4x
    // stronger parasitic drag rise and lift degradation than smoother rime accretion of equal thickness.
    const double glazeMult = 1.0 + 0.40 * std::clamp(glazeShare_, 0.0, 1.0);
    const double rawSeverity = (state_.iceThicknessM / 0.025) * glazeMult;
    state_.severity01 = std::clamp(rawSeverity, 0.0, 1.0);
    state_.deltaCd = spec_.maxDeltaCd * state_.severity01;
    state_.liftLossFrac = spec_.maxLiftLossFrac * state_.severity01;
}

} // namespace fsim::sim
