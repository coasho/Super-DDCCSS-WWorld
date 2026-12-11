#include "visualization/vfx/flow/FlowFires.h"

#include <algorithm>
#include <cmath>

namespace fsim::world::flowfires {

namespace {

constexpr double kPi = 3.141592653589793;
constexpr double kStepS = 1.0 / 60.0;
constexpr double kRate = 60.0;
constexpr double kLeakTubeM = 8.5;  // a leak's luminous length with no burning time: its tube and the products' spread        // a source's cells to its values within a step (Flow's couple rate, 1/s)
// the smoke Flow's advection adds as what holds it expands (measured: 1.29 - 1.36 times the soot put in, after the
// fireball): the soot put in that much less
constexpr double kSmokeKept = 0.75;

double thinner(double pressurePa) { return std::cbrt(101325.0 / std::max(pressurePa, 100.0)); }
double sphereVolume(double r) { return 4.0 / 3.0 * kPi * r * r * r; }
/// soot (the solver's smoke: 1/m) of so many kg of it spread through so many m^3
double soot(double sootKg, double volumeM3) { return kSmokeKept * kSootExtinction * sootKg / std::max(volumeM3, 1e-6); }

/// Random velocity (Gaussian, `rms` m/s each way) given to a sphere's cells: an eddy of the turbulence the source
/// stands in, from a seed (the same seed the same eddy).
void turbulence(FlowSolver::Sphere& s, double rms, std::uint64_t seed) {
    std::uint64_t x = seed * 6364136223846793005ull + 1442695040888963407ull;
    const auto uniform = [&]() {
        x ^= x >> 33, x *= 0xff51afd7ed558ccdull, x ^= x >> 33, x *= 0xc4ceb9fe1a85ec53ull, x ^= x >> 33;
        return (static_cast<double>(x >> 11) + 0.5) / 9007199254740992.0;
    };
    for (int a = 0; a < 3; ++a) {
        // (Box-Muller)
        const double n = std::sqrt(-2.0 * std::log(uniform())) * std::cos(2.0 * kPi * uniform());
        s.velocity[a] += rms * n;
    }
    s.velocityRate = kRate;
}

/// A moving source over the call: spheres along where it went (`moved`, m, back from where it is), at most 3/4 of its
/// radius apart - the solver's own trace follows a source's velocity, and a source's cells are its fuel's, not its
/// gas's - each its own luid. How much of the swept tube they cover: its volume (m^3), for what is spread through it.
double along(const FlowSolver::Sphere& s, const double moved[3], std::uint64_t luid, std::vector<FlowSolver::Sphere>& out) {
    const double length = std::sqrt(moved[0] * moved[0] + moved[1] * moved[1] + moved[2] * moved[2]);
    const int n = std::clamp(static_cast<int>(std::ceil(length / (0.75 * s.radius))), 1, 32);
    for (int j = 0; j < n; ++j) {
        FlowSolver::Sphere k = s;
        const double back = n > 1 ? static_cast<double>(j) / static_cast<double>(n - 1) : 0.0;
        for (int a = 0; a < 3; ++a) k.at[a] = s.at[a] - moved[a] * back;
        k.luid = luid * 64u + static_cast<std::uint64_t>(j);
        k.traceSamples = 0;
        out.push_back(k);
    }
    return kPi * s.radius * s.radius * length + sphereVolume(s.radius);
}

} // namespace

double pressureAt(const Air& air, double altitudeM) {
    // the standard atmosphere's troposphere and lower stratosphere, from the day's sea level
    const double h = std::max(altitudeM, -500.0);
    const double T0 = air.seaLevelK, lapse = 0.0065, g = 9.80665, R = 287.053;
    const double tropopause = 11000.0;
    if (h <= tropopause) return air.seaLevelPa * std::pow(1.0 - lapse * h / T0, g / (R * lapse));
    const double p11 = air.seaLevelPa * std::pow(1.0 - lapse * tropopause / T0, g / (R * lapse));
    return p11 * std::exp(-g * (h - tropopause) / (R * (T0 - lapse * tropopause)));
}

double ccpsDiameter(double fuelKg, double pressurePa) { return 5.8 * std::cbrt(std::max(fuelKg, 0.0)) * thinner(pressurePa); }
double ccpsDuration(double fuelKg) { return 0.45 * std::cbrt(std::max(fuelKg, 0.0)); }
double detonationDiameter(double tntKg, double pressurePa) {
    // (5.89 W^0.31 m fired at the ground - a hemisphere - and 2^(-1/3) of it in free air: 4.67 W^0.31 m)
    return 5.89 / std::cbrt(2.0) * std::pow(std::max(tntKg, 0.0), 0.31) * thinner(pressurePa);
}
double detonationDuration(double tntKg) { return 0.06 * std::cbrt(std::max(tntKg, 0.0)); }
double jetFlameLength(double rateKgS) { return 0.00326 * std::pow(std::max(rateKgS, 0.0) * 43.0e6, 0.478); }

FlowSolver::Combustion combustion() {
    FlowSolver::Combustion k;
    k.coolingRate = kCooling;
    k.smokePerBurn = 0.0;
    k.divergencePerBurn = 0.0;
    // Hot flame gas rises vigorously as its density deficit (T - T0) / T0, while cooled post-flame soot
    // (still 120..350 K above ambient air in a hydrocarbon pool plume; Briggs 1969 / Heskestad 1984)
    // retains buoyant thermal lift via buoyancyPerSmoke until dilution cools/thins the column!
    k.buoyancyPerTemp = (kFlameK - kAmbientK) / kAmbientK;
    k.buoyancyPerSmoke = 2.4;
    k.buoyancyMaxSmoke = 1.0;
    // its smoke thinning as a plume's does (Flow's advection keeps what it carries: no mixing with the air), so the
    // solver's blocks free once it is gone
    k.smokeFade = 0.0, k.smokeDamping = kSmokeDilution;
    // (and the gas's motion dying away - its expansion's, its rise's - so the blocks free where nothing moves)
    k.velocityDamping = kVelocityDamping;
    // (a block with no smoke left in it freed once its gas is slower than a wake's last stirring)
    k.keepSpeed = kKeepSpeed;
    // Strong vorticity confinement curls flames and rising hydrocarbon plumes into churning turbulent billows!
    k.vorticity = 2.8;
    return k;
}

bool detonation(double tntKg, const double at[3], const double drift[3], double pressurePa, double age, double dt, std::uint64_t luid,
                std::vector<FlowSolver::Sphere>& out) {
    const double burn = kDetonationBurnS * std::cbrt(tntKg);
    const double growS = std::max(burn * 1.35, 0.14);
    if (!(tntKg > 0.0) || age > growS || age < -dt) return age <= growS;
    const double R = 0.5 * detonationDiameter(tntKg, pressurePa);
    const double baseSmoke = soot(kTntSoot * tntKg, sphereVolume(R));
    const double expWindow = std::max(burn, kDetonationGrowSteps * kStepS);
    const bool hotFlash = age <= expWindow;
    auto hashUnit = [](std::uint64_t s) noexcept -> double {
        s = (s ^ (s >> 30)) * 0xbf58476d1ce4e5b9ull;
        s = (s ^ (s >> 27)) * 0x94d049bb133111ebull;
        s ^= (s >> 31);
        return static_cast<double>(s >> 11) / 9007199254740992.0;
    };
    // Spread total calibrated detonation expansion over expWindow across a jittered core and 6 asymmetric swirling
    // lobes so Flow matches photographed fireball diameters/durations while allocating sparse blocks organically
    // without radial CFL wall-slam into cubic Cartesian block faces.
    const double coreAirScale = std::pow(thinner(pressurePa), kDetonationCoreByAir);
    const double growDivS = std::min(expWindow, 0.09);
    const bool injectDiv = age <= growDivS;
    const double totalExpRate = injectDiv
        ? (1.42 * kDetonationVolume * std::pow(tntKg / 8.0, kDetonationVolumeByMass) *
           std::pow(thinner(pressurePa), kDetonationVolumeByAir) * sphereVolume(R) / growDivS)
        : 0.0;
    const double jetSpdBase = std::clamp(0.85 * R / growDivS, 8.0, 32.0);
    const double ageClamped = std::max(age, 0.0);

    // 1) Jittered hot core pocket
    {
        FlowSolver::Sphere core;
        core.radius = std::max(0.54 * coreAirScale * R, 1.05);
        for (int a = 0; a < 3; ++a) {
            const double jitter = (hashUnit(luid * 131u + static_cast<std::uint64_t>(a)) - 0.5) * 0.22 * R;
            core.at[a] = at[a] + drift[a] * ageClamped + jitter;
            core.velocity[a] = drift[a];
        }
        turbulence(core, 0.45 * jetSpdBase, luid * 73u + 1u);
        core.temperature = hotFlash ? 1.0 : 0.04;
        core.temperatureRate = kRate;
        core.smoke = baseSmoke * 1.05;
        core.smokeRate = kRate;
        core.divergence = injectDiv ? std::min((totalExpRate * 0.28) / sphereVolume(core.radius), 140.0) : 0.0;
        core.divergenceRate = kRate;
        core.luid = luid;
        out.push_back(core);
    }

    // 2) 6 asymmetric jagged HE smoke & flash lobes with radial-plus-swirl shear
    static constexpr double kLobeW[6] = {0.14, 0.13, 0.12, 0.12, 0.11, 0.10};
    for (int lobe = 0; lobe < 6; ++lobe) {
        const std::uint64_t sBase = luid * 911u + static_cast<std::uint64_t>(lobe) * 47u;
        const double az = (2.0 * kPi * lobe / 6.0) + (hashUnit(sBase + 1u) - 0.5) * 0.75;
        const double el = ((lobe % 2 == 0) ? 0.38 : -0.32) + (hashUnit(sBase + 2u) - 0.5) * 0.65;
        const double dx = std::cos(az) * std::cos(el);
        const double dy = std::sin(az) * std::cos(el);
        const double dz = std::sin(el);
        const double off = R * (0.34 + 0.28 * hashUnit(sBase + 3u));
        const double rad = std::max(R * coreAirScale * (0.36 + 0.16 * hashUnit(sBase + 4u)), 0.85);
        const double spd = jetSpdBase * (0.65 + 0.65 * hashUnit(sBase + 5u));
        const double swirl = (lobe % 2 == 0 ? 0.38 : -0.38);
        FlowSolver::Sphere s;
        s.radius = rad;
        s.at[0] = at[0] + drift[0] * ageClamped + dx * off;
        s.at[1] = at[1] + drift[1] * ageClamped + dy * off;
        s.at[2] = at[2] + drift[2] * ageClamped + dz * off;
        s.velocity[0] = drift[0] + (dx - swirl * dy) * spd;
        s.velocity[1] = drift[1] + (dy + swirl * dx) * spd;
        s.velocity[2] = drift[2] + (dz + 0.15) * spd;
        s.velocityRate = kRate;
        s.temperature = hotFlash ? (0.86 + 0.14 * hashUnit(sBase + 6u)) : 0.03;
        s.temperatureRate = kRate;
        s.smoke = baseSmoke * (0.90 + 0.75 * hashUnit(sBase + 7u));
        s.smokeRate = kRate;
        s.divergence = injectDiv ? std::min((totalExpRate * kLobeW[lobe]) / sphereVolume(rad), 140.0) : 0.0;
        s.divergenceRate = kRate;
        s.luid = luid + 1u + static_cast<std::uint64_t>(lobe);
        out.push_back(s);
    }
    return true;
}

bool spill(double fuelKg, const double at[3], const double path[3], double pressurePa, double age, double dt, std::uint64_t luid,
           std::vector<FlowSolver::Sphere>& out) {
    const double grow = ccpsDuration(fuelKg) / 3.0;
    if (!(fuelKg > 0.0) || age > std::max(grow, kSpillReleaseS) || age < -dt) return age <= std::max(grow, kSpillReleaseS);
    const double cloud = std::cbrt(fuelKg) * thinner(pressurePa);
    const double fireball = 0.5 * ccpsDiameter(fuelKg, pressurePa);
    const double speed = std::sqrt(path[0] * path[0] + path[1] * path[1] + path[2] * path[2]);
    // Deterministic per-event hash for jagged, asymmetric multi-lobe explosion geometry (NEVER a smooth geometric ball!).
    auto hashUnit = [](std::uint64_t s) noexcept -> double {
        s = (s ^ (s >> 30)) * 0xbf58476d1ce4e5b9ull;
        s = (s ^ (s >> 27)) * 0x94d049bb133111ebull;
        s ^= (s >> 31);
        return static_cast<double>(s >> 11) / 9007199254740992.0;
    };
    // Cap normalized fuel intensity on huge bomber spills (> 1200 kg) so billowing black soot folds stay visible
    // instead of clipping the entire volume to flat saturated white.
    const double baseFuel = kSpillFuel * std::min(std::cbrt(fuelKg), 10.8);
    const double baseSmoke = soot(kSootYield * fuelKg, sphereVolume(fireball));
    const double jetScale = std::clamp(2.0 + 2.0 * cloud, 1.8, 26.0);

    if (age < kSpillReleaseS) {
        const double since = std::min(dt, std::max(age, 0.0));
        const double moved[3] = {path[0] * since, path[1] * since, path[2] * since};
        // 1) Compact ruptured core pocket
        {
            FlowSolver::Sphere core;
            core.radius = std::max(0.42 * cloud, 0.32);
            for (int a = 0; a < 3; ++a) {
                const double jitter = (hashUnit(luid * 131u + static_cast<std::uint64_t>(a)) - 0.5) * 0.28 * cloud;
                core.at[a] = at[a] + path[a] * std::max(age, 0.0) + jitter;
                core.velocity[a] = kSpillCarry * path[a];
            }
            core.fuel = baseFuel * 0.95, core.fuelRate = kRate;
            core.temperature = 1.0, core.temperatureRate = kRate;
            core.smoke = baseSmoke * 1.15, core.smokeRate = kRate;
            core.velocityRate = kRate;
            turbulence(core, 0.65 * jetScale, luid * 97u + 1u);
            along(core, moved, luid, out);
        }
        // 2) 8 jagged high-velocity asymmetric flame-jet fingers tearing violently outward & upward from the core
        for (int lobe = 0; lobe < 8; ++lobe) {
            const std::uint64_t sBase = luid * 997u + static_cast<std::uint64_t>(lobe) * 53u;
            const double az = (2.0 * kPi * lobe / 8.0) + (hashUnit(sBase + 1u) - 0.5) * 0.65;
            const double el = -0.10 + 1.15 * hashUnit(sBase + 2u);
            const double dx = std::cos(az) * std::cos(el);
            const double dy = std::sin(az) * std::cos(el);
            const double dz = std::sin(el);
            const double dist = cloud * (0.28 + 0.58 * hashUnit(sBase + 3u));
            const double rad = std::max(cloud * (0.22 + 0.22 * hashUnit(sBase + 4u)), 0.42);
            const double jetSpd = jetScale * (0.85 + 1.25 * hashUnit(sBase + 5u));
            FlowSolver::Sphere s;
            s.radius = rad;
            s.at[0] = at[0] + path[0] * std::max(age, 0.0) + dx * dist;
            s.at[1] = at[1] + path[1] * std::max(age, 0.0) + dy * dist;
            s.at[2] = at[2] + path[2] * std::max(age, 0.0) + dz * dist * 0.80;
            s.velocity[0] = kSpillCarry * path[0] + dx * jetSpd;
            s.velocity[1] = kSpillCarry * path[1] + dy * jetSpd;
            s.velocity[2] = kSpillCarry * path[2] + (dz * 0.85 + 0.42) * jetSpd;
            s.velocityRate = kRate;
            s.fuel = baseFuel * (0.50 + 0.65 * hashUnit(sBase + 6u));
            s.fuelRate = kRate;
            s.temperature = 0.82 + 0.18 * hashUnit(sBase + 7u);
            s.temperatureRate = kRate;
            s.smoke = baseSmoke * (1.05 + 1.15 * hashUnit(sBase + 8u));
            s.smokeRate = kRate;
            s.luid = (luid + 2u + static_cast<std::uint64_t>(lobe)) * 64u;
            out.push_back(s);
        }
        // 3) 6 jagged soot-rich shear tongues interleaved tightly between flame jets (no oversized smooth outer balls!)
        for (int sb = 0; sb < 6; ++sb) {
            const std::uint64_t sBase = luid * 1543u + static_cast<std::uint64_t>(sb) * 71u;
            const double az = (2.0 * kPi * sb / 6.0) + 0.30 + (hashUnit(sBase + 1u) - 0.5) * 0.60;
            const double el = -0.05 + 0.95 * hashUnit(sBase + 2u);
            const double dx = std::cos(az) * std::cos(el);
            const double dy = std::sin(az) * std::cos(el);
            const double dz = std::sin(el);
            const double dist = cloud * (0.36 + 0.52 * hashUnit(sBase + 3u));
            const double rad = std::max(cloud * (0.24 + 0.18 * hashUnit(sBase + 4u)), 0.45);
            const double spdOut = jetScale * (0.75 + 0.95 * hashUnit(sBase + 5u));
            FlowSolver::Sphere s;
            s.radius = rad;
            s.at[0] = at[0] + path[0] * std::max(age, 0.0) + dx * dist;
            s.at[1] = at[1] + path[1] * std::max(age, 0.0) + dy * dist;
            s.at[2] = at[2] + path[2] * std::max(age, 0.0) + dz * dist * 0.80;
            // Strong swirling shear curls dark soot into the blazing flame pockets!
            s.velocity[0] = kSpillCarry * path[0] + (dx - 0.45 * dy) * spdOut;
            s.velocity[1] = kSpillCarry * path[1] + (dy + 0.45 * dx) * spdOut;
            s.velocity[2] = kSpillCarry * path[2] + (dz + 0.35) * spdOut;
            s.velocityRate = kRate;
            s.fuel = baseFuel * (0.22 + 0.25 * hashUnit(sBase + 8u));
            s.fuelRate = kRate;
            s.temperature = 0.28 + 0.35 * hashUnit(sBase + 6u);
            s.temperatureRate = kRate;
            s.smoke = baseSmoke * (2.4 + 1.5 * hashUnit(sBase + 7u));
            s.smokeRate = kRate;
            s.luid = (luid + 10u + static_cast<std::uint64_t>(sb)) * 64u;
            out.push_back(s);
        }
        (void)speed;
    }
    if (age < grow) {
        // Distribute total CCPS product expansion across 5 smaller asymmetric billowing pockets.
        // Multi-lobe turbulent vorticity increases entrainment on large spills, so the mass-fit exponent
        // softens from 0.20 (single sphere) to 0.06 with a 1.12 scale factor (verified across 3..1000 kg CCPS).
        const double totalExpansionRate = 1.12 * kSpillVolume * std::pow(100.0 / fuelKg, 0.06) * sphereVolume(fireball) / grow;
        static constexpr double kWeights[5] = {0.28, 0.22, 0.19, 0.17, 0.14};
        for (int p = 0; p < 5; ++p) {
            const std::uint64_t sBase = luid * 2089u + static_cast<std::uint64_t>(p) * 37u;
            const double az = (2.0 * kPi * p / 5.0) + (hashUnit(sBase + 1u) - 0.5) * 0.85;
            const double el = (p == 0) ? 0.65 : (-0.05 + 0.85 * hashUnit(sBase + 2u));
            const double off = (p == 0) ? (0.18 * cloud) : (cloud * (0.34 + 0.44 * hashUnit(sBase + 3u)));
            const double rad = std::max(cloud * (0.34 + 0.18 * hashUnit(sBase + 4u)), 0.50);
            FlowSolver::Sphere g;
            g.radius = rad;
            g.at[0] = at[0] + path[0] * 0.5 * kSpillReleaseS + std::cos(az) * std::cos(el) * off;
            g.at[1] = at[1] + path[1] * 0.5 * kSpillReleaseS + std::sin(az) * std::cos(el) * off;
            g.at[2] = at[2] + path[2] * 0.5 * kSpillReleaseS + std::sin(el) * off * 0.78;
            g.divergence = (totalExpansionRate * kWeights[p]) / sphereVolume(rad);
            g.divergenceRate = kRate;
            const double kick = jetScale * 0.48;
            g.velocity[0] = (hashUnit(sBase + 5u) - 0.5) * kick;
            g.velocity[1] = (hashUnit(sBase + 6u) - 0.5) * kick;
            g.velocity[2] = (0.30 + 0.55 * hashUnit(sBase + 7u)) * kick;
            g.velocityRate = 14.0;
            g.luid = (luid + 17u + static_cast<std::uint64_t>(p)) * 64u;
            out.push_back(g);
        }
    }
    return true;
}

double wakeCirculation(double massKg, double spanM, double speedMs, double densityKgM3) {
    const double b0 = kPi / 4.0 * std::max(spanM, 1.0);
    return std::max(massKg, 0.0) * 9.80665 / (std::max(densityKgM3, 0.05) * std::max(speedMs, 10.0) * b0);
}

void wake(double massKg, double spanM, const double at[3], const double velocity[3], const double right[3], const double up[3],
          double pressurePa, double airK, double dt, std::uint64_t luid, std::vector<FlowSolver::Sphere>& out) {
    const double speed = std::sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]);
    if (!(massKg > 0.0) || !(spanM > 0.0) || speed < 30.0) return;
    const double rho = pressurePa / (287.05 * std::max(airK, 150.0));
    const double gamma = wakeCirculation(massKg, spanM, speed, rho);
    const double b0 = kPi / 4.0 * spanM;
    // the pair's flow across the wake (Biot-Savart of two Lamb-Oseen vortices, its core some 5 % of the span, two cells
    // at least), given at a grid of points across it - kWakeGrid a side over 1.5 times the spacing - each a sphere a cell
    // of it round
    const double core = std::max(kWakeCore * spanM, 1.0);
    const double extent = 1.5 * b0, cell = extent / kWakeGrid;
    const double moved[3] = {velocity[0] * dt, velocity[1] * dt, velocity[2] * dt};
    std::uint64_t k = 0;
    for (int iy = 0; iy < kWakeGrid; ++iy)
        for (int iz = 0; iz < kWakeGrid; ++iz) {
            const double y = -0.5 * extent + (iy + 0.5) * cell, z = -0.5 * extent + (iz + 0.5) * cell;
            double vRight = 0.0, vUp = 0.0;
            for (int side = -1; side <= 1; side += 2) {
                // a right vortex (side +1, at +b0/2) takes the air down inboard of it, up outboard
                const double dy = y - side * 0.5 * b0, dz = z, r2 = dy * dy + dz * dz;
                const double f = side * gamma / (2.0 * kPi * std::max(r2, 1e-6)) * (1.0 - std::exp(-r2 / (core * core)));
                vUp += f * dy, vRight += -f * dz;
            }
            FlowSolver::Sphere s;
            s.radius = 0.6 * cell;
            for (int a = 0; a < 3; ++a) {
                s.at[a] = at[a] + right[a] * y + up[a] * z;
                s.velocity[a] = right[a] * vRight + up[a] * vUp;
            }
            s.velocityRate = kRate;
            along(s, moved, luid * 64u + k++, out);
        }
}

void leak(double rateKgS, const double at[3], const double velocity[3], double pressurePa, double dt, std::uint64_t luid,
          std::vector<FlowSolver::Sphere>& out) {
    if (!(rateKgS > 0.0)) return;
    const double speed = std::sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]);
    // its fuel burning as long as the jet flame is long, at the hole's speed through the air (measured: the luminous
    // length kLeakTubeM, the swept tube's own, then 0.04 s of flight plus 0.95 s per unit of fuel)
    const double burn = std::max(jetFlameLength(rateKgS) - kLeakTubeM, 0.0) / std::max(speed, 10.0);
    const double products = kProductsM3PerKg * std::pow(thinner(pressurePa), 3.0) * rateKgS; // m^3/s
    FlowSolver::Sphere s;
    s.radius = kLeakRadiusM;
    for (int a = 0; a < 3; ++a) s.at[a] = at[a];
    s.fuel = std::max(0.03, (burn - 0.04) / 0.95), s.fuelRate = kRate;
    s.temperature = 1.0, s.temperatureRate = kRate;
    s.smoke = soot(kSootYield * rateKgS, products), s.smokeRate = kRate;
    // laid along the hole's path since the last call, its products' volume spread through what that covers, each sphere
    // given the near wake's turbulence (below)
    const double moved[3] = {velocity[0] * dt, velocity[1] * dt, velocity[2] * dt};
    const std::size_t first = out.size();
    const double covered = along(s, moved, luid, out);
    for (std::size_t k = first; k < out.size(); ++k) {
        out[k].divergence = products / covered, out[k].divergenceRate = kRate;
        // the turbulence close behind an aircraft (synthetic inflow: random eddies the sphere's size, kWakeTurbulence of
        // its airspeed rms - an estimate of a near wake's intensity), different each call
        turbulence(out[k], kWakeTurbulence * speed, luid * 7919u + static_cast<std::uint64_t>(out[k].at[0] * 4.0) * 104729u +
                                                        static_cast<std::uint64_t>(out[k].at[1] * 4.0) * 1299709u + k);
    }
}

double poolRadius(double spilledKg) {
    // Hydrocarbon ground pool slick (~3 cm equilibrium thickness, density ~800 kg/m^3 -> ~24 kg/m^2).
    if (!(spilledKg > 0.0)) return 0.0;
    const double area = spilledKg / (800.0 * 0.03);
    return std::clamp(std::sqrt(area / kPi), 2.0, 14.0);
}

void poolFire(double spilledKg, double rateKgS, const double at[3], double pressurePa, double age, std::uint64_t luid,
              std::vector<FlowSolver::Sphere>& out, const double velAir[3], double dt) {
    if (!(spilledKg > 0.0) || !(rateKgS > 0.0)) return;
    // Pool spreads rapidly over the first ~2.5 s after impact to its spill-mass radius.
    const double targetR = poolRadius(spilledKg);
    const double spread = 1.0 - std::exp(-std::max(age, 0.0) / 1.2);
    const double R = std::max(1.5, targetR * (0.35 + 0.65 * spread));
    const double products = kProductsM3PerKg * std::pow(thinner(pressurePa), 3.0) * rateKgS;
    // Heskestad (1984) / McCaffrey (1979) buoyant JP-5 hydrocarbon pool fire plume:
    // strong vertical thermal flame updraft (9..16 m/s) lifts ragged licking flames 4..8 m high above the
    // deck collider and feeds a towering dark-black soot column leaning ~30..45 deg downwind under WOD!
    const int ringCount = R > 4.2 ? 6 : 4;
    const double patchR = std::clamp(R * 0.40, 1.05, 2.5);
    const double totalVol = static_cast<double>(ringCount + 1) * sphereVolume(patchR);
    const double smokeVal = 1.55 * soot(kSootYield * rateKgS, std::max(products, 1.0));
    const double divVal = 0.30 * products / std::max(totalVol, 1.0);
    const double buoyUpMs = std::clamp(9.0 + 1.85 * std::sqrt(R), 9.5, 16.0);
    const std::uint64_t timeTick = static_cast<std::uint64_t>(std::max(age, 0.0) * 60.0);
    const double vxAir = velAir ? velAir[0] : 0.0;
    const double vyAir = velAir ? velAir[1] : 0.0;
    const double vzAir = velAir ? velAir[2] : 0.0;
    const double airSpd = std::sqrt(vxAir * vxAir + vyAir * vyAir + vzAir * vzAir);
    // Keep luminous flame residence compact in strong Wind-Over-Deck so flames rise vertically/diagonally
    // off the burning wreck/pool rather than smearing into a flat horizontal ribbon along the flight deck.
    const double fuelCore = std::clamp(0.42 / (1.0 + 0.075 * airSpd), 0.14, 0.42);
    const double moved[3] = {vxAir * dt, vyAir * dt, vzAir * dt};
    const double moveLen = std::sqrt(moved[0] * moved[0] + moved[1] * moved[1] + moved[2] * moved[2]);
    const bool doSweep = (velAir != nullptr && dt > 0.0 && moveLen > 0.35 * patchR);

    auto hashUnit = [](std::uint64_t s) noexcept -> double {
        s = (s ^ (s >> 30)) * 0xbf58476d1ce4e5b9ull;
        s = (s ^ (s >> 27)) * 0x94d049bb133111ebull;
        s ^= (s >> 31);
        return static_cast<double>(s >> 11) / 9007199254740992.0;
    };

    for (int k = 0; k <= ringCount; ++k) {
        const std::uint64_t seedK = luid * 131u + static_cast<std::uint64_t>(k) * 7919u + (timeTick / 3u) * 37u;
        const double jR = 0.78 + 0.44 * hashUnit(seedK + 1u);
        const double jH = 0.85 + 0.65 * hashUnit(seedK + 2u);
        FlowSolver::Sphere s;
        s.radius = ((k == 0) ? (patchR * 1.10) : (patchR * 0.80)) * jR;
        const double ang = (k > 0) ? (2.0 * kPi * (k - 1) / ringCount + 0.42 * std::sin(age * 2.1 + k * 1.7)) : 0.0;
        const double rad = (k > 0) ? (R * (0.34 + 0.30 * hashUnit(seedK + 3u))) : 0.0;
        s.at[0] = at[0] + rad * std::cos(ang);
        s.at[1] = at[1] + rad * std::sin(ang);
        // Position emitter centers cleanly above the deck collider (no bottom burial into groundBox)
        // with staggered vertical tongues so flames lick naturally upward!
        s.at[2] = at[2] + ((k == 0) ? std::max(1.05 * s.radius, 1.25) : std::max(0.85 * s.radius * jH, 0.95));
        // Carry ship boundary-layer momentum (~55% of ship-air velocity) while launching strong upward thermal jet.
        s.velocity[0] = 0.55 * vxAir + ((k > 0) ? 2.2 * std::cos(ang) : 0.0);
        s.velocity[1] = 0.55 * vyAir + ((k > 0) ? 2.2 * std::sin(ang) : 0.0);
        s.velocity[2] = 0.35 * vzAir + buoyUpMs * ((k == 0) ? 1.20 : (0.85 * jH));
        s.velocityRate = kRate;
        s.fuel = (k == 0) ? fuelCore : (fuelCore * (0.65 + 0.35 * hashUnit(seedK + 4u)));
        s.fuelRate = kRate;
        s.temperature = (k == 0) ? 1.0 : (0.82 + 0.18 * hashUnit(seedK + 5u));
        s.temperatureRate = kRate;
        s.smoke = smokeVal * ((k == 0) ? 1.25 : (0.95 + 0.45 * hashUnit(seedK + 6u)));
        s.smokeRate = kRate;
        s.divergence = divVal;
        s.divergenceRate = kRate;
        turbulence(s, 3.8 + 0.45 * std::sqrt(R), luid * 131u + static_cast<std::uint64_t>(k) * 7919u + timeTick * 17u);
        const std::uint64_t patchLuid = luid * 16u + static_cast<std::uint64_t>(k);
        if (doSweep) {
            along(s, moved, patchLuid, out);
        } else {
            s.luid = patchLuid;
            out.push_back(s);
        }
    }
}

} // namespace fsim::world::flowfires
