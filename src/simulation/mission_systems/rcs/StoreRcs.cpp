#include "simulation/mission_systems/rcs/StoreRcs.h"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace fsim::ms::rcs {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kC = 299792458.0;
} // namespace

double externalStoreSigmaM2(const StoreCard& card,
                            const double directionBody[3],
                            double frequencyHz) noexcept {
    const double lengthM = std::max(card.value("length_m", 2.5), 0.25);
    const double diamM = std::max(card.value("diameter_m", 0.25), 0.05);
    const double radiusM = 0.5 * diamM;
    const double lambdaM = kC / std::max(frequencyHz, 100e6);

    const double dx = directionBody[0];
    const double dy = directionBody[1];
    const double dz = directionBody[2];
    const double norm = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!(norm > 1e-12)) return 0.0;

    // Angle theta from the store's longitudinal x-axis (0 = nose-on, pi/2 = broadside).
    const double cosTheta = std::clamp(std::fabs(dx) / norm, 0.0, 1.0);
    const double sinTheta = std::sqrt(std::max(0.0, 1.0 - cosTheta * cosTheta));

    // Electromagnetic electrical size parameters k*a and 2*L/lambda (Knott Ch. 5 & 8; Ruck Vol. 1 Ch. 4; Balanis):
    // High-frequency Physical Optics (PO) and cavity/corner geometric optics apply for k*a >> 1 and L >= lambda/2;
    // below k*a < 1 (VHF/UHF), nose cavities and pylon/fin dihedrals roll off in the Rayleigh (k*a)^4 regime,
    // TE cylinder backscatter drops as (9/4)*(k*a)^3 while TM axial current persists down to half-wave resonance
    // (L ~ lambda/2) before dropping as (2*L/lambda)^4 for electrically short stores.
    const double ka = (2.0 * kPi * radiusM) / lambdaM;
    const double ka2 = ka * ka;
    const double ka3 = ka2 * ka;
    const double ka4 = ka2 * ka2;
    const double twoLOverLambda = (2.0 * lengthM) / lambdaM;
    const double lenRatio4 = std::pow(twoLOverLambda, 4.0);
    const double rayleighLength = lenRatio4 / (1.0 + lenRatio4);                 // -> (2L/lambda)^4 for L << lambda/2, -> 1 for L >> lambda/2
    const double teCylinderFactor = (2.25 * ka3) / (1.0 + 2.25 * ka3);          // Balanis/Ruck TE echo width vs PO: (9/4)(ka)^3
    const double cylPolAvgFactor = 0.5 * (1.0 + teCylinderFactor) * rayleighLength;
    const double rayleighNose = (9.0 * ka4) / (1.0 + 9.0 * ka4);                // Exact PEC sphere/cap Rayleigh asymptote 9*(ka)^4
    const double rayleighCorner = (16.0 * ka4) / (1.0 + 16.0 * ka4);            // Corner dihedral transverse scale d ~ 2a -> (2ka)^4

    // 1. Finite circular cylinder broadside physical-optics return (Knott, Radar Cross Section, Ch. 5):
    //    Broadside specular peak sigma_cyl = 2*pi*a*L^2 / lambda, averaged over a 3-degree aspect bin
    //    (~sinc^2 envelope with characteristic width lambda / (2*L)) and bridged smoothly into the
    //    low-frequency VHF/UHF Rayleigh & thin-cylinder polarization-averaged regime.
    const double rawBroadside = (2.0 * kPi * radiusM * lengthM * lengthM) / lambdaM;
    const double binAveragingFactor = std::min(1.0, lambdaM / (0.105 * lengthM)); // ~3 deg bin averaging
    const double broadsideM2 = rawBroadside * binAveragingFactor * cylPolAvgFactor;
    const double broadsideWeight = std::pow(sinTheta, 4.0);

    // 2. Nose/tail ogive & seeker-cavity / pylon-wing dihedral return (Ruck et al.):
    //    External stores mounted on pylons/rails form right-angle metal dihedrals with the
    //    pylon/wing surface plus non-LO seeker domes / intake scoops (RAM turbines on pods).
    const double crossAreaM2 = kPi * radiusM * radiusM;
    const std::string_view cls = card.storeClass;
    double noseFactor = 0.45; // baseline non-LO nose/pylon scatter
    double finFactor = 0.15;
    if (cls == "tank") {
        noseFactor = 0.85; // large blunt nose + pylon dihedral
        finFactor = 0.25;
    } else if (cls == "pod") {
        noseFactor = 1.15; // optics window / RAM-air turbine cavity + box pylon
        finFactor = 0.30;
    } else if (cls == "bomb") {
        noseFactor = 0.65; // bluff nose fuze + conical tail fins
        finFactor = 0.25;
    } else if (cls == "aam") {
        noseFactor = 0.55; // radome/seeker bulkhead cavity + 4 cruciform fins
        finFactor = 0.20;
    }

    const double noseM2 = noseFactor * crossAreaM2 * (0.35 + 0.65 * cosTheta * cosTheta) * rayleighNose;
    // Pylon/fin corner reflector contribution peaking at oblique aspects (~30-60 deg)
    const double obliqueWeight = 4.0 * sinTheta * sinTheta * cosTheta * cosTheta;
    const double pylonCornerM2 = finFactor * (lengthM * diamM) * (0.25 + 0.75 * obliqueWeight) * rayleighCorner;

    const double sigma = broadsideM2 * broadsideWeight + noseM2 + pylonCornerM2;
    return std::clamp(sigma, 1e-4, 25.0);
}

} // namespace fsim::ms::rcs
