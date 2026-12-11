#pragma once

#include "simulation/runtime/world/World.h"
#include "simulation/mission_systems/damage/MaterialContactHistoryV3.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace fsim::session {

// One response retains its actual source/recipient and captured encounter.
// No Entry pointer survives collection; a commit rechecks both ID and generation.
struct WorldDamageResponse {
    std::uint32_t recipient=0;
    std::uint64_t recipientGeneration=0,sourceGeneration=0;
    std::optional<std::uint32_t> sourceStreamSlot;
    Detonation source;
    ms::WeaponRecord correlation;
    ms::damage::Impact impact;
    sim::VehicleState encounter;
    std::array<double,3> cg{};
    double pressurePa=0,boundaryS=0;
    std::vector<ms::damage::VehicleDamage::PointImpulse> contact;
    bool materialOriginMoment=false,liquidAware=false,mechanical=false,carrierTraversal=false;
};

// Private, transient native-boundary application policy. Never published as
// a per-source Impact or installed SDK value.
struct WorldDamageApplication {
    bool captureImpact=true, publishHit=true;
    std::vector<const WorldDamageResponse*> componentDonors;
};

struct WorldDamageContinuation {
    struct Pending {
        Detonation source;
        ms::WeaponRecord correlation;
        // Historical source reference for the existing Hit.target wire field.
        // The immutable correlation ID remains authoritative after slot reuse.
        std::optional<std::uint32_t> sourceStreamSlot;
        std::uint64_t sourceGeneration=0;
        std::string diagnosticName;
        double diagnosticExplosiveKg=0;
        std::uint32_t diagnosticTopology=0;
        ms::damage::FragmentFieldV1 field;
        ms::damage::MaterialContactHistory materialContactsV3;
        ms::damage::SceneEnvironmentV1 environment;
        double sampleTimeS=0,creationBoundaryS=0,lifetimeS=1;
        double lastPublicationS=std::numeric_limits<double>::quiet_NaN();
        bool carrierTraversal=false;
    };
    std::vector<Pending> pending;
    std::vector<WorldDamageResponse> contacts;
    std::vector<ms::damage::MaterialOwnerHandoff> materialHandoffsV3;
};

} // namespace fsim::session

namespace fsim::session::damage_detail {

constexpr std::uint64_t kDamageStream = 0x444D'4147ull; // "DMAG": a stream of its own, so no other draw moves
constexpr double kLbsToKg = 0.45359237, kLbfToN = 4.4482216152605, kPsfToPa = 47.880258888889;
constexpr double kSlugFt3ToKgM3 = 515.378818;
constexpr double kG = 9.80665;

/// U.S. Standard Atmosphere 1976 / ICAO Doc 7488 troposphere + multi-layer stratosphere (0..51 km) anchored to EnvironmentState.
inline void isaAtmosphereAtAltitude(double altitudeM, const sim::EnvironmentState& env,
                                    double& outTempK, double& outPressurePa, double& outDensityKgM3) noexcept {
    constexpr double kLapseKM = 0.0065;
    constexpr double kGasR = 287.05287;
    constexpr double kTropM = 11000.0;
    constexpr double kExp = kG / (kGasR * kLapseKM);
    const double t0 = (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 180.0 && env.temperatureSeaLevelK < 340.0)
                          ? env.temperatureSeaLevelK
                          : 288.15;
    const double p0 = (std::isfinite(env.pressureSeaLevelPa) && env.pressureSeaLevelPa > 50000.0 && env.pressureSeaLevelPa < 120000.0)
                          ? env.pressureSeaLevelPa
                          : 101325.0;
    const double h = std::clamp(std::isfinite(altitudeM) ? altitudeM : 0.0, -500.0, 51000.0);
    const double tTrop = std::max(180.0, t0 - kLapseKM * kTropM);
    if (h <= kTropM) {
        outTempK = std::max(180.0, t0 - kLapseKM * h);
        outPressurePa = p0 * std::pow(outTempK / t0, kExp);
    } else {
        const double pTrop = p0 * std::pow(tTrop / t0, kExp);
        if (h <= 20000.0) {
            outTempK = tTrop;
            outPressurePa = pTrop * std::exp(-kG * (h - kTropM) / (kGasR * tTrop));
        } else {
            const double p20 = pTrop * std::exp(-kG * (20000.0 - kTropM) / (kGasR * tTrop));
            constexpr double kExp2 = -kG / (0.0010 * kGasR);
            if (h <= 32000.0) {
                outTempK = tTrop + 0.0010 * (h - 20000.0);
                outPressurePa = p20 * std::pow(outTempK / tTrop, kExp2);
            } else {
                const double t32 = tTrop + 12.0;
                const double p32 = p20 * std::pow(t32 / tTrop, kExp2);
                constexpr double kExp3 = -kG / (0.0028 * kGasR);
                if (h <= 47000.0) {
                    outTempK = t32 + 0.0028 * (h - 32000.0);
                    outPressurePa = p32 * std::pow(outTempK / t32, kExp3);
                } else {
                    const double t47 = t32 + 42.0;
                    const double p47 = p32 * std::pow(t47 / t32, kExp3);
                    outTempK = t47;
                    outPressurePa = p47 * std::exp(-kG * (h - 47000.0) / (kGasR * t47));
                }
            }
        }
    }
    outDensityKgM3 = std::max(1e-5, outPressurePa / (kGasR * outTempK));
}
constexpr double kRateReported = 0.1; ///< a fire's rate recorded again when it has moved by a tenth
constexpr double kSeparationMs = 5.0; ///< a failed section's push away from its root (an estimate: the break's spring)
/// A section a hit breaks off leaves with its own share of the hit's push, no faster than this from its aircraft (an
/// estimate: a light panel's share of a near burst would otherwise be hundreds of metres a second - it tears, it is
/// not thrown whole)
constexpr double kThrownMostMs = 60.0;

inline ms::damage::V3 v3(const double* a) { return {a[0], a[1], a[2]}; }
inline ms::damage::V3 rotate(const sim::VehicleState& s, ms::damage::V3 v) {
    const auto* r=s.rotationBodyToEcef;
    return {r[0]*v.x+r[1]*v.y+r[2]*v.z,r[3]*v.x+r[4]*v.y+r[5]*v.z,r[6]*v.x+r[7]*v.y+r[8]*v.z};
}
inline ms::damage::V3 unrotate(const sim::VehicleState& s, ms::damage::V3 v) {
    const auto* r=s.rotationBodyToEcef;
    return {r[0]*v.x+r[3]*v.y+r[6]*v.z,r[1]*v.x+r[4]*v.y+r[7]*v.z,r[2]*v.x+r[5]*v.y+r[8]*v.z};
}

// a section's place in its model's structural frame (m: x aft, y right, z up) from body axes off its origin
inline void structural(const ms::damage::Airframe& a, const ms::damage::V3& body, double out[3]) {
    out[0] = a.originDesign.x - body.x;
    out[1] = a.originDesign.y + body.y;
    out[2] = a.originDesign.z - body.z;
}

inline void synchronizeDetachedFuel(sim::FlightModel& model,const ms::damage::VehicleDamage& damage) {
    const auto& frame=damage.airframe();double total=0;ms::damage::V3 weighted;
    std::set<int> used;
    for(const auto& section:frame.sections)for(const auto& tank:section.tanks)
        if(const auto contents=damage.detachedFuelKg(tank.index);contents&&used.insert(tank.index).second) {
            total+=*contents;weighted+=tank.centre*(*contents);
        }
    model.beginMassChange();model.property("inertia/pointmass-weight-lbs").set(total/kLbsToKg);
    if(total>0) {
        double location[3];structural(frame,weighted*(1/total),location);
        constexpr double inchesPerM=39.37007874015748;
        const char* axes[]={"X","Y","Z"};
        for(std::size_t axis=0;axis<3;++axis)
            model.property(std::string("inertia/pointmass-location-")+axes[axis]+"-inches").set(location[axis]*inchesPerM);
    }
    model.endMassChange(nullptr,nullptr);
}


struct AirframeScale {
    double lengthM = 15.0;
    double spanM = 10.0;
    double heightM = 4.5;
    double sizeScale = 1.0;
    double massScale = 1.0;
    double wreckHalfM[3] = {5.4, 1.35, 1.48};
    double minBellyCgM = 1.55;
    double hitRadiusM = 5.5;
    double sectionOffsets[5][3] = {};
    double sectionHalfExtents[5][3] = {};
    bool hasSectionOffsets = false;
    bool hasSectionHalfExtents = false;
    std::uint8_t availableSectionsMask = 0x1Fu;
};


inline AirframeScale computeAirframeScale(const ms::damage::Airframe* frame, sim::FlightModel& model, double massKg) {
    AirframeScale out;
    const double safeMass = (std::isfinite(massKg) && massKg > 0.005) ? massKg : 8000.0;
    out.massScale = std::clamp(std::cbrt(safeMass / 10000.0), 0.015, 3.5);

    double cgBody[3] = {0.0, 0.0, 0.0};
    model.cgFromOriginBodyM(cgBody);

    if (frame && !frame->panels.empty()) {
        static constexpr const char* kNames[5] = {"nose", "centre", "left wing", "right wing", "tail"};
        int slotOfSection[32];
        std::fill(std::begin(slotOfSection), std::end(slotOfSection), -1);
        out.availableSectionsMask = 0;
        for (int si = 0; si < 5; ++si) {
            const int idx = frame->section(kNames[si]);
            if (idx >= 0 && static_cast<std::size_t>(idx) < frame->sections.size()) {
                out.availableSectionsMask |= static_cast<std::uint8_t>(1u << si);
                if (idx < 32) slotOfSection[idx] = si;
                const auto& sec = frame->sections[static_cast<std::size_t>(idx)];
                out.sectionOffsets[si][0] = sec.cg.x - cgBody[0];
                out.sectionOffsets[si][1] = sec.cg.y - cgBody[1];
                out.sectionOffsets[si][2] = sec.cg.z - cgBody[2];
                out.hasSectionOffsets = true;
            }
        }
        constexpr double kInf = 1e30;
        ms::damage::V3 allMin{kInf, kInf, kInf}, allMax{-kInf, -kInf, -kInf};
        ms::damage::V3 secMin[5], secMax[5];
        bool secHas[5] = {};
        for (int i = 0; i < 5; ++i) {
            secMin[i] = {kInf, kInf, kInf};
            secMax[i] = {-kInf, -kInf, -kInf};
        }
        const auto includePt = [&](const ms::damage::V3& p, int slot) {
            allMin.x = std::min(allMin.x, p.x); allMax.x = std::max(allMax.x, p.x);
            allMin.y = std::min(allMin.y, p.y); allMax.y = std::max(allMax.y, p.y);
            allMin.z = std::min(allMin.z, p.z); allMax.z = std::max(allMax.z, p.z);
            if (slot >= 0 && slot < 5) {
                secHas[slot] = true;
                secMin[slot].x = std::min(secMin[slot].x, p.x); secMax[slot].x = std::max(secMax[slot].x, p.x);
                secMin[slot].y = std::min(secMin[slot].y, p.y); secMax[slot].y = std::max(secMax[slot].y, p.y);
                secMin[slot].z = std::min(secMin[slot].z, p.z); secMax[slot].z = std::max(secMax[slot].z, p.z);
            }
        };
        for (const auto& p : frame->panels) {
            const int slot = (p.section >= 0 && p.section < 32) ? slotOfSection[p.section] : -1;
            if (p.surface) {
                for (const auto& c : p.corners) includePt(c, slot);
            } else {
                includePt(p.centre - p.half, slot);
                includePt(p.centre + p.half, slot);
            }
        }
        if (allMax.x > allMin.x) {
            out.lengthM = std::max(allMax.x - allMin.x, 0.1);
            out.spanM = std::max(allMax.y - allMin.y, 0.1);
            out.heightM = std::max(allMax.z - allMin.z, 0.08);
            const double charLen = std::cbrt(out.lengthM * out.spanM * out.heightM);
            out.sizeScale = std::clamp(charLen / 8.8, 0.04, 3.8);
            for (int si = 0; si < 5; ++si) {
                if (!secHas[si]) continue;
                out.sectionHalfExtents[si][0] = std::clamp(0.5 * (secMax[si].x - secMin[si].x), 0.04, 28.0);
                out.sectionHalfExtents[si][1] = std::clamp(0.5 * (secMax[si].y - secMin[si].y), 0.04, 28.0);
                out.sectionHalfExtents[si][2] = std::clamp(0.5 * (secMax[si].z - secMin[si].z), 0.03, 10.0);
                out.hasSectionHalfExtents = true;
            }
            out.wreckHalfM[0] = std::clamp(0.36 * out.lengthM, 0.04, 24.0);
            out.wreckHalfM[1] = secHas[1]
                                    ? std::clamp(0.5 * (secMax[1].y - secMin[1].y), 0.04, 6.0)
                                    : std::clamp(0.14 * out.spanM, 0.04, 5.0);
            // Body +Z points DOWN: allMax.z - cgBody[2] is the exact physical ventral belly depth below CG
            // (includes ventral intakes/chin scoops/fuselage belly without being inflated by tall vertical tails!).
            const double ventralDepth = allMax.z - cgBody[2];
            const double centreHalfZ = secHas[1] ? (0.5 * (secMax[1].z - secMin[1].z)) : (0.30 * out.heightM);
            const double bellyDepth = std::max({ventralDepth, centreHalfZ, 0.25 * out.heightM * (out.heightM < 6.0 ? 1.0 : 0.0)});
            out.wreckHalfM[2] = std::clamp(bellyDepth, 0.03, 4.5);
            out.minBellyCgM = std::clamp(out.wreckHalfM[2] + std::clamp(0.08 * out.wreckHalfM[2], 0.02, 0.25), 0.04, 5.0);
            out.hitRadiusM = std::clamp(0.5 * std::hypot(out.lengthM, out.spanM), 0.15, 38.0);
        }
        return out;
    }

    // Unsectioned rotorcraft / multirotor: derive exact dimensions from JSBSim wingspan/rotor diameter and mass.
    out.availableSectionsMask = 0;
    const auto bwProp = model.property("metrics/bw-ft");
    const double bwFt = bwProp.valid() ? bwProp.get() : 0.0;
    const double bwM = (std::isfinite(bwFt) && bwFt > 0.05)
                           ? (bwFt * 0.3048)
                           : std::clamp(std::cbrt(safeMass / 8.0), 0.08, 20.0);
    if (safeMass < 50.0) {
        out.lengthM = bwM;
        out.spanM = bwM;
        out.heightM = std::max(0.28 * bwM, 0.035);
        out.sizeScale = std::clamp(bwM / 8.8, 0.04, 0.65);
        out.wreckHalfM[0] = std::clamp(0.50 * bwM, 0.04, 1.2);
        out.wreckHalfM[1] = std::clamp(0.50 * bwM, 0.04, 1.2);
        out.wreckHalfM[2] = std::clamp(0.50 * out.heightM, 0.03, 0.45);
        out.minBellyCgM = std::clamp(out.wreckHalfM[2] + 0.02, 0.04, 0.55);
        out.hitRadiusM = std::clamp(0.75 * bwM, 0.15, 2.0);
    } else {
        out.lengthM = 0.92 * bwM;
        out.spanM = bwM;
        out.heightM = 0.25 * bwM;
        const double charLen = std::cbrt(out.lengthM * out.spanM * out.heightM);
        out.sizeScale = std::clamp(charLen / 8.8, 0.45, 2.8);
        out.wreckHalfM[0] = std::clamp(0.35 * out.lengthM, 1.2, 12.0);
        out.wreckHalfM[1] = std::clamp(0.085 * bwM, 0.7, 3.5);
        out.wreckHalfM[2] = std::clamp(0.10 * bwM, 0.7, 3.5);
        out.minBellyCgM = std::clamp(out.wreckHalfM[2] + 0.10, 0.8, 3.8);
        out.hitRadiusM = std::clamp(0.45 * bwM, 2.5, 16.0);
    }
    return out;
}

} // namespace fsim::session::damage_detail
