#pragma once

// Continuous swept aircraft-to-aircraft mid-air physical collision solver (Req #3):
//   - Continuous swept bounding-sphere broadphase over [t, t + dt] eliminates high-speed
//     tunneling (700+ m/s head-on passes).
//   - Authored Airframe section & panel OBB narrowphase (15-axis SAT with bounding-ellipsoid
//     fallback for unsectioned aircraft).
//   - 3-D rigid-body collision impulse solver conserving total linear and angular momentum
//     using full 3x3 inertia tensors, routing localized contact momentum and dissipated energy
//     into WorldDamage, DebrisField, CombatVfx, EngagementEvent, and Referee telemetry.

#include <cstdint>
#include <string>

namespace fsim::session {

struct MidairCollisionRecord {
    std::uint64_t serial = 0;
    double simTimeS = 0.0;
    double toiFraction = 0.0; ///< Normalized time-of-impact fraction within the world step [0, 1]
    std::uint32_t vehicleA = 0;
    std::uint32_t vehicleB = 0;
    double contactPointEcef[3] = {};
    double contactNormalEcef[3] = {}; ///< Unit contact normal pointing from B toward A
    double closingSpeedMs = 0.0;      ///< Normal closing speed at the contact point (m/s)
    double relativeSpeedMs = 0.0;     ///< Full 3-D relative speed at the contact point (m/s)
    double impulseA[3] = {};          ///< Rigid-body linear impulse applied to vehicle A (N*s, ECEF)
    double impulseB[3] = {};          ///< Rigid-body linear impulse applied to vehicle B (N*s, ECEF)
    double dissipatedEnergyJ = 0.0;   ///< Exact 6-DOF kinetic energy dissipated (J)
    std::string sectionA;             ///< Struck Airframe section name on vehicle A (or "hull")
    std::string sectionB;             ///< Struck Airframe section name on vehicle B (or "hull")
    bool sectionShearedA = false;     ///< True if the struck cantilevered section sheared off A
    bool sectionShearedB = false;     ///< True if the struck cantilevered section sheared off B
    bool catastrophicA = false;       ///< True if A suffered catastrophic structural breakup
    bool catastrophicB = false;       ///< True if B suffered catastrophic structural breakup
    bool fuelIgnitedA = false;        ///< True if collision ignited fuel on A
    bool fuelIgnitedB = false;        ///< True if collision ignited fuel on B
};

} // namespace fsim::session
