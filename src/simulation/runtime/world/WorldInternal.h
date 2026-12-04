#pragma once

#include "simulation/mission_systems/rf/Path.h"
#include "simulation/mission_systems/weapon/TrackKinematics.h"
#include "simulation/runtime/world/World.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <optional>
#include <string>

namespace fsim::session::detail {

inline void copyName(char* dst, std::size_t capacity, const std::string& src) {
    std::memset(dst, 0, capacity);
    std::memcpy(dst, src.data(), std::min(src.size(), capacity - 1));
}

/// A radar track's estimate as a vehicle's state: where it is, how it moves, its heading and climb from its velocity.
inline std::optional<sim::VehicleState> estimateOf(const ms::AmtiTrack& t) {
    sim::VehicleState s;
    s.simTime = t.timeS;
    s.positionEcef[0] = t.stateEcef[0], s.positionEcef[1] = t.stateEcef[2], s.positionEcef[2] = t.stateEcef[4];
    s.latitudeRad = t.latitudeRad, s.longitudeRad = t.longitudeRad, s.altitudeMslM = t.heightM;
    for (int i = 0; i < 3; ++i) s.velocityNedMs[i] = t.velocityNedMs[i];
    const double ground = std::hypot(t.velocityNedMs[0], t.velocityNedMs[1]);
    s.eulerRad[2] = std::atan2(t.velocityNedMs[1], t.velocityNedMs[0]);
    s.eulerRad[1] = std::atan2(-t.velocityNedMs[2], ground);
    s.airspeedTrueMs = std::hypot(ground, t.velocityNedMs[2]);
    if (!ms::weapon::completeTrackKinematics(s)) return std::nullopt;
    return s;
}

/// A network track's estimate now: its source's last report carried forward by its velocity (flat earth over the
/// report's age - seconds).
inline std::optional<sim::VehicleState> estimateOf(const comm::LinkTrack& l, double now) {
    const comm::EntityReport& r = l.report;
    constexpr double kEarthM = 6371000.0;
    const double age = std::max(0.0, now - r.timeS);
    sim::VehicleState s;
    s.simTime = now;
    s.latitudeRad = r.latitudeRad + r.velocityNedMs[0] * age / kEarthM;
    s.longitudeRad = r.longitudeRad + r.velocityNedMs[1] * age / (kEarthM * std::max(1e-6, std::cos(r.latitudeRad)));
    s.altitudeMslM = r.heightM - r.velocityNedMs[2] * age;
    ms::rf::geodeticToEcef(s.latitudeRad, s.longitudeRad, s.altitudeMslM, s.positionEcef);
    for (int i = 0; i < 3; ++i) s.velocityNedMs[i] = r.velocityNedMs[i];
    const double ground = std::hypot(r.velocityNedMs[0], r.velocityNedMs[1]);
    s.eulerRad[2] = std::atan2(r.velocityNedMs[1], r.velocityNedMs[0]);
    s.eulerRad[1] = std::atan2(-r.velocityNedMs[2], ground);
    s.airspeedTrueMs = std::hypot(ground, r.velocityNedMs[2]);
    if (!ms::weapon::completeTrackKinematics(s)) return std::nullopt;
    return s;
}

} // namespace fsim::session::detail
