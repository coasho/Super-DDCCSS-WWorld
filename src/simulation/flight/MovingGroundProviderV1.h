#pragma once

// Secondary internal interface for 6-DOF moving ground surfaces (such as
// dynamic sea-surface aircraft carriers with pitching/rolling/curved flight
// decks). Inherited alongside fsim::sim::GroundProvider without modifying the
// frozen public GroundProvider ABI in include/fsim/GroundProvider.h.

namespace fsim::sim {

/// Instantaneous 6-DOF moving ground contact sample at a geodetic query point.
struct MovingGroundSampleV1 {
    bool active = false;                            ///< true when a moving surface exists under the query point
    double heightAboveEllipsoidM = 0.0;             ///< exact surface geodetic elevation above WGS-84 ellipsoid (m)
    double normalEcef[3] = {0.0, 0.0, 1.0};         ///< outward/upward unit surface normal in ECEF
    double velocityEcefMs[3] = {0.0, 0.0, 0.0};     ///< surface contact-point linear velocity in ECEF (m/s)
    double angularVelEcefRadS[3] = {0.0, 0.0, 0.0}; ///< surface rigid-body angular velocity in ECEF (rad/s)
    double velocityNedMs[3] = {0.0, 0.0, 0.0};      ///< surface contact-point linear velocity in NED (m/s)
};

/// Optional secondary interface queried once via dynamic_cast by
/// ProviderGroundCallback in JsbsimModel.cpp.
class MovingGroundProviderV1 {
public:
    virtual ~MovingGroundProviderV1() = default;

    /// Sample an active moving ground surface (e.g. 6-DOF aircraft carrier deck
    /// including any curved ski-jump ramp) at geodetic (latitudeRad, longitudeRad, altMslM).
    /// Returns true and sets out.active=true when the query is over an active moving surface.
    virtual bool sampleMovingGroundV1(double latitudeRad, double longitudeRad, double altMslM,
                                      MovingGroundSampleV1& out) const noexcept = 0;
};

} // namespace fsim::sim
