#pragma once

// Dynamic 6-DOF sea-surface aircraft carrier contracts and geometry (fsim.ship):
// Nimitz/Ford-class angled flight deck, 4 catapult tracks (94.5 m stroke),
// 4 Mk 7 Mod 3 arresting wires, 3.5 deg IFLOLS optical glideslope datum,
// deterministic sea-state 0..6 6-DOF motion, Wind-Over-Deck (WOD), stern ramp
// burble airwake, and moving-deck contact queries in NED and WGS-84 ECEF.
//
// Additive public contract header; preserves all existing ABIs and layouts.

#include "fsim/Export.h"
#include "fsim/GroundProvider.h"
#include "fsim/VehicleState.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace fsim::effects {

using CarrierId = std::uint32_t;
inline constexpr CarrierId kNoCarrier = 0;

/// Nimitz / Gerald R. Ford-class angled-deck geometry (all coordinates in ship body
/// frame: +x forward toward bow, +y starboard/right, +z down from calm waterline CG).
struct CarrierGeometry {
    static constexpr std::size_t kCatapultCount = 4;
    static constexpr std::size_t kWireCount = 4;

    double lengthM = 332.8;             ///< overall flight deck length (stern -166.4 m .. bow +166.4 m)
    double flightDeckWidthM = 76.8;     ///< maximum beam across angled sponsons
    double hullWaterlineWidthM = 40.8;  ///< waterline beam
    double deckHeightMslM = 20.1;       ///< calm-water flight deck height above MSL (z_ship = -deckHeightMslM)
    double angledDeckDeg = -9.15;       ///< angled landing strip heading offset (port of ship bow)
    double angledDeckLengthM = 238.0;   ///< angled landing strip length from stern ramp to angled bow
    double angledDeckWidthM = 26.5;     ///< angled landing strip width between foul lines
    double rampStartXM = -166.4;        ///< stern ramp longitudinal station (ship +x)
    double rampStartYM = 1.5;           ///< angled centerline lateral coordinate at stern ramp (ship +y)
    double wireCenterFromRampM = 55.0;  ///< midpoint of the 4 Mk 7 Mod 3 wires forward of ramp
    double wireSpacingM = 12.2;         ///< spacing between adjacent arresting wires (40 ft)
    double wireHalfSpanM = 15.0;        ///< half-span between port/starboard deck-edge sheave fairleads
    double wireHeightAboveDeckM = 0.12; ///< pendant bow height above nonskid deck
    double catapultStrokeM = 94.5;      ///< EMALS / C-13-2 catapult stroke length (310 ft)
    double glideslopeDeg = 3.5;         ///< IFLOLS optical glideslope angle
    double targetWireIndex = 2.0;       ///< 0-based target wire (#3 wire -> index 2, 61.1 m forward of ramp)
    double deckFrictionDry = 0.85;      ///< nonskid flight deck static friction coefficient
    double deckFrictionWet = 0.55;      ///< wet nonskid flight deck friction coefficient

    /// Angled deck heading offset in radians (-9.15 deg = -0.159698 rad).
    double angledDeckRad() const noexcept { return angledDeckDeg * (3.14159265358979323846 / 180.0); }

    /// Distance along angled landing strip from stern ramp to wire `i` (0..3 -> Wire #1..#4).
    double wireStationAlongM(std::size_t wireIdx) const noexcept {
        const double offset = (static_cast<double>(wireIdx) - 1.5) * wireSpacingM;
        return wireCenterFromRampM + offset;
    }

    /// Convert angled-deck coordinates (alongM from stern ramp, crossM +starboard of angled CL)
    /// into ship-body (x forward, y starboard) metres.
    void angledToShipXY(double alongM, double crossM, double& shipX, double& shipY) const noexcept {
        const double a = angledDeckRad();
        const double ca = std::cos(a), sa = std::sin(a);
        shipX = rampStartXM + alongM * ca - crossM * sa;
        shipY = rampStartYM + alongM * sa + crossM * ca;
    }

    /// Convert ship-body (x forward, y starboard) into angled-deck (alongM from ramp, crossM +starboard).
    void shipToAngled(double shipX, double shipY, double& alongM, double& crossM) const noexcept {
        const double a = angledDeckRad();
        const double ca = std::cos(a), sa = std::sin(a);
        const double dx = shipX - rampStartXM;
        const double dy = shipY - rampStartYM;
        alongM = dx * ca + dy * sa;
        crossM = -dx * sa + dy * ca;
    }

    /// Point on the flight deck in ship-body frame for a catapult track (catIdx 0..3 -> Cat #1..#4).
    struct CatapultTrackLocal {
        double startX = 0.0, startY = 0.0;
        double endX = 0.0, endY = 0.0;
        double headingOffsetRad = 0.0; ///< relative to ship heading
        double strokeM = 94.5;
    };

    CatapultTrackLocal catapultTrack(std::size_t catIdx) const noexcept {
        constexpr double kDeg = 3.14159265358979323846 / 180.0;
        CatapultTrackLocal c{};
        c.strokeM = catapultStrokeM;
        switch (catIdx % kCatapultCount) {
        case 0: // Cat 1: Bow Starboard
            c.startX = 62.0; c.startY = 9.5; c.headingOffsetRad = 0.0 * kDeg; break;
        case 1: // Cat 2: Bow Port
            c.startX = 58.0; c.startY = -6.5; c.headingOffsetRad = -1.5 * kDeg; break;
        case 2: // Cat 3: Waist Starboard
            c.startX = -48.0; c.startY = -13.5; c.headingOffsetRad = -5.5 * kDeg; break;
        default: // Cat 4: Waist Port
            c.startX = -62.0; c.startY = -22.5; c.headingOffsetRad = -8.5 * kDeg; break;
        }
        c.endX = c.startX + c.strokeM * std::cos(c.headingOffsetRad);
        c.endY = c.startY + c.strokeM * std::sin(c.headingOffsetRad);
        return c;
    }

    /// Port and starboard sheave anchor endpoints of arresting wire `wireIdx` (0..3) in ship-body frame.
    struct WireEndpointsLocal {
        double alongM = 0.0;
        double portX = 0.0, portY = 0.0, portZ = 0.0;
        double stbdX = 0.0, stbdY = 0.0, stbdZ = 0.0;
    };

    WireEndpointsLocal wireEndpoints(std::size_t wireIdx) const noexcept {
        WireEndpointsLocal w{};
        w.alongM = wireStationAlongM(wireIdx % kWireCount);
        angledToShipXY(w.alongM, -wireHalfSpanM, w.portX, w.portY);
        angledToShipXY(w.alongM, +wireHalfSpanM, w.stbdX, w.stbdY);
        w.portZ = w.stbdZ = -(deckHeightMslM + wireHeightAboveDeckM);
        return w;
    }

    /// IFLOLS optical lens assembly position in ship-body frame (port deck edge abeam Wire #3).
    void iflolsLensLocal(double& x, double& y, double& z) const noexcept {
        angledToShipXY(wireStationAlongM(2), -(wireHalfSpanM + 2.5), x, y);
        z = -(deckHeightMslM + 1.6);
    }

    /// Touchdown aim point on the angled deck (Wire #3 center, ship-body frame).
    void touchdownAimLocal(double& x, double& y, double& z) const noexcept {
        angledToShipXY(wireStationAlongM(2), 0.0, x, y);
        z = -deckHeightMslM;
    }

    /// True when ship-body (x, y) lies inside the Nimitz/Ford flight-deck planform.
    /// Accounts for tapered bow, starboard deck edge (clear of island), port angled sponson, and stern transom.
    bool isPointOnDeck(double x, double y) const noexcept {
        const double halfLen = 0.5 * lengthM;
        if (x < -halfLen || x > halfLen) return false;
        // Starboard edge (+y): wide aft/midships (+34.3 m), tapering smoothly toward the bow (+20.5 m at bow).
        double yStbd = 34.3;
        if (x > 85.0) {
            const double t = std::clamp((x - 85.0) / (halfLen - 85.0), 0.0, 1.0);
            yStbd = 34.3 + t * (19.5 - 34.3);
        } else if (x < -125.0) {
            const double t = std::clamp((-125.0 - x) / (halfLen - 125.0), 0.0, 1.0);
            yStbd = 34.3 + t * (28.0 - 34.3);
        }
        // Port edge (-y): extends out to -42.5 m along the angled-deck sponson (x in [-75, +80]),
        // tapering forward to -19.5 m at the bow and aft to -28.0 m at the stern transom.
        double yPort = -42.5;
        if (x > 72.0) {
            const double t = std::clamp((x - 72.0) / (halfLen - 72.0), 0.0, 1.0);
            yPort = -42.5 + t * (-19.5 - (-42.5));
        } else if (x < -75.0) {
            const double t = std::clamp((-75.0 - x) / (halfLen - 75.0), 0.0, 1.0);
            yPort = -42.5 + t * (-26.5 - (-42.5));
        }
        return y >= yPort && y <= yStbd;
    }
};

/// Configuration specification for spawning a dynamic aircraft carrier (fsim.ship).
struct CarrierSpec {
    std::string name = "CVN-78";
    double latitudeRad = 0.0;     ///< initial geodetic latitude (rad)
    double longitudeRad = 0.0;    ///< initial geodetic longitude (rad)
    double headingRad = 0.0;      ///< steady steaming course (rad, 0 = North, clockwise)
    double speedMs = 12.0;        ///< steady steaming speed into wind (clamped 0..16 m/s)
    int seaState = 3;             ///< NATO/Douglas sea state 0..6
    double waveDirectionRad = 0.0;///< direction waves travel FROM (rad, 0 = North); default head seas
    std::uint64_t seed = 0x43564E3738ull; ///< deterministic wave phase seed
    CarrierGeometry geometry{};
};

/// Instantaneous 6-DOF dynamic state of one aircraft carrier.
struct CarrierState {
    CarrierId id = kNoCarrier;
    std::string name;
    double simTimeS = 0.0;

    // Geodetic & WGS-84 ECEF waterline CG pose
    double latitudeRad = 0.0;
    double longitudeRad = 0.0;
    double altitudeMslM = 0.0;     ///< waterline CG height (wave heave = -heaveDownM)
    double positionEcef[3] = {0.0, 0.0, 0.0};

    // Ship orientation wrt local NED: roll (+stbd down), pitch (+bow up), yaw (+CW from N)
    double rollRad = 0.0;
    double pitchRad = 0.0;
    double yawRad = 0.0;
    double steadyHeadingRad = 0.0;
    double steadySpeedMs = 0.0;

    // 6-DOF wave-induced offsets in ship-heading frame (m)
    double surgeM = 0.0;
    double swayM = 0.0;
    double heaveDownM = 0.0;       ///< +down in NED

    // Linear and angular velocities
    double velocityNedMs[3] = {0.0, 0.0, 0.0};
    double velocityEcefMs[3] = {0.0, 0.0, 0.0};
    double angularRateShipRadS[3] = {0.0, 0.0, 0.0}; ///< p (roll), q (pitch), r (yaw)

    // Row-major 3x3 rotation matrices (columns are ship axes +x fwd, +y stbd, +z down)
    double rotationShipToNed[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double rotationShipToEcef[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

    // Sea state & Wind-Over-Deck summary
    int seaState = 0;
    double significantWaveHeightM = 0.0;
    double deckPitchLimitDeg = 1.5;  ///< LSO pitching-deck wave-off threshold (deg)
    double deckRollLimitDeg = 3.0;   ///< LSO rolling-deck wave-off threshold (deg)
    bool foulDeck = false;           ///< true when landing area is fouled (forces LSO WAVE OFF)

    CarrierGeometry geometry{};

    /// True Base Recovery Course (BRC = ship heading, rad) and angled final course (rad).
    double brcRad() const noexcept { return steadyHeadingRad; }
    double finalApproachCourseRad() const noexcept {
        double c = std::fmod(yawRad + geometry.angledDeckRad(), 6.28318530717958647692);
        return c < 0.0 ? c + 6.28318530717958647692 : c;
    }
};

/// Result of sampling moving carrier deck contact at an arbitrary world position.
struct DeckContactSample {
    CarrierId carrierId = kNoCarrier;
    bool onDeckFootprint = false;         ///< horizontally inside the flight deck polygon
    bool isCarrierDeck = false;           ///< true when onDeckFootprint && aircraft is at/above hull level
    double deckHeightMslM = 0.0;          ///< exact 6-DOF tilted & heaved deck MSL elevation (m)
    double heightAboveDeckM = 0.0;        ///< query altitudeMslM - deckHeightMslM (m)
    double deckNormalNed[3] = {0, 0, -1}; ///< unit upward normal in NED
    double deckNormalEcef[3] = {0, 0, 1}; ///< unit upward normal in ECEF
    double deckVelocityNedMs[3] = {0, 0, 0};  ///< local deck point velocity in NED (includes omega x r)
    double deckVelocityEcefMs[3] = {0, 0, 0}; ///< local deck point velocity in ECEF (includes omega x r)
    double shipLocalPosM[3] = {0, 0, 0};  ///< query point in ship body frame (+x fwd, +y stbd, +z down)
    double angledAlongM = 0.0;            ///< distance forward of stern ramp along angled landing strip
    double angledCrossM = 0.0;            ///< lateral offset (+starboard) from angled centerline
    double frictionCoeff = 0.85;          ///< effective nonskid deck friction
};

/// Live rendering state of one carrier's 4 arresting wires, 4 catapults, and IFLOLS meatball.
struct CarrierVisualOverlayState {
    CarrierId carrierId = kNoCarrier;
    // Per-wire dynamic V-deflection (indices 0..3 -> Wire #1..#4)
    std::array<bool, CarrierGeometry::kWireCount> wireEngaged{false, false, false, false};
    std::array<std::array<double, 3>, CarrierGeometry::kWireCount> wireHookShipLocal{};
    std::array<double, CarrierGeometry::kWireCount> wireTensionN{0.0, 0.0, 0.0, 0.0};
    // Per-catapult steam trail state (indices 0..3 -> Cat #1..#4)
    std::array<bool, CarrierGeometry::kCatapultCount> catapultFiring{false, false, false, false};
    std::array<double, CarrierGeometry::kCatapultCount> catapultShuttleProgress{0.0, 0.0, 0.0, 0.0}; ///< 0..1 along 94.5 m stroke
    // IFLOLS optical glideslope ball state (-1.0 full low .. 0.0 centered .. +1.0 full high)
    double meatballNorm = 0.0;
    bool waveOffLights = false;
    bool cutLights = false;
};

/// Pure-math WGS-84 & ship-frame transform helpers (header-only so both simulation and scene
/// modules share exact geometry with zero cross-domain link coupling).
namespace carrier_math {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kRadToDeg = 180.0 / kPi;
inline constexpr double kWgs84A = 6378137.0;
inline constexpr double kWgs84F = 1.0 / 298.257223563;
inline constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);
inline constexpr double kEarthMeanR = 6371008.8;

inline void geodeticToEcef(double latRad, double lonRad, double altMslM, double out[3]) noexcept {
    const double sLat = std::sin(latRad), cLat = std::cos(latRad);
    const double sLon = std::sin(lonRad), cLon = std::cos(lonRad);
    const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sLat * sLat);
    out[0] = (n + altMslM) * cLat * cLon;
    out[1] = (n + altMslM) * cLat * sLon;
    out[2] = (n * (1.0 - kWgs84E2) + altMslM) * sLat;
}

/// Row-major 3x3 matrix mapping NED -> ECEF at (latRad, lonRad).
inline void nedToEcefMatrix(double latRad, double lonRad, double R[9]) noexcept {
    const double sLat = std::sin(latRad), cLat = std::cos(latRad);
    const double sLon = std::sin(lonRad), cLon = std::cos(lonRad);
    // Columns: North, East, Down in ECEF
    R[0] = -sLat * cLon; R[1] = -sLon; R[2] = -cLat * cLon;
    R[3] = -sLat * sLon; R[4] =  cLon; R[5] = -cLat * sLon;
    R[6] =  cLat;        R[7] =  0.0;  R[8] = -sLat;
}

/// Row-major 3x3 matrix mapping ship body (+x fwd, +y stbd, +z down) -> NED.
inline void eulerToRotationShipToNed(double rollRad, double pitchRad, double yawRad, double R[9]) noexcept {
    const double cr = std::cos(rollRad), sr = std::sin(rollRad);
    const double cp = std::cos(pitchRad), sp = std::sin(pitchRad);
    const double cy = std::cos(yawRad), sy = std::sin(yawRad);
    R[0] = cp * cy; R[1] = sr * sp * cy - cr * sy; R[2] = cr * sp * cy + sr * sy;
    R[3] = cp * sy; R[4] = sr * sp * sy + cr * cy; R[5] = cr * sp * sy - sr * cy;
    R[6] = -sp;     R[7] = sr * cp;                R[8] = cr * cp;
}

inline void mulMat3(const double A[9], const double B[9], double C[9]) noexcept {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            C[r * 3 + c] = A[r * 3 + 0] * B[0 * 3 + c] +
                           A[r * 3 + 1] * B[1 * 3 + c] +
                           A[r * 3 + 2] * B[2 * 3 + c];
        }
    }
}

inline void mulMat3Vec(const double R[9], const double v[3], double out[3]) noexcept {
    out[0] = R[0] * v[0] + R[1] * v[1] + R[2] * v[2];
    out[1] = R[3] * v[0] + R[4] * v[1] + R[5] * v[2];
    out[2] = R[6] * v[0] + R[7] * v[1] + R[8] * v[2];
}

inline void mulMat3TVec(const double R[9], const double v[3], double out[3]) noexcept {
    out[0] = R[0] * v[0] + R[3] * v[1] + R[6] * v[2];
    out[1] = R[1] * v[0] + R[4] * v[1] + R[7] * v[2];
    out[2] = R[2] * v[0] + R[5] * v[1] + R[8] * v[2];
}

inline void cross3(const double a[3], const double b[3], double out[3]) noexcept {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/// Transform a point in ship-body frame (x fwd, y stbd, z down) into NED offset from ship waterline CG.
inline void shipLocalToNedOffset(const CarrierState& st, const double local[3], double nedOut[3]) noexcept {
    mulMat3Vec(st.rotationShipToNed, local, nedOut);
}

/// Transform a point in ship-body frame into WGS-84 ECEF (m).
inline void shipLocalToEcef(const CarrierState& st, const double local[3], double ecefOut[3]) noexcept {
    double d[3];
    mulMat3Vec(st.rotationShipToEcef, local, d);
    ecefOut[0] = st.positionEcef[0] + d[0];
    ecefOut[1] = st.positionEcef[1] + d[1];
    ecefOut[2] = st.positionEcef[2] + d[2];
}

/// Transform a point in ship-body frame into geodetic (latRad, lonRad, altMslM).
inline void shipLocalToGeodetic(const CarrierState& st, const double local[3],
                                double& latRad, double& lonRad, double& altMslM) noexcept {
    double ned[3];
    shipLocalToNedOffset(st, local, ned);
    const double cLat = std::max(std::cos(st.latitudeRad), 1e-6);
    latRad = st.latitudeRad + ned[0] / kEarthMeanR;
    lonRad = st.longitudeRad + ned[1] / (kEarthMeanR * cLat);
    altMslM = st.altitudeMslM - ned[2];
}

/// Transform a geodetic point (latRad, lonRad, altMslM) into ship-body frame.
inline void geodeticToShipLocal(const CarrierState& st, double latRad, double lonRad, double altMslM,
                                double localOut[3]) noexcept {
    const double midLat = 0.5 * (st.latitudeRad + latRad);
    const double ned[3] = {
        (latRad - st.latitudeRad) * kEarthMeanR,
        (lonRad - st.longitudeRad) * kEarthMeanR * std::cos(midLat),
        -(altMslM - st.altitudeMslM)
    };
    mulMat3TVec(st.rotationShipToNed, ned, localOut);
}

/// Local point velocity in NED (m/s) for a fixed point `local` on the 6-DOF moving carrier.
inline void shipPointVelocityNed(const CarrierState& st, const double local[3], double velNedOut[3]) noexcept {
    double rotVelShip[3];
    cross3(st.angularRateShipRadS, local, rotVelShip);
    double rotVelNed[3];
    mulMat3Vec(st.rotationShipToNed, rotVelShip, rotVelNed);
    velNedOut[0] = st.velocityNedMs[0] + rotVelNed[0];
    velNedOut[1] = st.velocityNedMs[1] + rotVelNed[1];
    velNedOut[2] = st.velocityNedMs[2] + rotVelNed[2];
}

/// Sample exact 6-DOF flight-deck elevation, tilted normal, and local point velocity at (lat, lon, alt).
inline DeckContactSample sampleDeckContactGeodetic(const CarrierState& st, double latRad, double lonRad,
                                                   double altMslM, bool wetDeck = false) noexcept {
    DeckContactSample out{};
    out.carrierId = st.id;
    out.frictionCoeff = wetDeck ? st.geometry.deckFrictionWet : st.geometry.deckFrictionDry;

    // Horizontal NED offset from carrier CG
    const double midLat = 0.5 * (st.latitudeRad + latRad);
    const double dN = (latRad - st.latitudeRad) * kEarthMeanR;
    const double dE = (lonRad - st.longitudeRad) * kEarthMeanR * std::cos(midLat);

    // Quick bounding radius reject (carrier half-diagonal ~ 180 m)
    if (dN * dN + dE * dE > 220.0 * 220.0) return out;

    // Solve for the exact deck surface point (x, y, z_deck = -deckHeightMslM) directly beneath (dN, dE).
    // R * [x, y, z_d]^T = [dN, dE, dD]^T -> 2x2 linear solve for (x, y) given (dN, dE, z_d).
    const double* R = st.rotationShipToNed;
    const double zd = -st.geometry.deckHeightMslM;
    const double rhs0 = dN - R[2] * zd;
    const double rhs1 = dE - R[5] * zd;
    const double det = R[0] * R[4] - R[1] * R[3];
    double xDeck = 0.0, yDeck = 0.0;
    if (std::abs(det) > 1e-6) {
        xDeck = (R[4] * rhs0 - R[1] * rhs1) / det;
        yDeck = (-R[3] * rhs0 + R[0] * rhs1) / det;
    } else {
        return out;
    }

    const double dD = R[6] * xDeck + R[7] * yDeck + R[8] * zd;
    const double deckMsl = st.altitudeMslM - dD;

    out.onDeckFootprint = st.geometry.isPointOnDeck(xDeck, yDeck);
    out.deckHeightMslM = deckMsl;
    out.heightAboveDeckM = altMslM - deckMsl;
    out.isCarrierDeck = out.onDeckFootprint && (altMslM >= st.altitudeMslM - 2.0);

    // Exact query point in ship body frame
    const double queryNed[3] = {dN, dE, -(altMslM - st.altitudeMslM)};
    mulMat3TVec(R, queryNed, out.shipLocalPosM);
    st.geometry.shipToAngled(xDeck, yDeck, out.angledAlongM, out.angledCrossM);

    // Upward deck normal in NED (-column 2 of R_shipToNed) and ECEF (-column 2 of R_shipToEcef)
    out.deckNormalNed[0] = -R[2];
    out.deckNormalNed[1] = -R[5];
    out.deckNormalNed[2] = -R[8];
    out.deckNormalEcef[0] = -st.rotationShipToEcef[2];
    out.deckNormalEcef[1] = -st.rotationShipToEcef[5];
    out.deckNormalEcef[2] = -st.rotationShipToEcef[8];

    // Local moving-deck velocity at (xDeck, yDeck, zd)
    const double deckPtLocal[3] = {xDeck, yDeck, zd};
    shipPointVelocityNed(st, deckPtLocal, out.deckVelocityNedMs);
    double rotVelShip[3];
    cross3(st.angularRateShipRadS, deckPtLocal, rotVelShip);
    double rotVelEcef[3];
    mulMat3Vec(st.rotationShipToEcef, rotVelShip, rotVelEcef);
    out.deckVelocityEcefMs[0] = st.velocityEcefMs[0] + rotVelEcef[0];
    out.deckVelocityEcefMs[1] = st.velocityEcefMs[1] + rotVelEcef[1];
    out.deckVelocityEcefMs[2] = st.velocityEcefMs[2] + rotVelEcef[2];
    return out;
}

/// Tailhook tip position in aircraft body frame (x fwd, y right, z down) for a given deployed fraction (0..1).
inline void tailhookTipBodyM(const double pivotBodyM[3], double hookLengthM, double deployed01,
                             double maxDeployRad, double outTipBodyM[3]) noexcept {
    const double a = std::clamp(deployed01, 0.0, 1.0) * maxDeployRad;
    // Stowed (a = 0): extends straight aft along -x. Deployed: swings down (+z) and forward-under as angle increases.
    outTipBodyM[0] = pivotBodyM[0] - hookLengthM * std::cos(a);
    outTipBodyM[1] = pivotBodyM[1];
    outTipBodyM[2] = pivotBodyM[2] + hookLengthM * std::sin(a);
}

/// Tailhook tip position in carrier ship-body frame from live aircraft VehicleState and CarrierState.
inline void tailhookTipInCarrierFrame(const sim::VehicleState& ac, const CarrierState& carrier,
                                      const double pivotBodyM[3], double hookLengthM,
                                      double deployed01, double maxDeployRad,
                                      double tipShipLocal[3]) noexcept {
    double tipBody[3];
    tailhookTipBodyM(pivotBodyM, hookLengthM, deployed01, maxDeployRad, tipBody);
    double tipOffsetEcef[3];
    mulMat3Vec(ac.rotationBodyToEcef, tipBody, tipOffsetEcef);
    const double relEcef[3] = {
        ac.positionEcef[0] + tipOffsetEcef[0] - carrier.positionEcef[0],
        ac.positionEcef[1] + tipOffsetEcef[1] - carrier.positionEcef[1],
        ac.positionEcef[2] + tipOffsetEcef[2] - carrier.positionEcef[2]
    };
    mulMat3TVec(carrier.rotationShipToEcef, relEcef, tipShipLocal);
}

} // namespace carrier_math

/// Read-only query interface for live carriers (implemented by CarrierFleet; passed cleanly to
/// flight_control behaviors and GroundContact/DeckContact bridges without cross-module coupling).
class ICarrierQuery {
public:
    virtual ~ICarrierQuery() = default;
    virtual std::size_t carrierCount() const noexcept = 0;
    virtual bool carrierState(CarrierId id, CarrierState& out) const noexcept = 0;
    virtual bool primaryCarrierState(CarrierState& out) const noexcept = 0;
    virtual bool sampleDeckContact(double latRad, double lonRad, double altMslM,
                                   DeckContactSample& out) const noexcept = 0;
    virtual bool sampleDeckContactEcef(const double posEcef[3], double latRad, double lonRad,
                                       double altMslM, DeckContactSample& out) const noexcept = 0;
    virtual void sampleBurbleWindNed(double latRad, double lonRad, double altMslM,
                                     const double ambientWindNed[3],
                                     double burbleOutNed[3]) const noexcept = 0;
};

/// Catapult shuttle phase (fsim.guidance.launch/carrier_catapult).
enum class CatapultPhase : std::uint8_t {
    Idle = 0,
    Hookup = 1,       ///< Launch bar engaged, holdback tension holding aircraft on moving deck
    Tension = 2,      ///< Engines spooling to MIL/MAX AB against holdback bar
    Stroke = 3,       ///< Holdback released; EMALS/steam shuttle accelerating along 94.5 m track
    Released = 4,     ///< Shuttle reached end of stroke; aircraft flying off bow
    Aborted = 5
};

/// Tailhook / Mk 7 Mod 3 arresting gear engagement phase (fsim.guidance.recovery/arrester_hook).
enum class ArrestPhase : std::uint8_t {
    Stowed = 0,       ///< Hook up
    Deployed = 1,     ///< Hook down, scanning for Wire #1..#4
    Engaged = 2,      ///< Wire #1..#4 caught; nonlinear hydraulic constant-runout damper braking
    Arrested = 3,     ///< Brought to 0.0 m/s relative to moving carrier; holding on deck
    Bolter = 4,       ///< Touchdown past Wire #4 or bounced/skipped all wires -> full-power go-around
    Released = 5      ///< Hook retracted / wire cleared after arrestment
};

/// Live telemetry of one aircraft's catapult & arresting-gear interaction with a carrier.
struct CarrierDeckTelemetry {
    CarrierId carrierId = kNoCarrier;
    CatapultPhase catapultPhase = CatapultPhase::Idle;
    int catapultIndex = -1;           ///< 0..3 -> Cat #1..#4
    double catapultStrokeM = 0.0;     ///< shuttle travel along 94.5 m track
    double catapultForceN = 0.0;      ///< instantaneous shuttle axial force (N)
    double catapultPeakG = 0.0;       ///< peak longitudinal acceleration during stroke (g)
    double catapultEndAirspeedMs = 0.0; ///< airspeed at shuttle release (m/s)
    double catapultStrokeDurationS = 0.0;

    ArrestPhase arrestPhase = ArrestPhase::Stowed;
    double hookDeployed01 = 0.0;      ///< 0 stowed .. 1 deployed (~52 deg)
    int wireCaught = 0;               ///< 0 none, 1..4 -> Wire #1..#4
    double wireRunoutM = 0.0;         ///< longitudinal runout past caught wire (m)
    double wireCableTensionN = 0.0;   ///< per-leg cable tension (N)
    double wirePeakG = 0.0;           ///< peak arresting deceleration (g)
    double relativeDeckSpeedMs = 0.0; ///< aircraft speed relative to moving deck (m/s)
    double hookTipShipLocal[3] = {0.0, 0.0, 0.0};
    bool bolterDetected = false;
    bool onCarrierDeck = false;
    double burbleDownMs = 0.0;        ///< instantaneous stern ramp burble downdraft (m/s, +down)
};

} // namespace fsim::effects

namespace fsim {
using effects::ArrestPhase;
using effects::CarrierDeckTelemetry;
using effects::CarrierGeometry;
using effects::CarrierId;
using effects::CarrierSpec;
using effects::CarrierState;
using effects::CarrierVisualOverlayState;
using effects::CatapultPhase;
using effects::DeckContactSample;
using effects::ICarrierQuery;
using effects::kNoCarrier;
} // namespace fsim
