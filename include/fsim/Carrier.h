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
#include <cctype>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace fsim::effects {

using CarrierId = std::uint32_t;
inline constexpr CarrierId kNoCarrier = 0;

/// Operational USN and PLAN aircraft carrier classes and hull sub-variants.
enum class CarrierClass : std::uint8_t {
    NimitzCvn68 = 0,         ///< USN Nimitz early/mid (CVN-68..CVN-75): 4 C-13 steam cats, 4 Mk 7 wires, 4 elevators
    NimitzReaganCvn76 = 1,   ///< USN Nimitz modernized (CVN-76, CVN-77): bulbous bow, 4 C-13-2 steam cats, 3 Mk 7 wires, 4 elevators
    FordCvn78 = 2,           ///< USN Gerald R. Ford-class (CVN-78, CVN-79): 4 EMALS, 3 AAG wires, 3 elevators (0 stbd aft)
    Type001LiaoningCv16 = 3, ///< PLAN Type 001 Liaoning (CV-16): 14.0 deg STOBAR ski-jump, 3 spots (105/105/195 m), 4 wires, 2 stbd elevators
    Type002ShandongCv17 = 4, ///< PLAN Type 002 Shandong (CV-17): 12.0 deg STOBAR ski-jump, 3 spots (105/105/195 m), 4 wires, 2 stbd elevators
    Type003FujianCv18 = 5    ///< PLAN Type 003 Fujian (CV-18): flat CATOBAR, 3 EMALS (2 bow + 1 waist), 4 EM wires, 2 stbd elevators
};

/// Flight-deck aircraft launch system architecture.
enum class LaunchSystemKind : std::uint8_t {
    SteamCatapult = 0, ///< C-13-1 / C-13-2 steam cylinder catapult + mechanical holdback bar
    EmalsCatapult = 1, ///< Electromagnetic Aircraft Launch System (linear motor) + mechanical holdback bar
    StobarSkiJump = 2  ///< Short Take-Off ski-jump ramp + retractable hydraulic wheel-chock holdbacks
};

/// Aircraft carrier flight-deck geometry (all coordinates in ship body frame:
/// +x forward toward bow, +y starboard/right, +z down from calm waterline CG).
/// Default-constructed values remain Nimitz CVN-68..75 for exact backward compatibility.
struct CarrierGeometry {
    static constexpr std::size_t kCatapultCount = 4;
    static constexpr std::size_t kWireCount = 4;
    static constexpr std::size_t kMaxStobarSpots = 3;

    double lengthM = 332.8;             ///< overall flight deck length (stern -halfLen .. bow +halfLen)
    double flightDeckWidthM = 76.8;     ///< maximum beam across angled sponsons
    double hullWaterlineWidthM = 40.8;  ///< waterline beam
    double deckHeightMslM = 20.1;       ///< calm-water flat flight deck height above MSL (z_ship = -deckHeightMslM)
    double angledDeckDeg = -9.15;       ///< angled landing strip heading offset (port of ship bow)
    double angledDeckLengthM = 238.0;   ///< angled landing strip length from stern ramp to angled bow
    double angledDeckWidthM = 26.5;     ///< angled landing strip width between foul lines
    double rampStartXM = -166.4;        ///< stern ramp longitudinal station (ship +x)
    double rampStartYM = 1.5;           ///< angled centerline lateral coordinate at stern ramp (ship +y)
    double wireCenterFromRampM = 55.0;  ///< midpoint of the arresting wires forward of stern ramp
    double wireSpacingM = 12.2;         ///< spacing between adjacent arresting wires (12.2 m USN / 12.0 m PLAN)
    double wireHalfSpanM = 15.0;        ///< half-span between port/starboard deck-edge sheave fairleads
    double wireHeightAboveDeckM = 0.12; ///< pendant bow height above nonskid deck
    double catapultStrokeM = 94.5;      ///< catapult active power stroke (94.5 m C-13, 91.4 m Ford EMALS, 96.0 m Fujian, 0 STOBAR)
    double glideslopeDeg = 3.5;         ///< optical landing system glideslope angle
    double targetWireIndex = 2.0;       ///< 0-based target wire (index 2 -> #3 on 4-wire; index 1 -> #2 on 3-wire)
    double deckFrictionDry = 0.85;      ///< nonskid flight deck static friction coefficient
    double deckFrictionWet = 0.55;      ///< wet nonskid flight deck friction coefficient

    // Additive multi-class fields (appended after original layout)
    CarrierClass carrierClass = CarrierClass::NimitzCvn68;
    LaunchSystemKind launchSystem = LaunchSystemKind::SteamCatapult;
    double waterlineLengthM = 317.0;    ///< waterline hull length (LWL)
    std::size_t catapultCount = 4;      ///< active catapults: 4 (USN), 3 (Fujian), 0 (STOBAR)
    std::size_t stobarSpotCount = 0;    ///< active STOBAR takeoff spots: 3 (Liaoning/Shandong), 0 (CATOBAR)
    std::size_t wireCount = 4;          ///< active arresting wires: 4 (CVN-68..75, PLAN) or 3 (CVN-76..79)
    std::size_t elevatorCount = 4;      ///< aircraft deck-edge elevators: 4 (Nimitz), 3 (Ford), 2 (PLAN)
    std::size_t jbdCount = 4;           ///< jet blast deflectors: 4 (USN), 3 (PLAN)
    double skiJumpStartXM = 0.0;        ///< ship +x where curved bow ski-jump begins (STOBAR only)
    double skiJumpLengthM = 0.0;        ///< horizontal length of curved bow ski-jump ramp (m; 0 for flat deck)
    double skiJumpExitAngleDeg = 0.0;   ///< bow ski-jump exit angle (14.0 deg CV-16, 12.0 deg CV-17, 0.0 flat)
    double maxLaunchEnergyJ = 95.0e6;   ///< nominal max catapult energy per shot (J; 0 for STOBAR)

    bool hasSkiJump() const noexcept {
        return launchSystem == LaunchSystemKind::StobarSkiJump && skiJumpLengthM > 1.0 && skiJumpExitAngleDeg > 0.1;
    }

    std::size_t activeWireCount() const noexcept {
        return std::clamp<std::size_t>(wireCount, 1u, kWireCount);
    }

    std::size_t activeCatapultCount() const noexcept {
        return std::min<std::size_t>(catapultCount, kCatapultCount);
    }

    std::size_t activeStobarSpotCount() const noexcept {
        return std::min<std::size_t>(stobarSpotCount, kMaxStobarSpots);
    }

    std::size_t targetWireIdx() const noexcept {
        const std::size_t n = activeWireCount();
        const long idx = std::lround(targetWireIndex);
        return static_cast<std::size_t>(std::clamp<long>(idx, 0L, static_cast<long>(n - 1)));
    }

    /// Angled deck heading offset in radians (e.g. -9.15 deg = -0.159698 rad).
    double angledDeckRad() const noexcept { return angledDeckDeg * (3.14159265358979323846 / 180.0); }

    /// Local calm-water flight-deck surface elevation above MSL (m) at ship-body (x, y).
    /// Flat CATOBAR decks return deckHeightMslM; STOBAR ski-jump carriers rise smoothly from
    /// skiJumpStartXM to the bow lip (+0.5*lengthM) with exit angle 14.0 deg (CV-16) or 12.0 deg (CV-17).
    double deckSurfaceHeightLocalM(double x, double /*y*/) const noexcept {
        if (!hasSkiJump() || x <= skiJumpStartXM) return deckHeightMslM;
        const double u = std::clamp((x - skiJumpStartXM) / skiJumpLengthM, 0.0, 1.0);
        const double tanExit = std::tan(skiJumpExitAngleDeg * (3.14159265358979323846 / 180.0));
        // C1/C2 convex polynomial ramp: h(0)=0, h'(0)=0, h'(1)=tan(exit).
        const double hRamp = skiJumpLengthM * tanExit * (0.25 * u * u + (1.0 / 6.0) * u * u * u);
        return deckHeightMslM + hRamp;
    }

    /// Local longitudinal deck pitch slope (rad, +upward toward +x bow) at ship-body (x, y).
    double deckSurfaceSlopePitchRad(double x, double /*y*/) const noexcept {
        if (!hasSkiJump() || x <= skiJumpStartXM) return 0.0;
        const double u = std::clamp((x - skiJumpStartXM) / skiJumpLengthM, 0.0, 1.0);
        const double tanExit = std::tan(skiJumpExitAngleDeg * (3.14159265358979323846 / 180.0));
        const double dhdx = tanExit * (0.5 * u + 0.5 * u * u);
        return std::atan(dhdx);
    }

    /// Distance along angled landing strip from stern ramp to wire `i` (0..activeWireCount-1).
    double wireStationAlongM(std::size_t wireIdx) const noexcept {
        const std::size_t n = activeWireCount();
        const double centerIdx = 0.5 * static_cast<double>(n - 1);
        const double offset = (static_cast<double>(wireIdx) - centerIdx) * wireSpacingM;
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

    /// STOBAR launch takeoff spot geometry (C1/C2 105 m short spots, C3 195 m heavy waist spot).
    struct StobarSpotLocal {
        double startX = 0.0, startY = 0.0;
        double endX = 0.0, endY = 0.0;
        double headingOffsetRad = 0.0; ///< relative to ship heading
        double runLengthM = 105.0;     ///< total deck run from wheel chocks to bow ski-jump lip
        const char* label = "C1";
    };

    StobarSpotLocal stobarSpot(std::size_t spotIdx) const noexcept {
        constexpr double kDeg = 3.14159265358979323846 / 180.0;
        const double bowX = 0.5 * lengthM;
        StobarSpotLocal s{};
        switch (spotIdx % kMaxStobarSpots) {
        case 0: // C1: Short bow starboard (105 m run)
            s.label = "C1";
            s.runLengthM = 105.0;
            s.headingOffsetRad = 0.0 * kDeg;
            s.endX = bowX;
            s.endY = 5.5;
            break;
        case 1: // C2: Short bow port (105 m run, angled gently toward bow port lane)
            s.label = "C2";
            s.runLengthM = 105.0;
            s.headingOffsetRad = 2.2 * kDeg;
            s.endX = bowX;
            s.endY = -5.5;
            break;
        default: // C3: Heavy waist port (195 m run along port waist up onto bow ski-jump)
            s.label = "C3";
            s.runLengthM = 195.0;
            s.headingOffsetRad = 3.2 * kDeg;
            s.endX = bowX;
            s.endY = -5.0;
            break;
        }
        s.startX = s.endX - s.runLengthM * std::cos(s.headingOffsetRad);
        s.startY = s.endY - s.runLengthM * std::sin(s.headingOffsetRad);
        return s;
    }

    /// Point on the flight deck in ship-body frame for a catapult track (or STOBAR spot lane if catapultCount == 0).
    struct CatapultTrackLocal {
        double startX = 0.0, startY = 0.0;
        double endX = 0.0, endY = 0.0;
        double headingOffsetRad = 0.0; ///< relative to ship heading
        double strokeM = 94.5;
    };

    CatapultTrackLocal catapultTrack(std::size_t catIdx) const noexcept {
        constexpr double kDeg = 3.14159265358979323846 / 180.0;
        if (launchSystem == LaunchSystemKind::StobarSkiJump || catapultCount == 0) {
            const StobarSpotLocal sp = stobarSpot(catIdx);
            CatapultTrackLocal c{};
            c.startX = sp.startX;
            c.startY = sp.startY;
            c.endX = sp.endX;
            c.endY = sp.endY;
            c.headingOffsetRad = sp.headingOffsetRad;
            c.strokeM = 0.0;
            return c;
        }
        CatapultTrackLocal c{};
        c.strokeM = catapultStrokeM;
        const std::size_t n = activeCatapultCount();
        const std::size_t idx = catIdx % std::max<std::size_t>(n, 1u);
        if (carrierClass == CarrierClass::Type003FujianCv18) {
            // PLAN Type 003 Fujian (CV-18): EXACTLY 3 EMALS (2 bow + 1 angled waist).
            switch (idx) {
            case 0: // Cat 1: Bow Starboard
                c.startX = 52.0; c.startY = 9.0; c.headingOffsetRad = 0.0 * kDeg; break;
            case 1: // Cat 2: Bow Port
                c.startX = 48.0; c.startY = -7.0; c.headingOffsetRad = -1.5 * kDeg; break;
            default: // Cat 3: Angled Waist
                c.startX = -52.0; c.startY = -17.0; c.headingOffsetRad = -6.0 * kDeg; break;
            }
        } else if (carrierClass == CarrierClass::FordCvn78) {
            // USN Gerald R. Ford-class (CVN-78/79): 4 EMALS (91.4 m active stroke).
            switch (idx) {
            case 0: // Cat 1: Bow Starboard
                c.startX = 66.0; c.startY = 10.0; c.headingOffsetRad = 0.0 * kDeg; break;
            case 1: // Cat 2: Bow Port
                c.startX = 62.0; c.startY = -6.5; c.headingOffsetRad = -1.5 * kDeg; break;
            case 2: // Cat 3: Waist Starboard
                c.startX = -46.0; c.startY = -14.0; c.headingOffsetRad = -5.5 * kDeg; break;
            default: // Cat 4: Waist Port
                c.startX = -60.0; c.startY = -23.5; c.headingOffsetRad = -8.5 * kDeg; break;
            }
        } else {
            // USN Nimitz-class (CVN-68..CVN-77): 4 C-13 steam catapults (94.5 m stroke).
            switch (idx) {
            case 0: // Cat 1: Bow Starboard
                c.startX = 62.0; c.startY = 9.5; c.headingOffsetRad = 0.0 * kDeg; break;
            case 1: // Cat 2: Bow Port
                c.startX = 58.0; c.startY = -6.5; c.headingOffsetRad = -1.5 * kDeg; break;
            case 2: // Cat 3: Waist Starboard
                c.startX = -48.0; c.startY = -13.5; c.headingOffsetRad = -5.5 * kDeg; break;
            default: // Cat 4: Waist Port
                c.startX = -62.0; c.startY = -22.5; c.headingOffsetRad = -8.5 * kDeg; break;
            }
        }
        c.endX = c.startX + c.strokeM * std::cos(c.headingOffsetRad);
        c.endY = c.startY + c.strokeM * std::sin(c.headingOffsetRad);
        return c;
    }

    /// Port and starboard sheave anchor endpoints of arresting wire `wireIdx` (0..activeWireCount-1) in ship-body frame.
    struct WireEndpointsLocal {
        double alongM = 0.0;
        double portX = 0.0, portY = 0.0, portZ = 0.0;
        double stbdX = 0.0, stbdY = 0.0, stbdZ = 0.0;
    };

    WireEndpointsLocal wireEndpoints(std::size_t wireIdx) const noexcept {
        WireEndpointsLocal w{};
        w.alongM = wireStationAlongM(wireIdx % activeWireCount());
        angledToShipXY(w.alongM, -wireHalfSpanM, w.portX, w.portY);
        angledToShipXY(w.alongM, +wireHalfSpanM, w.stbdX, w.stbdY);
        w.portZ = w.stbdZ = -(deckHeightMslM + wireHeightAboveDeckM);
        return w;
    }

    /// Optical landing system lens assembly position in ship-body frame (port deck edge abeam target wire).
    void iflolsLensLocal(double& x, double& y, double& z) const noexcept {
        angledToShipXY(wireStationAlongM(targetWireIdx()), -(wireHalfSpanM + 2.5), x, y);
        z = -(deckHeightMslM + 1.6);
    }

    /// Touchdown aim point on the angled deck (target wire center, ship-body frame).
    void touchdownAimLocal(double& x, double& y, double& z) const noexcept {
        angledToShipXY(wireStationAlongM(targetWireIdx()), 0.0, x, y);
        z = -deckHeightMslM;
    }

    /// Ship-body port and starboard flight-deck edge coordinates (yPort < 0 < yStbd) at longitudinal station x.
    /// Photo-traced stepped supercarrier planform (narrow bow catapult/ski-jump finger + sharp angled-deck
    /// waist shoulder + aft taper) synchronized 1:1 with CarrierVisuals.cpp across all 6 USN & PLAN classes.
    bool deckEdgesAtX(double x, double& yPort, double& yStbd) const noexcept {
        const double halfLen = 0.5 * lengthM;
        if (x < -halfLen || x > halfLen) {
            yPort = 0.0;
            yStbd = 0.0;
            return false;
        }
        auto lerpSeg = [](double xv, double x0, double y0, double x1, double y1) noexcept -> double {
            const double t = std::clamp((xv - x0) / std::max(x1 - x0, 1e-6), 0.0, 1.0);
            return y0 + t * (y1 - y0);
        };
        if (carrierClass == CarrierClass::Type001LiaoningCv16 ||
            carrierClass == CarrierClass::Type002ShandongCv17) {
            // PLAN Type 001/002: iconic narrow sweeping ski-jump bow (+/-13.5 m lip) + sharp 45-deg port waist shoulder.
            const double stbdAft = (carrierClass == CarrierClass::Type002ShandongCv17 && x < -40.0) ? 34.5 : 33.5;
            if (x >= 70.0)       yStbd = lerpSeg(x, 70.0, 19.5, halfLen, 13.5);
            else if (x >= 46.0)  yStbd = lerpSeg(x, 46.0, 33.5, 70.0, 19.5);
            else if (x >= -108.0) yStbd = stbdAft;
            else                 yStbd = lerpSeg(x, -halfLen, 24.5, -108.0, stbdAft);

            if (x >= 62.0)       yPort = lerpSeg(x, 62.0, -17.5, halfLen, -13.5);
            else if (x >= 36.0)  yPort = lerpSeg(x, 36.0, -41.5, 62.0, -17.5);
            else if (x >= -72.0) yPort = -41.5;
            else if (x >= -112.0) yPort = lerpSeg(x, -112.0, -28.0, -72.0, -41.5);
            else                 yPort = lerpSeg(x, -halfLen, -24.0, -112.0, -28.0);
            return true;
        }
        if (carrierClass == CarrierClass::Type003FujianCv18) {
            // PLAN Type 003 Fujian (CV-18): sleek rectangular flat bow finger (+/-16.5 m) + sharp angled waist shoulder.
            if (x >= 82.0)       yStbd = lerpSeg(x, 82.0, 21.5, halfLen, 16.5);
            else if (x >= 62.0)  yStbd = lerpSeg(x, 62.0, 34.5, 82.0, 21.5);
            else if (x >= -116.0) yStbd = 34.5;
            else                 yStbd = lerpSeg(x, -halfLen, 26.5, -116.0, 34.5);

            if (x >= 74.0)       yPort = lerpSeg(x, 74.0, -20.5, halfLen, -16.5);
            else if (x >= 48.0)  yPort = lerpSeg(x, 48.0, -42.0, 74.0, -20.5);
            else if (x >= -72.0) yPort = -42.0;
            else if (x >= -115.0) yPort = lerpSeg(x, -115.0, -29.0, -72.0, -42.0);
            else                 yPort = lerpSeg(x, -halfLen, -25.5, -115.0, -29.0);
            return true;
        }
        if (carrierClass == CarrierClass::FordCvn78) {
            // USN Gerald R. Ford-class (CVN-78/79): sleek tapered bow finger (+/-15.8 m) + sharp port waist flare + wide aft deck.
            if (x >= 102.0)      yStbd = lerpSeg(x, 102.0, 21.5, halfLen, 15.8);
            else if (x >= 80.0)  yStbd = lerpSeg(x, 80.0, 35.0, 102.0, 21.5);
            else if (x >= -130.0) yStbd = 35.0;
            else                 yStbd = lerpSeg(x, -halfLen, 27.5, -130.0, 35.0);

            if (x >= 88.0)       yPort = lerpSeg(x, 88.0, -20.0, halfLen, -15.8);
            else if (x >= 58.0)  yPort = lerpSeg(x, 58.0, -43.0, 88.0, -20.0);
            else if (x >= -74.0) yPort = -43.0;
            else if (x >= -112.0) yPort = lerpSeg(x, -112.0, -30.5, -74.0, -43.0);
            else                 yPort = lerpSeg(x, -halfLen, -25.0, -112.0, -30.5);
            return true;
        }
        // USN Nimitz-class (CVN-68..CVN-77): sleek tapered bow finger (+/-15.5 m) + sharp waist flare + classic aft deck.
        if (x >= 96.0)       yStbd = lerpSeg(x, 96.0, 20.5, halfLen, 15.5);
        else if (x >= 76.0)  yStbd = lerpSeg(x, 76.0, 34.3, 96.0, 20.5);
        else if (x >= -125.0) yStbd = 34.3;
        else                 yStbd = lerpSeg(x, -halfLen, 25.5, -125.0, 34.3);

        if (x >= 82.0)       yPort = lerpSeg(x, 82.0, -19.5, halfLen, -15.5);
        else if (x >= 52.0)  yPort = lerpSeg(x, 52.0, -42.5, 82.0, -19.5);
        else if (x >= -74.0) yPort = -42.5;
        else if (x >= -112.0) yPort = lerpSeg(x, -112.0, -29.5, -74.0, -42.5);
        else                 yPort = lerpSeg(x, -halfLen, -24.5, -112.0, -29.5);
        return true;
    }

    /// True when ship-body (x, y) lies inside this carrier class's flight-deck planform.
    /// Accounts for class-specific tapered bow/ski-jump, starboard deck edge, port angled sponson, and stern transom.
    bool isPointOnDeck(double x, double y) const noexcept {
        double yPort = 0.0, yStbd = 0.0;
        if (!deckEdgesAtX(x, yPort, yStbd)) return false;
        return y >= yPort && y <= yStbd;
    }

    /// Waterline hull half-beam at longitudinal station x (synchronized 1:1 with CarrierVisuals.cpp hullHalfBeamForClass).
    double hullHalfBeamAtX(double x) const noexcept {
        const double halfLen = 0.5 * lengthM;
        const double halfW = 0.5 * hullWaterlineWidthM;
        const double fwdKnee = halfLen * 0.45;
        const double aftKnee = -halfLen * 0.62;
        if (x > fwdKnee) {
            const double t = std::clamp((x - fwdKnee) / std::max(halfLen - fwdKnee, 1.0), 0.0, 1.0);
            const double entry = t * t * (1.75 - 0.75 * t);
            return std::max(1.15, halfW * (1.0 - 0.945 * entry));
        }
        if (x < aftKnee) {
            const double t = std::clamp((aftKnee - x) / std::max(halfLen + aftKnee, 1.0), 0.0, 1.0);
            const double run = t * t * (1.55 - 0.55 * t);
            return halfW * (1.0 - 0.38 * run);
        }
        return halfW;
    }

    /// Ship-body 3-D axis-aligned solid collision box (+x bow, +y starboard, +z down).
    struct CollisionBox {
        double xMin = 0.0, xMax = 0.0;
        double yMin = 0.0, yMax = 0.0;
        double zMin = 0.0, zMax = 0.0;
        std::uint8_t partKind = 0; ///< 0 = hull/deck, 1 = island superstructure, 2 = upper mast/radar tower
    };

    /// Class-accurate starboard island superstructure & radar-mast collision volumes (m, ship-body frame).
    /// Synchronized 1:1 with CarrierVisuals.cpp islandLayoutForClass() across all 6 USN & PLAN classes.
    std::size_t islandCollisionBoxes(std::array<CollisionBox, 4>& out) const noexcept {
        const double zDeck = -deckHeightMslM;
        switch (carrierClass) {
        case CarrierClass::NimitzCvn68:
            out[0] = {-64.0, -20.0, 22.2, 34.0, zDeck - 15.0, zDeck,        1};
            out[1] = {-56.0, -24.0, 20.0, 33.6, zDeck - 22.5, zDeck - 14.5, 1};
            out[2] = {-46.0, -32.0, 24.5, 31.2, zDeck - 43.0, zDeck - 22.0, 2};
            out[3] = {-63.0, -55.5, 26.2, 30.8, zDeck - 40.0, zDeck - 15.0, 2};
            return 4u;
        case CarrierClass::NimitzReaganCvn76:
            out[0] = {-72.0, -30.0, 22.4, 34.0, zDeck - 14.8, zDeck,        1};
            out[1] = {-64.0, -34.0, 20.2, 33.4, zDeck - 22.0, zDeck - 14.5, 1};
            out[2] = {-56.0, -42.0, 24.4, 31.4, zDeck - 43.5, zDeck - 21.5, 2};
            out[3] = {-68.5, -64.0, 26.8, 30.0, zDeck - 37.0, zDeck - 15.0, 2};
            return 4u;
        case CarrierClass::Type001LiaoningCv16:
            out[0] = {-44.0, +14.0, 21.5, 32.5, zDeck - 14.5, zDeck,        1};
            out[1] = {-36.0, +10.0, 20.5, 32.0, zDeck - 23.0, zDeck - 14.0, 1};
            out[2] = {-28.0, -10.0, 23.5, 31.2, zDeck - 36.0, zDeck - 22.0, 2};
            out[3] = { -6.0,  +6.0, 24.5, 30.2, zDeck - 44.0, zDeck - 22.0, 2};
            return 4u;
        case CarrierClass::Type002ShandongCv17:
            out[0] = {-40.0,  +8.0, 21.8, 32.6, zDeck - 15.0, zDeck,        1};
            out[1] = {-33.0,  +5.0, 20.6, 32.0, zDeck - 25.0, zDeck - 14.5, 1};
            out[2] = {-26.0, -10.0, 24.0, 31.2, zDeck - 36.5, zDeck - 24.0, 2};
            out[3] = { -6.0,  +3.5, 25.0, 30.2, zDeck - 43.5, zDeck - 24.0, 2};
            return 4u;
        case CarrierClass::Type003FujianCv18:
            out[0] = {-64.0, -28.0, 22.2, 33.4, zDeck - 14.2, zDeck,        1};
            out[1] = {-58.0, -31.0, 20.6, 32.8, zDeck - 20.5, zDeck - 14.0, 1};
            out[2] = {-53.0, -35.0, 23.6, 31.6, zDeck - 31.5, zDeck - 20.0, 2};
            out[3] = {-47.0, -38.0, 25.4, 30.2, zDeck - 45.0, zDeck - 31.0, 2};
            return 4u;
        case CarrierClass::FordCvn78:
        default:
            out[0] = {-103.0, -60.0, 22.6, 34.4, zDeck - 14.2, zDeck,        1};
            out[1] = { -96.0, -63.0, 20.0, 33.8, zDeck - 19.6, zDeck - 14.0, 1};
            out[2] = { -90.0, -67.0, 23.4, 32.8, zDeck - 29.0, zDeck - 19.5, 2};
            out[3] = { -81.5, -73.5, 25.8, 31.0, zDeck - 46.8, zDeck - 28.5, 2};
            return 4u;
        }
    }

    /// Exact hull lateral span [yPort, yStbd] at ship-body (x, z) matching flared sponsons down to waterline hull.
    bool hullLateralSpanAtXZ(double x, double z, double& yPort, double& yStbd) const noexcept {
        double ydPort = 0.0, ydStbd = 0.0;
        if (!deckEdgesAtX(x, ydPort, ydStbd)) return false;
        const double zDeck = -deckSurfaceHeightLocalM(x, 0.0);
        if (z < zDeck || z > 2.0) return false;
        const double zGal = zDeck + 4.9;
        const double zMid = zGal + 4.8;
        const double zBel = -2.6;
        const double hb = hullHalfBeamAtX(x);
        if (z <= zGal) {
            yPort = ydPort;
            yStbd = ydStbd;
        } else if (z <= zMid) {
            const double u = std::clamp((z - zGal) / std::max(zMid - zGal, 0.5), 0.0, 1.0);
            const double midStbd = hb + (ydStbd - hb) * 0.42;
            const double midPort = -hb + (ydPort + hb) * 0.42;
            yStbd = ydStbd + (midStbd - ydStbd) * u;
            yPort = ydPort + (midPort - ydPort) * u;
        } else if (z <= zBel) {
            const double u = std::clamp((z - zMid) / std::max(zBel - zMid, 0.5), 0.0, 1.0);
            const double midStbd = hb + (ydStbd - hb) * 0.42;
            const double midPort = -hb + (ydPort + hb) * 0.42;
            yStbd = midStbd + (hb - midStbd) * u;
            yPort = midPort + (-hb - midPort) * u;
        } else {
            yPort = -hb;
            yStbd = hb;
        }
        return true;
    }

    /// Test a ship-body point (x, y, z) against solid carrier island superstructure & hull/flight-deck geometry.
    /// Returns true if inside solid steel volume, providing outward face normal (ship frame), penetration depth (m),
    /// and partKind (0=deck top, 1=island superstructure, 2=mast/radar tower, 3=stern ramp/bow/hull side wall).
    bool testSolidPoint(double x, double y, double z, double& penetrationM,
                        double normalLocalOut[3], std::uint8_t& partKindOut) const noexcept {
        penetrationM = 0.0;
        normalLocalOut[0] = 0.0; normalLocalOut[1] = 0.0; normalLocalOut[2] = -1.0;
        partKindOut = 0u;

        // 1. Check starboard island superstructure & upper mast boxes (above flight deck, z <= zDeck).
        if (z <= -deckHeightMslM + 0.5) {
            std::array<CollisionBox, 4> boxes{};
            const std::size_t nb = islandCollisionBoxes(boxes);
            for (std::size_t i = 0; i < nb; ++i) {
                const auto& b = boxes[i];
                if (x >= b.xMin && x <= b.xMax && y >= b.yMin && y <= b.yMax && z >= b.zMin && z <= b.zMax) {
                    const double dXLo = x - b.xMin, dXHi = b.xMax - x;
                    const double dYLo = y - b.yMin, dYHi = b.yMax - y;
                    const double dZLo = z - b.zMin; // roof upward (-z)
                    double minD = dXLo;
                    normalLocalOut[0] = -1.0; normalLocalOut[1] = 0.0; normalLocalOut[2] = 0.0;
                    if (dXHi < minD) { minD = dXHi; normalLocalOut[0] = +1.0; normalLocalOut[1] = 0.0; normalLocalOut[2] = 0.0; }
                    if (dYLo < minD) { minD = dYLo; normalLocalOut[0] = 0.0; normalLocalOut[1] = -1.0; normalLocalOut[2] = 0.0; }
                    if (dYHi < minD) { minD = dYHi; normalLocalOut[0] = 0.0; normalLocalOut[1] = +1.0; normalLocalOut[2] = 0.0; }
                    if (dZLo < minD) { minD = dZLo; normalLocalOut[0] = 0.0; normalLocalOut[1] = 0.0; normalLocalOut[2] = -1.0; }
                    penetrationM = minD;
                    partKindOut = b.partKind;
                    return true;
                }
            }
        }

        // 2. Check solid steel flight deck, stern transom (ramp), bow stem, and flared hull sides.
        double yPort = 0.0, yStbd = 0.0;
        if (!hullLateralSpanAtXZ(x, z, yPort, yStbd)) return false;
        if (y < yPort || y > yStbd) return false;

        const double halfLen = 0.5 * lengthM;
        const double zDeck = -deckSurfaceHeightLocalM(x, y);
        const double slp = deckSurfaceSlopePitchRad(x, y);
        const double dDeck = (z - zDeck) * std::cos(slp);
        const double dStern = x - (-halfLen);
        const double dBow = halfLen - x;
        const double dPort = y - yPort;
        const double dStbd = yStbd - y;

        double minD = dDeck;
        normalLocalOut[0] = -std::sin(slp);
        normalLocalOut[1] = 0.0;
        normalLocalOut[2] = -std::cos(slp);
        partKindOut = 0u; // Flight deck top surface

        if (dStern < minD) {
            minD = dStern;
            if (dDeck < 0.85) {
                // Beveled 35-deg stern rounddown lip (ramp edge): oblique upward-aft normal so shallow ramp-lip
                // strikes shear gear and deflect forward-up onto the flight deck (matching real ramp strikes).
                normalLocalOut[0] = -0.57357643635; normalLocalOut[1] = 0.0; normalLocalOut[2] = -0.81915204428;
            } else {
                normalLocalOut[0] = -1.0; normalLocalOut[1] = 0.0; normalLocalOut[2] = 0.0;
            }
            partKindOut = 3u; // Stern transom / ramp strike!
        }
        if (dBow < minD) {
            minD = dBow;
            normalLocalOut[0] = +1.0; normalLocalOut[1] = 0.0; normalLocalOut[2] = 0.0;
            partKindOut = 3u; // Bow stem strike
        }
        if (dPort < minD) {
            minD = dPort;
            normalLocalOut[0] = 0.0; normalLocalOut[1] = -1.0; normalLocalOut[2] = 0.0;
            partKindOut = 3u; // Port hull/sponson side wall
        }
        if (dStbd < minD) {
            minD = dStbd;
            normalLocalOut[0] = 0.0; normalLocalOut[1] = +1.0; normalLocalOut[2] = 0.0;
            partKindOut = 3u; // Starboard hull/sponson side wall
        }
        penetrationM = minD;
        return true;
    }
};

/// Build factually accurate flight-deck geometry for any operational USN or PLAN carrier class.
inline CarrierGeometry makeCarrierGeometry(CarrierClass cls) noexcept {
    CarrierGeometry g{};
    g.carrierClass = cls;
    switch (cls) {
    case CarrierClass::NimitzCvn68:
        g.launchSystem = LaunchSystemKind::SteamCatapult;
        g.lengthM = 332.8;
        g.waterlineLengthM = 317.0;
        g.flightDeckWidthM = 76.8;
        g.hullWaterlineWidthM = 40.8;
        g.deckHeightMslM = 20.1;
        g.angledDeckDeg = -9.15;
        g.angledDeckLengthM = 238.0;
        g.angledDeckWidthM = 26.5;
        g.rampStartXM = -166.4;
        g.rampStartYM = 1.5;
        g.wireCenterFromRampM = 55.0;
        g.wireSpacingM = 12.2;
        g.wireHalfSpanM = 15.0;
        g.catapultStrokeM = 94.5;
        g.glideslopeDeg = 3.5;
        g.targetWireIndex = 2.0; // Wire #3 (61.1 m)
        g.catapultCount = 4;
        g.stobarSpotCount = 0;
        g.wireCount = 4;
        g.elevatorCount = 4;
        g.jbdCount = 4;
        g.skiJumpStartXM = 0.0;
        g.skiJumpLengthM = 0.0;
        g.skiJumpExitAngleDeg = 0.0;
        g.maxLaunchEnergyJ = 95.0e6;
        break;
    case CarrierClass::NimitzReaganCvn76:
        g = makeCarrierGeometry(CarrierClass::NimitzCvn68);
        g.carrierClass = CarrierClass::NimitzReaganCvn76;
        g.wireCount = 3;         // CVN-76 / CVN-77 3-wire Mk 7 Mod 3
        g.targetWireIndex = 1.0; // Wire #2 center wire (55.0 m)
        break;
    case CarrierClass::FordCvn78:
        g.launchSystem = LaunchSystemKind::EmalsCatapult;
        g.lengthM = 337.0;
        g.waterlineLengthM = 317.0;
        g.flightDeckWidthM = 78.0;
        g.hullWaterlineWidthM = 41.0;
        g.deckHeightMslM = 20.1;
        g.angledDeckDeg = -9.0;
        g.angledDeckLengthM = 242.0;
        g.angledDeckWidthM = 27.0;
        g.rampStartXM = -168.5;
        g.rampStartYM = 1.5;
        g.wireCenterFromRampM = 55.0;
        g.wireSpacingM = 12.2;
        g.wireHalfSpanM = 15.0;
        g.catapultStrokeM = 91.4; // 300 ft active EMALS LIM power stroke
        g.glideslopeDeg = 3.5;
        g.targetWireIndex = 1.0; // 3-wire AAG target Wire #2 (55.0 m)
        g.catapultCount = 4;
        g.stobarSpotCount = 0;
        g.wireCount = 3;         // 3x AAG wires
        g.elevatorCount = 3;     // 2 stbd fwd + 1 port aft (0 stbd aft)
        g.jbdCount = 4;
        g.skiJumpStartXM = 0.0;
        g.skiJumpLengthM = 0.0;
        g.skiJumpExitAngleDeg = 0.0;
        g.maxLaunchEnergyJ = 122.0e6;
        break;
    case CarrierClass::Type001LiaoningCv16:
        g.launchSystem = LaunchSystemKind::StobarSkiJump;
        g.lengthM = 304.5;
        g.waterlineLengthM = 270.0;
        g.flightDeckWidthM = 75.0;
        g.hullWaterlineWidthM = 35.4;
        g.deckHeightMslM = 17.5;
        g.angledDeckDeg = -7.0;
        g.angledDeckLengthM = 205.0;
        g.angledDeckWidthM = 24.0;
        g.rampStartXM = -152.25;
        g.rampStartYM = 2.0;
        g.wireCenterFromRampM = 60.0; // 4 wires at 42, 54, 66, 78 m
        g.wireSpacingM = 12.0;
        g.wireHalfSpanM = 14.0;
        g.catapultStrokeM = 0.0;
        g.glideslopeDeg = 3.5;
        g.targetWireIndex = 2.0; // Wire #3 (66.0 m)
        g.catapultCount = 0;
        g.stobarSpotCount = 3;   // C1 (105 m), C2 (105 m), C3 (195 m)
        g.wireCount = 4;
        g.elevatorCount = 2;     // 2 starboard elevators
        g.jbdCount = 3;
        g.skiJumpLengthM = 54.0;
        g.skiJumpStartXM = 0.5 * g.lengthM - g.skiJumpLengthM; // +98.25 m .. +152.25 m
        g.skiJumpExitAngleDeg = 14.0;
        g.maxLaunchEnergyJ = 0.0;
        break;
    case CarrierClass::Type002ShandongCv17:
        g = makeCarrierGeometry(CarrierClass::Type001LiaoningCv16);
        g.carrierClass = CarrierClass::Type002ShandongCv17;
        g.lengthM = 308.0;
        g.waterlineLengthM = 272.0;
        g.angledDeckLengthM = 208.0;
        g.angledDeckWidthM = 24.5;
        g.rampStartXM = -154.0;
        g.skiJumpLengthM = 54.0;
        g.skiJumpStartXM = 0.5 * g.lengthM - g.skiJumpLengthM; // +100.0 m .. +154.0 m
        g.skiJumpExitAngleDeg = 12.0; // Optimized 12.0 deg bow ski-jump ramp
        break;
    case CarrierClass::Type003FujianCv18:
        g.launchSystem = LaunchSystemKind::EmalsCatapult;
        g.lengthM = 316.0;
        g.waterlineLengthM = 300.0;
        g.flightDeckWidthM = 76.5;
        g.hullWaterlineWidthM = 39.5;
        g.deckHeightMslM = 19.2;
        g.angledDeckDeg = -8.5;
        g.angledDeckLengthM = 224.0;
        g.angledDeckWidthM = 25.5;
        g.rampStartXM = -158.0;
        g.rampStartYM = 2.0;
        g.wireCenterFromRampM = 58.0; // 4 EM wires at 40, 52, 64, 76 m
        g.wireSpacingM = 12.0;
        g.wireHalfSpanM = 14.5;
        g.catapultStrokeM = 96.0;
        g.glideslopeDeg = 3.5;
        g.targetWireIndex = 2.0; // Wire #3 (64.0 m)
        g.catapultCount = 3;     // EXACTLY 3 EMALS (2 bow + 1 angled waist)
        g.stobarSpotCount = 0;
        g.wireCount = 4;         // 4 electromagnetic arresting wires
        g.elevatorCount = 2;     // 2 large starboard elevators
        g.jbdCount = 3;
        g.skiJumpStartXM = 0.0;
        g.skiJumpLengthM = 0.0;
        g.skiJumpExitAngleDeg = 0.0;
        g.maxLaunchEnergyJ = 120.0e6;
        break;
    }
    return g;
}

/// Resolve a USN or PLAN carrier hull number or class token into CarrierClass.
/// Accepts CVN-68..CVN-79, CV-16..CV-18, 001..003, nimitz, reagan, bush, ford, kennedy, liaoning, shandong, fujian.
inline bool tryResolveCarrierClass(std::string_view hullOrClass, CarrierClass& outClass) noexcept {
    std::string norm;
    norm.reserve(hullOrClass.size());
    for (char ch : hullOrClass) {
        const unsigned char uc = static_cast<unsigned char>(ch);
        if (std::isalnum(uc)) norm.push_back(static_cast<char>(std::tolower(uc)));
    }
    if (norm.empty()) return false;

    auto contains = [&](std::string_view tok) { return norm.find(tok) != std::string::npos; };
    if (contains("liaoning") || contains("cv16") || norm == "16" || norm == "001" || contains("type001") || contains("kuznetsov")) {
        outClass = CarrierClass::Type001LiaoningCv16;
        return true;
    }
    if (contains("shandong") || contains("cv17") || norm == "17" || norm == "002" || contains("type002")) {
        outClass = CarrierClass::Type002ShandongCv17;
        return true;
    }
    if (contains("fujian") || contains("cv18") || norm == "18" || norm == "003" || contains("type003")) {
        outClass = CarrierClass::Type003FujianCv18;
        return true;
    }
    if (contains("ford") || contains("kennedy") || contains("cvn78") || contains("cvn79") ||
        contains("cvn80") || contains("cvn81") || norm == "78" || norm == "79") {
        outClass = CarrierClass::FordCvn78;
        return true;
    }
    if (contains("reagan") || contains("bush") || contains("cvn76") || contains("cvn77") ||
        norm == "76" || norm == "77") {
        outClass = CarrierClass::NimitzReaganCvn76;
        return true;
    }
    if (contains("nimitz") || contains("eisenhower") || contains("vinson") || contains("roosevelt") ||
        contains("lincoln") || contains("washington") || contains("stennis") || contains("truman") ||
        contains("cvn68") || contains("cvn69") || contains("cvn70") || contains("cvn71") ||
        contains("cvn72") || contains("cvn73") || contains("cvn74") || contains("cvn75") ||
        norm == "68" || norm == "69" || norm == "70" || norm == "71" ||
        norm == "72" || norm == "73" || norm == "74" || norm == "75") {
        outClass = CarrierClass::NimitzCvn68;
        return true;
    }
    return false;
}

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

/// Build a CarrierSpec preset for any operational USN or PLAN hull or class identifier
/// (CVN-68..CVN-79, CV-16..CV-18, 001..003, nimitz, reagan, bush, ford, liaoning, shandong, fujian).
inline CarrierSpec makeCarrierPreset(std::string_view hullOrClass) {
    CarrierSpec spec{};
    CarrierClass cls = CarrierClass::NimitzCvn68;
    const bool known = tryResolveCarrierClass(hullOrClass, cls);
    spec.geometry = makeCarrierGeometry(cls);

    // Canonicalize hull designation if caller passed a class alias, or preserve explicit hull number (e.g. CVN-72).
    std::string norm;
    norm.reserve(hullOrClass.size());
    for (char ch : hullOrClass) {
        const unsigned char uc = static_cast<unsigned char>(ch);
        if (std::isalnum(uc)) norm.push_back(static_cast<char>(std::toupper(uc)));
    }
    if (norm.size() >= 5 && norm.rfind("CVN", 0) == 0 && std::isdigit(static_cast<unsigned char>(norm[3]))) {
        spec.name = "CVN-" + norm.substr(3);
    } else if (norm.size() >= 4 && norm.rfind("CV", 0) == 0 && std::isdigit(static_cast<unsigned char>(norm[2]))) {
        spec.name = "CV-" + norm.substr(2);
    } else if (known) {
        switch (cls) {
        case CarrierClass::NimitzCvn68: spec.name = "CVN-68"; break;
        case CarrierClass::NimitzReaganCvn76: spec.name = "CVN-76"; break;
        case CarrierClass::FordCvn78: spec.name = "CVN-78"; break;
        case CarrierClass::Type001LiaoningCv16: spec.name = "CV-16"; break;
        case CarrierClass::Type002ShandongCv17: spec.name = "CV-17"; break;
        case CarrierClass::Type003FujianCv18: spec.name = "CV-18"; break;
        }
    } else if (!hullOrClass.empty()) {
        spec.name = std::string(hullOrClass);
    } else {
        spec.name = "CVN-68";
    }

    // Stable deterministic seed per hull name
    std::uint64_t h = 0xCBF29CE484222325ull;
    for (char c : spec.name) {
        h ^= static_cast<std::uint64_t>(static_cast<unsigned char>(c));
        h *= 0x100000001B3ull;
    }
    spec.seed = h ? h : 0x43564E3738ull;
    return spec;
}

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

    // Additive 6-DOF hydrodynamic propulsion, maneuvering & environment telemetry (appended at end)
    double commandedHeadingRad = 0.0;    ///< helm autopilot ordered course (rad)
    double commandedSpeedMs = 0.0;       ///< engine-order telegraph target speed (m/s)
    double rudderAngleRad = 0.0;         ///< live twin/single rudder deflection (+starboard turn, rad)
    double yawRateRadS = 0.0;            ///< hydrodynamic turning yaw rate (rad/s)
    double turnHeelRad = 0.0;            ///< steady hydrodynamic outward turn + wind heel (rad)
    double shaftPowerFraction = 0.0;     ///< live propulsion shaft power fraction (0..1)
    double displacementTonnes = 100000.0;///< ship full-load displacement (metric tonnes)
    double windOverDeckHeadMs = 0.0;     ///< live axial headwind over flight deck (m/s, +down bow)
    double windOverDeckCrossMs = 0.0;    ///< live crosswind over flight deck (m/s, +from starboard)
    double ambientWindSpeedMs = 0.0;     ///< coupled world ambient wind speed (m/s)
    double ambientWindFromDeg = 0.0;     ///< coupled world ambient wind FROM direction (deg true)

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
    // Additive 6-DOF moving-surface kinematics
    double deckAngularVelEcefRadS[3] = {0.0, 0.0, 0.0}; ///< carrier angular velocity in ECEF (rad/s)
    double deckSlopePitchRad = 0.0;       ///< local longitudinal ski-jump pitch slope (+upward toward bow, rad)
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

    // Solve for the exact deck surface point (x, y, z_deck(x, y)) directly beneath (dN, dE).
    // R * [x, y, z_d]^T = [dN, dE, dD]^T -> 2x2 linear solve (fixed-point iterated for curved ski-jump ramp).
    const double* R = st.rotationShipToNed;
    const double det = R[0] * R[4] - R[1] * R[3];
    if (std::abs(det) <= 1e-6) return out;
    double zd = -st.geometry.deckHeightMslM;
    double xDeck = 0.0, yDeck = 0.0;
    const int iters = st.geometry.hasSkiJump() ? 3 : 1;
    for (int it = 0; it < iters; ++it) {
        const double rhs0 = dN - R[2] * zd;
        const double rhs1 = dE - R[5] * zd;
        xDeck = (R[4] * rhs0 - R[1] * rhs1) / det;
        yDeck = (-R[3] * rhs0 + R[0] * rhs1) / det;
        if (st.geometry.hasSkiJump()) {
            zd = -st.geometry.deckSurfaceHeightLocalM(xDeck, yDeck);
        }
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

    // Exact 3-D upward deck surface normal including ship 6-DOF roll/pitch AND curved ski-jump ramp slope.
    const double slopePitchRad = st.geometry.deckSurfaceSlopePitchRad(xDeck, yDeck);
    out.deckSlopePitchRad = slopePitchRad;
    const double nLocal[3] = {-std::sin(slopePitchRad), 0.0, -std::cos(slopePitchRad)};
    mulMat3Vec(R, nLocal, out.deckNormalNed);
    mulMat3Vec(st.rotationShipToEcef, nLocal, out.deckNormalEcef);

    // Local moving-deck velocity at (xDeck, yDeck, zd) and carrier angular velocity in ECEF
    const double deckPtLocal[3] = {xDeck, yDeck, zd};
    shipPointVelocityNed(st, deckPtLocal, out.deckVelocityNedMs);
    double rotVelShip[3];
    cross3(st.angularRateShipRadS, deckPtLocal, rotVelShip);
    double rotVelEcef[3];
    mulMat3Vec(st.rotationShipToEcef, rotVelShip, rotVelEcef);
    out.deckVelocityEcefMs[0] = st.velocityEcefMs[0] + rotVelEcef[0];
    out.deckVelocityEcefMs[1] = st.velocityEcefMs[1] + rotVelEcef[1];
    out.deckVelocityEcefMs[2] = st.velocityEcefMs[2] + rotVelEcef[2];
    mulMat3Vec(st.rotationShipToEcef, st.angularRateShipRadS, out.deckAngularVelEcefRadS);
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
    // Additive launch mechanics telemetry
    LaunchSystemKind launchSystem = LaunchSystemKind::SteamCatapult;
    bool wheelChocksEngaged = false;  ///< STOBAR retractable hydraulic wheel-chock holdbacks active
    double holdbackTensionN = 0.0;    ///< mechanical holdback bar / chock restraining force (N)
};

} // namespace fsim::effects

namespace fsim {
using effects::ArrestPhase;
using effects::CarrierClass;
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
using effects::LaunchSystemKind;
using effects::makeCarrierGeometry;
using effects::makeCarrierPreset;
using effects::tryResolveCarrierClass;
} // namespace fsim
