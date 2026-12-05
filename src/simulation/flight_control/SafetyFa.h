#pragma once

// A-GRA Flight Autonomy Safety Functions & Vehicle Settings:
//  - fsim.fa/geofence: keep-in / keep-out polygonal & cylindrical boundaries with turnback
//  - fsim.fa/terrain_avoidance: AGCAS forward pull-up arc projection & wings-level fly-up
//  - fsim.fa/collision_avoidance: 3-D CPA detection + vertical & lateral right-of-way escape
//  - fsim.setting/{lights,transponder,rf_transmit,iff,lost_comm}

#include "fsim/Control.h"
#include "fsim/GroundProvider.h"
#include "fsim/VehicleState.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace fsim::control {

// ============================================================================
// fsim.fa/geofence
// ============================================================================

enum class GeofenceKind : std::uint8_t {
    KeepIn = 0,
    KeepOut = 1
};

enum class GeofenceShape : std::uint8_t {
    Cylinder = 0,
    Polygon = 1
};

struct GeoVertex {
    double latitudeRad = 0.0;
    double longitudeRad = 0.0;
};

struct GeofenceZone {
    std::uint32_t id = 1;
    GeofenceKind kind = GeofenceKind::KeepIn;
    GeofenceShape shape = GeofenceShape::Cylinder;
    double centerLatRad = 0.0;
    double centerLonRad = 0.0;
    double radiusM = 10000.0;
    std::vector<GeoVertex> vertices;
    double minAltitudeMslM = -1e9;
    double maxAltitudeMslM = 1e9;
    double bufferM = 150.0; ///< standoff turnback margin before hard boundary
};

struct GeofenceConfig {
    std::vector<GeofenceZone> zones;
    double turnBankLimitRad = 35.0 * (3.14159265358979323846 / 180.0);
    double lookaheadScale = 1.25;
    double maxVerticalSpeedMs = 15.0;
};

struct GeofenceStatus {
    bool active = false;         ///< turnback or altitude-clamping intervention engaged
    bool breached = false;       ///< aircraft currently outside KeepIn or inside KeepOut
    std::uint32_t zoneId = 0;
    GeofenceKind triggeredKind = GeofenceKind::KeepIn;
    double signedMarginM = 1e9;  ///< + safe margin, - breach depth
    double escapeHeadingRad = 0.0;
    double escapeVerticalSpeedMs = 0.0;
    VelocityCommand safeCommand{};
};

/// Evaluate all configured KeepIn / KeepOut geofences and compute boundary turnback command.
GeofenceStatus evaluateGeofence(const sim::VehicleState& state, const GeofenceConfig& cfg,
                                const VelocityCommand* nominal = nullptr) noexcept;

// ============================================================================
// fsim.fa/terrain_avoidance (AGCAS — Automatic Ground Collision Avoidance)
// ============================================================================

struct AgcasConfig {
    double minClearanceAglM = 45.0;    ///< protected terrain floor clearance (m)
    double pullUpLoadFactorG = 5.0;    ///< target AGCAS fly-up load factor (g)
    double maxLoadFactorG = 7.5;       ///< airframe G cap
    double rollRateRadS = 2.2;         ///< wings-level recovery roll rate (rad/s)
    double reactionDelayS = 1.15;      ///< detection + actuator / G-onset lag margin (s)
    double horizonS = 10.0;            ///< forward trajectory scan horizon (s)
    double sampleStepS = 0.25;         ///< trajectory scan integration step (s)
    double releaseClimbRad = 6.0 * (3.14159265358979323846 / 180.0);
    double releaseMarginAglM = 35.0;
    double minAirspeedMs = 25.0;
};

struct AgcasStatus {
    bool active = false;
    bool rollingWingsLevel = false;
    double currentTerrainMslM = 0.0;
    double currentAglM = 0.0;
    double minPredictedClearanceM = 1e9;
    double timeToMinClearanceS = 0.0;
    AccelerationCommand accelCommand{};
    AttitudeCommand attitudeCommand{};
};

using TerrainElevationFn = std::function<double(double latRad, double lonRad)>;

/// Evaluate AGCAS trajectory prediction against terrain and compute wings-level high-G pull-up.
AgcasStatus evaluateTerrainAvoidance(const sim::VehicleState& state, const AgcasConfig& cfg,
                                     const TerrainElevationFn& terrainFn, bool previouslyActive = false) noexcept;

/// Convenience overload using a GroundProvider (defaults to flat sea level 0 m if null).
AgcasStatus evaluateTerrainAvoidance(const sim::VehicleState& state, const AgcasConfig& cfg,
                                     const sim::GroundProvider* ground, bool previouslyActive = false) noexcept;

// ============================================================================
// fsim.fa/collision_avoidance (3-D CPA Detection + Escape Maneuver)
// ============================================================================

struct TrafficTarget {
    std::uint32_t id = 0;
    sim::VehicleState state{};
};

struct CollisionAvoidanceConfig {
    double horizontalSepM = 350.0;     ///< protected horizontal separation cylinder (m)
    double verticalSepM = 100.0;       ///< protected vertical separation half-height (m)
    double lookaheadS = 25.0;          ///< CPA conflict detection horizon (s)
    double escapeTurnRad = 35.0 * (3.14159265358979323846 / 180.0);
    double escapeVerticalSpeedMs = 15.0;
    double minTerrainAglM = 120.0;
};

struct CollisionAvoidanceStatus {
    bool active = false;
    std::uint32_t intruderId = 0;
    double timeToCpaS = 0.0;
    double cpaHorizontalM = 1e9;
    double cpaVerticalM = 1e9;
    double currentRangeM = 1e9;
    double commandedHeadingRad = 0.0;
    double commandedVerticalSpeedMs = 0.0;
    VelocityCommand safeCommand{};
};

/// Detect imminent 3-D CPA conflicts and compute complementary vertical + right-of-way lateral escape.
CollisionAvoidanceStatus evaluateCollisionAvoidance(std::uint32_t ownId, const sim::VehicleState& own,
                                                    const std::vector<TrafficTarget>& traffic,
                                                    const CollisionAvoidanceConfig& cfg) noexcept;

// ============================================================================
// Unified Flight-Autonomy Safety Supervisor (AGCAS > Collision > Geofence)
// ============================================================================

struct SafetyIntervention {
    bool intervened = false;
    bool agcasActive = false;
    bool collisionActive = false;
    bool geofenceActive = false;
    AgcasStatus agcas{};
    CollisionAvoidanceStatus collision{};
    GeofenceStatus geofence{};
    Command output{};
};

class SafetySupervisor {
public:
    AgcasConfig agcas{};
    GeofenceConfig geofence{};
    CollisionAvoidanceConfig collision{};
    bool enableAgcas = true;
    bool enableCollisionAvoidance = true;
    bool enableGeofence = true;

    void reset() noexcept { agcasLatched_ = false; }

    /// Filter a nominal flight command through AGCAS > Collision Avoidance > Geofence.
    SafetyIntervention filter(std::uint32_t ownId, const sim::VehicleState& state,
                              const Command& nominal, const std::vector<TrafficTarget>& traffic,
                              const TerrainElevationFn& terrainFn) noexcept;

private:
    bool agcasLatched_ = false;
};

// ============================================================================
// fsim.setting/{lights,transponder,rf_transmit,iff,lost_comm}
// ============================================================================

struct LightsSetting {
    bool navigation = true;
    bool antiCollisionStrobe = true;
    bool landing = false;
    bool taxi = false;
    double formationIntensity01 = 0.0; ///< 0..1 dimmable slime/formation strips
    bool covertIrOnly = false;         ///< NVG/IR-only lighting (suppresses visible emitters)
};

enum class TransponderMode : std::uint8_t {
    Off = 0,
    Standby = 1,
    ModeA = 2,
    ModeC = 3,
    ModeS = 4
};

struct TransponderSetting {
    TransponderMode mode = TransponderMode::ModeC;
    std::uint16_t squawkOctal = 2000; ///< 4 octal digits encoded as decimal 0000..7777 (e.g. 7700)
    bool identActive = false;

    bool squawkValid() const noexcept;
};

enum class EmconLevel : std::uint8_t {
    Unrestricted = 0,
    Reduced = 1,
    ReceiveOnly = 2,
    Silent = 3
};

struct RfTransmitSetting {
    EmconLevel emcon = EmconLevel::Unrestricted;
    bool radarTx = true;
    bool datalinkTx = true;
    bool commsTx = true;
    bool ecmTx = false;

    bool radarAllowed() const noexcept;
    bool datalinkAllowed() const noexcept;
    bool commsAllowed() const noexcept;
    bool ecmAllowed() const noexcept;
};

struct IffSetting {
    std::uint16_t mode1Code = 0;      ///< 2 octal digits (00..73)
    std::uint16_t mode2Code = 0;      ///< 4 octal digits (0000..7777)
    std::uint16_t mode3ACode = 2000;  ///< 4 octal digits (0000..7777)
    bool mode4CryptoLoaded = false;
    bool mode5Enabled = false;
    bool replyEnabled = true;
    bool inhibitUnderEmcon = true;

    bool effectiveReply(const RfTransmitSetting& rf) const noexcept;
};

enum class LostCommPolicy : std::uint8_t {
    ContinueMission = 0,
    HoldAndWait = 1,
    ReturnToBase = 2,
    ClimbAndLoiter = 3,
    CarrierDelta = 4
};

struct LostCommSetting {
    LostCommPolicy policy = LostCommPolicy::ReturnToBase;
    double timeoutS = 60.0;           ///< seconds without link before lost-comm triggers
    double returnLatRad = 0.0;
    double returnLonRad = 0.0;
    double failsafeAltitudeMslM = 1500.0;
    double failsafeSpeedMs = 135.0;

    bool isTriggered(double lastContactSimTimeS, double currentSimTimeS) const noexcept {
        return timeoutS > 0.0 && currentSimTimeS >= lastContactSimTimeS + timeoutS;
    }
};

struct VehicleSettings {
    LightsSetting lights{};
    TransponderSetting transponder{};
    RfTransmitSetting rfTransmit{};
    IffSetting iff{};
    LostCommSetting lostComm{};
};

/// Validate all vehicle settings (octal squawk/IFF codes, intensity bounds, positive timeouts).
bool validateVehicleSettings(const VehicleSettings& s, std::string* errorOut = nullptr);

} // namespace fsim::control
