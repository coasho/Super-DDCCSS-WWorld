#pragma once

// A-GRA Flight Autonomy Contingency, Fuel, Fault, Failsafe, Lost-Link & Divert Management:
//  - fsim.fa/fuel_management (monitoring, abnormal fuel-flow leak detection, joker/bingo/low-fuel & endurance alert)
//  - fsim.fault & fsim.fa/faults (subsystem fault injection/reporting + autonomous envelope degradation & response)
//  - fsim.fa/lost_link (lost-comm timeout monitor, LostComms contingency raising, LostCommPolicy execution)
//  - fsim.fa/failsafe_plan (configured failsafe route/plan activation on contingency trigger)
//  - fsim.fa/emergency_divert (nearest-airfield runway selection & divert route construction)
//  - fsim.fa/contingency_management (unified priority supervisor publishing live contingency flags to RouteBehavior)
//  - fsim.guidance.launch/emergency_divert (in-climbout emergency launch abort / immediate divert)

#include "simulation/flight_control/SafetyFa.h"
#include "fsim/Control.h"
#include "fsim/VehicleState.h"

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace fsim::control {

class LaunchBehavior;

// ============================================================================
// Per-world / per-vehicle live contingency flag registry (zero-ABI-change bridge
// for RouteBehavior conditional branches: MissionCritical / LostComms / FlightCritical)
// ============================================================================

/// Set the primary contingency level for a vehicle (thread-safe). Pass `world = nullptr` for global default lookup.
void setVehicleContingency(const WorldView* world, std::uint32_t vehicleId, Contingency level) noexcept;
/// Raise or clear an individual contingency flag bit (allows simultaneous LostComms + MissionCritical + FlightCritical).
void setVehicleContingencyFlag(const WorldView* world, std::uint32_t vehicleId, Contingency flag, bool active) noexcept;
/// Query the highest-priority active contingency for a vehicle (`Normal` if none).
Contingency vehicleContingency(const WorldView* world, std::uint32_t vehicleId) noexcept;
/// Query whether a specific contingency level is currently active on a vehicle.
bool hasVehicleContingency(const WorldView* world, std::uint32_t vehicleId, Contingency flag) noexcept;
/// Clear all contingency flags for one vehicle, or for an entire world.
void clearVehicleContingency(const WorldView* world, std::uint32_t vehicleId) noexcept;
void clearAllVehicleContingencies(const WorldView* world) noexcept;

// ============================================================================
// fsim.fault & fsim.fa/faults
// ============================================================================

enum class FaultKind : std::uint8_t {
    None = 0,
    EngineFailure = 1,
    EngineFire = 2,
    HydraulicFailure = 3,
    ElectricalFailure = 4,
    FlightControlDegraded = 5,
    SensorDegraded = 6,
    NavigationLoss = 7,
    FuelLeak = 8,
    CommsFailure = 9,
    GearFailure = 10,
    WeaponBayFault = 11
};

const char* faultKindName(FaultKind kind) noexcept;

enum class FaultSeverity : std::uint8_t {
    Advisory = 0,
    Caution = 1,
    MissionCritical = 2,
    FlightCritical = 3
};

const char* faultSeverityName(FaultSeverity severity) noexcept;

struct VehicleFault {
    std::uint32_t faultId = 0;
    FaultKind kind = FaultKind::None;
    FaultSeverity severity = FaultSeverity::Caution;
    bool active = true;
    double injectedTimeS = 0.0;
    std::string subsystem;
    double thrustScale = 1.0;        ///< 0..1 remaining thrust authority
    double maxBankScale = 1.0;       ///< 0..1 degraded bank limit scale
    double maxLoadFactorScale = 1.0; ///< 0..1 degraded G-limit scale
    std::string description;
};

enum class FaultResponseAction : std::uint8_t {
    None = 0,
    DegradeEnvelope = 1,
    ActivateFailsafe = 2,
    EmergencyDivert = 3,
    HardDitch = 4
};

struct FaultResponse {
    std::uint32_t activeFaultCount = 0;
    FaultSeverity highestSeverity = FaultSeverity::Advisory;
    Contingency contingency = Contingency::Normal;
    FaultResponseAction action = FaultResponseAction::None;
    double thrustScale = 1.0;
    double maxBankScale = 1.0;
    double maxLoadFactorScale = 1.0;
    bool inhibitStoresRelease = false;
    bool fuelLeakFaultActive = false;
    bool commsFaultActive = false;
};

/// Inject, clear, and query active faults per vehicle (fsim.fault, thread-safe).
void injectVehicleFault(const WorldView* world, std::uint32_t vehicleId, const VehicleFault& fault);
bool clearVehicleFault(const WorldView* world, std::uint32_t vehicleId, std::uint32_t faultId) noexcept;
void clearAllVehicleFaults(const WorldView* world, std::uint32_t vehicleId) noexcept;
std::vector<VehicleFault> activeVehicleFaults(const WorldView* world, std::uint32_t vehicleId);

/// Evaluate autonomous FA fault response (fsim.fa/faults).
FaultResponse evaluateFaultResponse(const std::vector<VehicleFault>& faults, bool hasReachableAirfield = true) noexcept;

// ============================================================================
// fsim.fa/fuel_management
// ============================================================================

enum class FuelAlertLevel : std::uint8_t {
    Normal = 0,
    Joker = 1,
    Bingo = 2,
    Emergency = 3,
    Starved = 4,
    AbnormalFlowLeak = 5
};

const char* fuelAlertName(FuelAlertLevel level) noexcept;

struct FuelManagementConfig {
    double jokerFuelFraction = 0.25;     ///< Mission turn-back advisory threshold (fraction of capacity)
    double bingoFuelFraction = 0.15;     ///< Mandatory RTB / divert fuel threshold
    double emergencyFuelFraction = 0.07; ///< Critical low-fuel emergency threshold
    double jokerFuelKg = std::numeric_limits<double>::quiet_NaN();
    double bingoFuelKg = std::numeric_limits<double>::quiet_NaN();
    double emergencyFuelKg = std::numeric_limits<double>::quiet_NaN();
    double minEnduranceAlertS = 300.0;   ///< Raise enduranceAlert when enduranceS < threshold
    double abnormalFlowRatio = 1.65;     ///< Measured loss > ratio * expected engine burn -> abnormal flow
    double leakThresholdKgS = 0.12;      ///< Unexplained loss above engine burn (kg/s) -> fuel leak
    double leakConfirmDurationS = 1.5;   ///< Sustained duration required to confirm leak
    double expectedNominalFlowKgS = std::numeric_limits<double>::quiet_NaN(); ///< Optional explicit expected flow
};

struct FuelManagementStatus {
    FuelAlertLevel level = FuelAlertLevel::Normal;
    bool jokerReached = false;
    bool bingoReached = false;
    bool lowFuelEmergency = false;
    bool leakDetected = false;
    bool enduranceAlert = false;
    bool recommendDivert = false;
    double fuelKg = 0.0;
    double capacityKg = 0.0;
    double fuelFraction = 1.0;
    double measuredLossRateKgS = 0.0;
    double engineBurnRateKgS = 0.0;
    double unexplainedLeakKgS = 0.0;
    double enduranceS = std::numeric_limits<double>::infinity();
    double playtimeS = std::numeric_limits<double>::quiet_NaN();
    Contingency recommendedContingency = Contingency::Normal;
};

/// Stateful fuel monitor tracking consumption, abnormal fuel-flow leaks, joker/bingo/emergency thresholds.
class FuelMonitor {
public:
    void reset() noexcept;

    FuelManagementStatus update(const sim::VehicleState& state, const NavigationReport& nav,
                                double simTimeS, double dt, const FuelManagementConfig& cfg = {}) noexcept;

    const FuelManagementStatus& lastStatus() const noexcept { return last_; }

private:
    bool initialized_ = false;
    double prevFuelKg_ = 0.0;
    double prevTimeS_ = 0.0;
    double smoothedLossKgS_ = 0.0;
    double baselineBurnKgS_ = 0.0;
    double leakAccumS_ = 0.0;
    FuelManagementStatus last_{};
};

// ============================================================================
// fsim.fa/lost_link
// ============================================================================

enum class LostLinkState : std::uint8_t {
    Connected = 0,
    Degraded = 1,
    LostLink = 2
};

struct LostLinkStatus {
    LostLinkState state = LostLinkState::Connected;
    bool active = false;
    double lastHeartbeatS = 0.0;
    double elapsedWithoutLinkS = 0.0;
    LostCommPolicy executedPolicy = LostCommPolicy::ContinueMission;
    Contingency contingency = Contingency::Normal;
    bool hasActionCommand = false;
    Command actionCommand{};
    std::vector<Waypoint> actionWaypoints;
};

class LostLinkMonitor {
public:
    void reset(double initialSimTimeS = 0.0) noexcept;
    void recordHeartbeat(double simTimeS) noexcept;

    LostLinkStatus update(const sim::VehicleState& state, double simTimeS,
                          const LostCommSetting& setting, bool linkAvailable = true);

    const LostLinkStatus& lastStatus() const noexcept { return last_; }

private:
    double lastHeartbeatS_ = 0.0;
    bool initialized_ = false;
    LostLinkStatus last_{};
};

// ============================================================================
// fsim.fa/emergency_divert
// ============================================================================

struct DivertAirfieldCandidate {
    AirfieldId airfieldId = 0;
    RunwayId runwayId = 0;
    std::string icao;
    double latitudeRad = 0.0;
    double longitudeRad = 0.0;
    double elevationM = 0.0;
    double runwayHeadingRad = 0.0;
    double runwayLengthM = 0.0;
    double distanceM = 0.0;
    double bearingRad = 0.0;
    double estimatedFuelKg = 0.0;
    bool reachable = false;
};

struct EmergencyDivertPlan {
    bool valid = false;
    DivertAirfieldCandidate target{};
    RouteCommand routeCommand{};
    std::vector<Waypoint> waypoints;
    VelocityCommand immediateSteer{};
};

/// Select the nearest viable divert airfield/runway from loaded airfields.
bool selectEmergencyDivertAirfield(const sim::VehicleState& state,
                                   const std::vector<Airfield>& airfields,
                                   DivertAirfieldCandidate& out,
                                   double minRunwayLengthM = 800.0,
                                   double availableFuelKg = std::numeric_limits<double>::infinity(),
                                   double fuelBurnKgPerM = 0.0) noexcept;

/// Build an executable divert route and immediate heading/speed steer command to `target`.
EmergencyDivertPlan buildEmergencyDivertRoute(const sim::VehicleState& state,
                                              const DivertAirfieldCandidate& target,
                                              double cruiseSpeedMs = kHold);

// ============================================================================
// fsim.fa/failsafe_plan
// ============================================================================

struct FailsafePlanConfig {
    PlanId planId = 0;
    bool triggerOnFlightCritical = true;
    bool triggerOnLostComms = true;
    bool triggerOnMissionCritical = false;
    RoutePlan inlineFallbackPlan{}; ///< Used directly when no stored PlanId is active
    bool hasInlineFallback = false;
};

struct FailsafePlanStatus {
    bool configured = false;
    bool activated = false;
    PlanId activePlanId = 0;
    Contingency triggerContingency = Contingency::Normal;
    double activationTimeS = std::numeric_limits<double>::quiet_NaN();
    RouteCommand routeCommand{};
    std::vector<Waypoint> waypoints;
};

/// Evaluate whether the configured failsafe plan should activate for `contingency`.
FailsafePlanStatus evaluateFailsafePlan(const FailsafePlanConfig& cfg, Contingency contingency,
                                        double simTimeS, bool alreadyActivated = false);

// ============================================================================
// fsim.fa/contingency_management (Unified FA Contingency Supervisor)
// ============================================================================

enum class ContingencyAction : std::uint8_t {
    None = 0,
    DegradeEnvelope = 1,
    LostLinkProcedure = 2,
    ActivateFailsafePlan = 3,
    EmergencyDivert = 4,
    HardDitch = 5
};

const char* contingencyActionName(ContingencyAction action) noexcept;

struct ContingencySnapshot {
    Contingency level = Contingency::Normal;
    ContingencyAction action = ContingencyAction::None;
    FuelManagementStatus fuel{};
    LostLinkStatus lostLink{};
    FaultResponse faults{};
    FailsafePlanStatus failsafe{};
    EmergencyDivertPlan divert{};
    bool hasRouteOverride = false;
    RouteCommand routeCommand{};
    std::vector<Waypoint> routeWaypoints;
    bool hasCommandOverride = false;
    Command commandOverride{};
};

class ContingencySupervisor {
public:
    FuelManagementConfig fuelConfig{};
    LostCommSetting lostCommSetting{};
    FailsafePlanConfig failsafeConfig{};
    double minDivertRunwayLengthM = 800.0;
    bool publishToRegistry = true;

    void reset(double initialSimTimeS = 0.0) noexcept;
    void recordHeartbeat(double simTimeS) noexcept { lostLink_.recordHeartbeat(simTimeS); }

    /// Evaluate fuel, lost-link, active faults, failsafe plan, and emergency divert in one unified pass.
    ContingencySnapshot update(const WorldView* world, std::uint32_t vehicleId,
                               const sim::VehicleState& state, const NavigationReport& nav,
                               const std::vector<Airfield>& airfields,
                               double simTimeS, double dt, bool linkAvailable = true);

    const ContingencySnapshot& lastSnapshot() const noexcept { return last_; }

private:
    FuelMonitor fuel_{};
    LostLinkMonitor lostLink_{};
    bool failsafeLatched_ = false;
    ContingencySnapshot last_{};
};

// ============================================================================
// fsim.guidance.launch/emergency_divert (Zero-ABI-change LaunchBehavior hooks)
// ============================================================================

struct LaunchDivertTarget {
    bool active = false;
    AirfieldId airfieldId = 0;
    RunwayId runwayId = 0;
    double latitudeRad = 0.0;
    double longitudeRad = 0.0;
    double altitudeMslM = 600.0;
    double courseRad = 0.0;
    double speedMs = 110.0;
};

/// Command an immediate emergency launch divert for a vehicle currently executing a launch (thread-safe).
void triggerLaunchEmergencyDivert(const WorldView* world, std::uint32_t vehicleId,
                                  const LaunchDivertTarget& target) noexcept;
bool launchEmergencyDivertTarget(const WorldView* world, std::uint32_t vehicleId,
                                 LaunchDivertTarget& out) noexcept;
void clearLaunchEmergencyDivert(const WorldView* world, std::uint32_t vehicleId) noexcept;

namespace detail {

void attachLaunchDivert(const LaunchBehavior* owner, const ControlContext& ctx,
                        const BehaviorCommand& command);
bool hasLaunchDivert(const LaunchBehavior* owner) noexcept;
bool updateLaunchDivert(const LaunchBehavior* owner, const ControlContext& ctx,
                        double startLat, double startLon, double courseRad,
                        Command& out);
bool finishedLaunchDivert(const LaunchBehavior* owner) noexcept;
bool progressLaunchDivert(const LaunchBehavior* owner, ActivityProgress& out) noexcept;
void releaseLaunchDivert(const LaunchBehavior* owner) noexcept;

} // namespace detail

} // namespace fsim::control
