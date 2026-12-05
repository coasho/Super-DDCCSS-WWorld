#pragma once

// A-GRA Release Envelope & Vehicle Stores Status (Rule R9: ReleasableStores):
//  - fsim.command/release_envelope: dynamic Mach / qbar / Nz / alpha / beta / roll / pitch / AGL / WOW envelope check
//  - fsim.stores: VI stores station inventory, aggregate mass/drag/asymmetry query, and envelope-gated release

#include "fsim/Capability.h"
#include "fsim/VehicleProfile.h"
#include "fsim/VehicleState.h"

#include <cstdint>
#include <string>
#include <vector>

namespace fsim::control {

class WorldView;

enum class StoreReleaseCategory : std::uint8_t {
    AirToAirMissile = 0,
    AirToGroundBomb = 1,
    CruiseMissile = 2,
    FuelTankJettison = 3,
    Countermeasure = 4,
    Custom = 5
};

const char* storeReleaseCategoryName(StoreReleaseCategory cat) noexcept;

/// Violation flags reported by evaluateReleaseEnvelope (fsim.command/release_envelope).
enum ReleaseEnvelopeViolation : std::uint32_t {
    kRelViolationNone = 0u,
    kRelViolationNotSupportedR9 = 1u << 0,
    kRelViolationWeightOnWheels = 1u << 1,
    kRelViolationMachLow = 1u << 2,
    kRelViolationMachHigh = 1u << 3,
    kRelViolationQbarLow = 1u << 4,
    kRelViolationQbarHigh = 1u << 5,
    kRelViolationNzLow = 1u << 6,
    kRelViolationNzHigh = 1u << 7,
    kRelViolationAlphaLow = 1u << 8,
    kRelViolationAlphaHigh = 1u << 9,
    kRelViolationBetaHigh = 1u << 10,
    kRelViolationRollHigh = 1u << 11,
    kRelViolationPitchOutOfRange = 1u << 12,
    kRelViolationAglLow = 1u << 13,
    kRelViolationStoreUnavailable = 1u << 14,
};

/// Dynamic flight-envelope bounds for store separation/release.
struct ReleaseEnvelopeBounds {
    double machMin = 0.15;
    double machMax = 1.60;
    double qbarMinPa = 1500.0;
    double qbarMaxPa = 75000.0;
    double nzMinG = -0.5;
    double nzMaxG = 6.5;
    double alphaMinRad = -0.105; // -6 deg
    double alphaMaxRad = 0.349;  // +20 deg
    double betaMaxRad = 0.175;   // 10 deg
    double rollMaxRad = 1.5708;  // 90 deg
    double pitchMinRad = -1.0472; // -60 deg
    double pitchMaxRad = 1.0472;  // +60 deg
    double minAglM = 30.0;
    bool requireAirborne = true;
};

/// Canonical physical separation bounds for standard store classes.
ReleaseEnvelopeBounds defaultReleaseEnvelope(StoreReleaseCategory category) noexcept;

/// Result of a dynamic release-envelope check (fsim.command/release_envelope).
struct ReleaseEnvelopeResult {
    bool allowed = false;
    Reason reason = Reason::None;
    Constraint primaryConstraint = Constraint::None;
    std::uint32_t violations = kRelViolationNone;
    double mach = 0.0;
    double qbarPa = 0.0;
    double nzG = 1.0;
    double alphaRad = 0.0;
    double betaRad = 0.0;
    double rollRad = 0.0;
    double pitchRad = 0.0;
    double aglM = 0.0;
    std::string summary;
};

/// Evaluate dynamic flight-envelope admissibility for store release against `state` and `profile` (R9 check).
ReleaseEnvelopeResult evaluateReleaseEnvelope(const sim::VehicleState& state,
                                              const ReleaseEnvelopeBounds& bounds,
                                              const VehicleProfile* profile = nullptr) noexcept;

// ============================================================================
// fsim.stores (VI Stores Station Inventory & Mass / Status Query)
// ============================================================================

struct StoreStationStatus {
    std::uint32_t stationId = 1;
    std::string name;
    std::string storeType;
    StoreReleaseCategory category = StoreReleaseCategory::AirToAirMissile;
    std::uint32_t quantityInitial = 1;
    std::uint32_t quantityRemaining = 1;
    double unitMassKg = 150.0;
    double rackMassKg = 25.0;
    double dragIndex = 1.0;
    double lateralArmM = 0.0; ///< + starboard, - port (for roll asymmetry)
    bool jettisonable = true;
    bool armed = true;
    bool faulted = false;
    ReleaseEnvelopeBounds envelope = defaultReleaseEnvelope(StoreReleaseCategory::AirToAirMissile);

    double currentMassKg() const noexcept {
        return static_cast<double>(quantityRemaining) * unitMassKg + rackMassKg;
    }
};

struct VehicleStoresSnapshot {
    bool supportedR9 = true;
    std::vector<StoreStationStatus> stations;
    double totalStoresMassKg = 0.0;
    double totalDragIndex = 0.0;
    double lateralAsymmetryKgM = 0.0; ///< sum(stationMass * lateralArmM)
    std::uint32_t totalReleasableCount = 0;
    std::uint32_t armedStationCount = 0;
};

struct StoreReleaseOutcome {
    bool released = false;
    std::uint32_t stationId = 0;
    std::uint32_t releasedCount = 0;
    double releasedMassKg = 0.0;
    ReleaseEnvelopeResult envelope{};
};

/// Build a VehicleStoresSnapshot from a station list and optional aircraft profile.
VehicleStoresSnapshot summarizeStores(const std::vector<StoreStationStatus>& stations,
                                      const VehicleProfile* profile = nullptr);

/// Check if a specific station can release under the current flight state and R9 applicability.
ReleaseEnvelopeResult checkStationRelease(const std::vector<StoreStationStatus>& stations,
                                          std::uint32_t stationId,
                                          const sim::VehicleState& state,
                                          const VehicleProfile* profile = nullptr);

/// Execute an envelope-checked store release from `stationId`, updating `stations` if allowed.
StoreReleaseOutcome releaseFromStation(std::vector<StoreStationStatus>& stations,
                                       std::uint32_t stationId,
                                       const sim::VehicleState& state,
                                       const VehicleProfile* profile = nullptr,
                                       std::uint32_t count = 1);

/// Thread-safe per-world / per-vehicle VI stores registry (zero-ABI-change bridge).
void setVehicleStores(const WorldView* world, std::uint32_t vehicleId,
                      std::vector<StoreStationStatus> stations);
VehicleStoresSnapshot vehicleStores(const WorldView* world, std::uint32_t vehicleId,
                                    const VehicleProfile* profile = nullptr);
StoreReleaseOutcome releaseVehicleStore(const WorldView* world, std::uint32_t vehicleId,
                                        std::uint32_t stationId, const sim::VehicleState& state,
                                        const VehicleProfile* profile = nullptr,
                                        std::uint32_t count = 1);
void clearVehicleStores(const WorldView* world, std::uint32_t vehicleId) noexcept;

} // namespace fsim::control
