#pragma once

// A-GRA Formation Capabilities:
//  - fsim.guidance.formation/templates (FingerFour, CombatSpread, EchelonRight, EchelonLeft, Wedge, Trail, Wall)
//  - fsim.guidance.formation/anchor (leader vehicle OR moving virtual anchor point)
//  - fsim.guidance.formation/keep_in_zone (per-slot box tolerances & bounded rejoin speed boost)
//  - fsim.guidance.formation/package (multi-element flight package & automatic lead succession)
//  - fsim.fa/tight_formation (precision close-formation & aerial-refueling pre-contact / contact station-keeping)

#include "fsim/Control.h"
#include "fsim/VehicleState.h"

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace fsim::control {

enum class FormationTemplate : std::uint8_t {
    Custom = 0,
    FingerFour = 1,
    CombatSpread = 2,
    EchelonRight = 3,
    EchelonLeft = 4,
    Wedge = 5,
    Trail = 6,
    Wall = 7
};

const char* formationTemplateName(FormationTemplate tmpl) noexcept;
FormationTemplate parseFormationTemplate(std::string_view name) noexcept;

struct FormationSlotOffset {
    double aheadM = 0.0;  ///< + ahead of anchor, - aft
    double rightM = 0.0;  ///< + starboard/right of anchor, - port/left
    double belowM = 0.0;  ///< + below anchor, - above
};

/// Resolve canonical tactical slot offsets (1-based `slotIndex`: 1 = Lead, 2..N = Wingmen).
FormationSlotOffset resolveFormationSlot(FormationTemplate tmpl, std::uint32_t slotIndex1Based,
                                         double spacingM = 150.0, double stepDownM = 0.0) noexcept;

/// Keep-in box tolerances around an assigned formation slot (fsim.guidance.formation/keep_in_zone).
struct FormationKeepInZone {
    double maxAlongErrorM = 120.0;
    double maxCrossErrorM = 120.0;
    double maxAltErrorM = 60.0;
    double rejoinSpeedBoostMs = 20.0;
};

struct FormationZoneStatus {
    bool inside = true;
    double alongErrM = 0.0;   ///< + slot is ahead of aircraft
    double crossErrM = 0.0;   ///< + slot is right of aircraft
    double altErrM = 0.0;     ///< + slot is above aircraft
    double totalErrM = 0.0;
    double rejoinSpeedBiasMs = 0.0;
};

/// Virtual or vehicle-bound formation anchor (fsim.guidance.formation/anchor).
struct FormationAnchor {
    bool useVirtualAnchor = false;
    std::uint32_t leaderVehicleId = 0;
    double latitudeRad = 0.0;
    double longitudeRad = 0.0;
    double altitudeMslM = 1500.0;
    double headingRad = 0.0;
    double speedMs = 150.0;
    double verticalSpeedMs = 0.0;

    /// Advance a virtual anchor along its heading & speed by `dt` seconds.
    void stepVirtual(double dt) noexcept;
};

/// Evaluate whether `follower` is inside its formation keep-in zone relative to `anchor` + `slot`.
FormationZoneStatus evaluateFormationKeepInZone(const sim::VehicleState& follower,
                                                const FormationAnchor& anchor,
                                                const FormationSlotOffset& slot,
                                                const FormationKeepInZone& zone) noexcept;

/// Multi-aircraft formation package with template switching and automatic lead succession
/// (fsim.guidance.formation/package).
class FormationPackage {
public:
    std::uint32_t packageId = 1;
    FormationTemplate tmpl = FormationTemplate::FingerFour;
    double spacingM = 200.0;
    double stepDownM = 0.0;
    FormationAnchor anchor{};
    FormationKeepInZone keepInZone{};
    std::vector<std::uint32_t> members; ///< ordered slot 1..N vehicle IDs

    /// Active lead vehicle ID (0 when virtual anchor is used or package has no live members).
    std::uint32_t activeLeadId() const noexcept;

    /// Update member list against live vehicle IDs; promotes next wingman to Lead (#1) if Lead is lost.
    /// Returns true if lead succession occurred.
    bool reconcileLiveMembers(const std::vector<std::uint32_t>& liveVehicleIds);

    /// 1-based slot index for `vehicleId` (0 if not in package).
    std::uint32_t slotIndexOf(std::uint32_t vehicleId) const noexcept;

    /// Compute tactical slot offset for `vehicleId`.
    FormationSlotOffset slotOffsetFor(std::uint32_t vehicleId) const noexcept;

    /// Build a BehaviorCommand ("formation") for a wingman in this package.
    BehaviorCommand buildMemberCommand(std::uint32_t vehicleId) const;

    /// Compute direct VelocityCommand for a member relative to virtual or live leader anchor,
    /// enforcing keep-in-zone rejoin speed bias when outside tolerance.
    VelocityCommand computeGuidance(std::uint32_t vehicleId, const sim::VehicleState& memberState,
                                    const sim::VehicleState* liveLeaderState,
                                    FormationZoneStatus* zoneStatusOut = nullptr) const noexcept;
};

// ============================================================================
// fsim.fa/tight_formation (Precision Close-Formation & Aerial-Refueling Control)
// ============================================================================

enum class TightFormationMode : std::uint8_t {
    Custom = 0,
    ParadeWingtip = 1,
    RefuelPreContact = 2,
    RefuelContact = 3,
    RefuelObservation = 4,
    RefuelDroguePreContact = 5,
    RefuelDrogueContact = 6,
    RefuelEchelon = 7
};

/// Canonical tight-formation slot offsets (e.g. KC-135R/KC-46A boom/drogue contact, observation, echelon).
FormationSlotOffset resolveTightFormationSlot(TightFormationMode mode,
                                              FormationSlotOffset custom = {-26.55, 0.0, 6.34}) noexcept;

/// Compute exact receiver-to-tanker CG formation offset so a receiver's authored airframe receptacle/probe
/// aligns cleanly with a tanker boom nozzle or drogue basket in tanker track coordinates.
FormationSlotOffset computeRefuelFormationSlot(const double tankerPivotBodyM[3],
                                               double desiredTipAftFromPivotM,
                                               double desiredTipBelowPivotM,
                                               const double receiverPortBodyM[3],
                                               double pushInSlackM = 0.0) noexcept;

struct TightFormationConfig {
    TightFormationMode mode = TightFormationMode::RefuelContact;
    FormationSlotOffset slot{-28.4, 0.0, 7.3}; ///< Tanker boom contact box default (aft 28.4 m, below 7.3 m)
    double kpAlong = 0.45;
    double kiAlong = 0.06;
    double kdAlong = 1.25;
    double kpCross = 0.45;
    double kiCross = 0.06;
    double kdCross = 1.35;
    double kpAlt = 0.55;
    double kiAlt = 0.08;
    double kdAlt = 0.55;
    double maxSpeedDeltaMs = 18.0;
    double maxLateralSpeedMs = 15.0;
    double maxVerticalSpeedMs = 8.0;
    double maxHeadingOffsetRad = 0.42;         ///< ~24 deg max intercept angle
    double contactBoxToleranceM = 0.5;         ///< Precision < 0.5 m station-keeping box radius
    double maxContactRelSpeedMs = 0.5;
    double closureDecelMs2 = 1.6;              ///< Smooth deceleration scheduling for multi-km rendezvous
};

struct TightFormationStatus {
    double alongErrM = 0.0;
    double crossErrM = 0.0;
    double altErrM = 0.0;
    double totalErrM = 0.0;
    double relAlongMs = 0.0;
    double relCrossMs = 0.0;
    double relVertMs = 0.0;
    double relSpeedMs = 0.0;
    bool inPrecisionBox = false;
    double stabilizedS = 0.0;
};

/// High-bandwidth relative position + velocity-damped PD+I station-keeping controller (fsim.fa/tight_formation).
class TightFormationController {
public:
    TightFormationConfig config{};

    void reset() noexcept;

    VelocityCommand update(const sim::VehicleState& follower, const sim::VehicleState& leader,
                           double dt, bool hovers = false,
                           TightFormationStatus* statusOut = nullptr) noexcept;

    const TightFormationStatus& lastStatus() const noexcept { return last_; }

private:
    double alongInt_ = 0.0;
    double crossInt_ = 0.0;
    double altInt_ = 0.0;
    double stabilizedS_ = 0.0;
    TightFormationStatus last_{};
};

class FormationBehavior;

namespace detail {

void attachTightFormation(const FormationBehavior* owner, const TightFormationConfig& cfg);
void detachTightFormation(const FormationBehavior* owner) noexcept;
bool updateTightFormation(const FormationBehavior* owner, const sim::VehicleState& follower,
                          const sim::VehicleState& leader, double dt, bool hovers,
                          VelocityCommand& out) noexcept;

} // namespace detail

} // namespace fsim::control
