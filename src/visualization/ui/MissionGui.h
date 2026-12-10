#pragma once

// Extensible Right-Edge Plugin Dock & Mission Systems Visualizers (ADR-30, MS-4, VIS-M14/M15):
// Strictly real native SDK / IPC data only — ZERO fabricated plots and ZERO omniscient truth peeking.
// Hosts optional, capability-gated own-platform panels governed by ViewerControls::workspacePreset:
//   - kPanelRadar  : Airborne Radar B-Scope / PPI or Focused Missile Seeker Head (with .wdiag FPA/RF when available)
//   - kPanelSignal : Authentic Native Signal-Level Range-Doppler (black CRT + green/yellow/white phosphor)
//   - kPanelEw     : Own-Platform EA Transmitter & 360° Polar RWR/ESM Threat Ring (strictly own receiver data)
//   - kPanelAero   : Cockpit PFD (Attitude/Pitch/Bank/Airdata) + 2-D FCS Surface Schematic + Multi-Engine / Rotor MFD

#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "contracts/world_stream/WorldLayout.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/WeaponDiagnosticsV1.h"
#include "fsim/VehicleState.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fsim::ipc {
class WorldMirror;
}

namespace fsim::ui {

class MissionGui : public vsg::Inherit<vsg::Command, MissionGui> {
public:
    explicit MissionGui(std::shared_ptr<ViewerControls> controls);

    /// Live mirror update: read followed vehicle's native mission record, fusion table,
    /// own VehicleState, companion tactical telemetry frame, and optional VIS-M15 avionics frame.
    void update(const ipc::WorldMirror* mirror,
                int slot,
                const std::string& name,
                double simTime,
                const ipc::TacticalOverlayFrameV1* tactical = nullptr,
                const sim::VehicleState* ownState = nullptr,
                const std::string& type = {},
                const ipc::AvionicsShowcaseFrameV1* avionics = nullptr);

    /// Replay mode update: bind optional own-platform panels strictly to the
    /// focused vehicle using recorded VehicleState + TacticalOverlayFrameV1 + AvionicsShowcaseFrameV1.
    void updateReplay(const ipc::TacticalOverlayFrameV1* tactical,
                      const sim::VehicleState* ownState,
                      int slot,
                      const std::string& name,
                      const std::string& type,
                      double simTime,
                      const ipc::AvionicsShowcaseFrameV1* avionics = nullptr);

    /// Attach optional native weapon diagnostics snapshot for focused missile seeker rendering inside kPanelRadar.
    void setWeaponDiagnostics(std::shared_ptr<const ipc::WeaponDiagnosticFrameV1> weaponDiag) {
        weaponDiag_ = std::move(weaponDiag);
    }

    /// Clear cached live/replay mission and focused-tactical state on session reset.
    void reset();

    /// Modular inline widget body drawers hosted inside Plan-2's customizable Right Dock.
    void drawInlineRadarBody(float fontScale = 1.0f) const;
    void drawInlineRangeDopplerBody(float fontScale = 1.0f) const;
    void drawInlineRwrEwBody(float fontScale = 1.0f) const;
    void drawInlinePfdBody(float fontScale = 1.0f) const;
    void drawInlinePropulsionBody(float fontScale = 1.0f, const ipc::AvionicsSmsCgWireV1* smsCg = nullptr) const;
    void drawInlineAirframeGearBody(float fontScale = 1.0f) const;

    /// Whether a vehicle type string represents an aircraft carrying a cockpit radar display.
    static bool supportsAirborneRadar(const std::string& aircraftType) noexcept;

    void record(vsg::CommandBuffer&) const override;

private:
    struct DockRect {
        float x = 0.0f, y = 0.0f, w = 370.0f, h = 240.0f;
        float fontScale = 1.0f;
        bool dockedBorderless = false;
    };

    void drawDismissButton(std::uint32_t panelBit, std::uint32_t activePanels) const;
    void drawRadarPanel(const DockRect& rect, std::uint32_t activePanels) const;
    void drawRangeDopplerPanel(const DockRect& rect, std::uint32_t activePanels) const;
    void drawEwPanel(const DockRect& rect, std::uint32_t activePanels) const;
    void drawAeroPanel(const DockRect& rect, std::uint32_t activePanels) const;

    void drawLiveRadarBody(const ipc::MissionRadar& radar) const;
    void drawReplayRadarBody(const ipc::TacticalRadarVolumeWireV1& radar) const;
    void drawMissileSeekerBody(const ipc::TacticalRadarVolumeWireV1* seeker) const;
    void drawStandbyRadarBody() const;
    void drawNativeRangeDoppler(const ipc::MissionRangeDoppler& map) const;
    void drawNativeRangeDopplerWire(const ipc::AvionicsRangeDopplerWireV1& map) const;

    void cacheFocusedTactical(const ipc::TacticalOverlayFrameV1* tactical, int slot);
    void cacheFocusedAvionics(const ipc::AvionicsShowcaseFrameV1* avionics, int slot);

    std::shared_ptr<ViewerControls> controls_;
    std::unique_ptr<ipc::MissionRecord> record_;
    bool valid_ = false;
    bool mirrored_ = false;
    bool replayMode_ = false;
    bool supportsRadar_ = false;

    bool hasOwnState_ = false;
    sim::VehicleState ownState_{};

    // Strictly own-platform slices cached from TacticalOverlayFrameV1 & AvionicsShowcaseFrameV1 (zero omniscient peeking!)
    std::vector<ipc::TacticalRadarVolumeWireV1> focusedRadars_;
    std::vector<ipc::TacticalRadarTrackWireV1> ownRadarTracks_; ///< ONLY tr.slot == slot_ (own radar tracks & DRFM false targets)
    std::vector<ipc::TacticalJammerLobeWireV1> ownJammers_; ///< ONLY j.slot == slot_ (own RF EA transmitter)
    std::vector<ipc::TacticalDircmBeamWireV1> ownDircmBeams_; ///< ONLY b.slot == slot_ (own optical DIRCM turret)
    std::vector<ipc::TacticalEsmRayWireV1> focusedEsm_;      ///< ONLY e.observerSlot == slot_ (own RWR/ESM receiver)
    std::vector<ipc::TacticalPropulsionExtWireV1> focusedProp_;
    std::optional<ipc::AvionicsRadarContextWireV1> focusedRadarCtx_;
    std::optional<ipc::AvionicsRangeDopplerWireV1> focusedRdMap_;
    std::optional<ipc::AvionicsComponentStateWireV1> focusedCrew_;
    std::shared_ptr<const ipc::WeaponDiagnosticFrameV1> weaponDiag_;
    mutable bool seekerIronbow_ = false;

    int slot_ = -1;
    std::string name_;
    std::string type_;
    double simTime_ = 0.0;
};

} // namespace fsim::ui
