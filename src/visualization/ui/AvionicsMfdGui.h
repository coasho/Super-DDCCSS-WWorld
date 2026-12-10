#pragma once

// Fighter Avionics Tactical Situation & Fire-Control / Stores MFD (Strictly Native SDK / IPC Data Only):
//   - kPanelHsdSms : Heading-up HSD (Link 16 / C2 peers, fused tracks + 1σ covariance rings, passive RWR/IRST
//                    bearing strobes, fuel playtime ring, PNT GNSS status, C2 ROLE_QB consent alert)
//                  + 5-D Fire-Control DLZ / Gun LCOS / Bomb CCIP
//                  + SMS Mounted Stores / Gun Magazine / Fuel / Live CG Balance (B-33)
//
// Zero-cost when unchecked (returns immediately before ImGui draw calls).
// Strictly Agent-scoped: never reads or displays unperceived enemy truth state.

#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "contracts/world_stream/FusionFrameV1.h"
#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "contracts/world_stream/WorldLayout.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/WeaponDiagnosticsV1.h"
#include "fsim/VehicleState.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fsim::ipc {
class WorldMirror;
}

namespace fsim::ui {

class AvionicsMfdGui : public vsg::Inherit<vsg::Command, AvionicsMfdGui> {
public:
    explicit AvionicsMfdGui(std::shared_ptr<ViewerControls> controls);

    struct PeerSummary {
        std::uint32_t slot = 0;
        std::string name;
        double relEastM = 0.0;
        double relNorthM = 0.0;
        double headingRad = 0.0;
        bool isC2 = false;
    };

    /// Update focused-platform native HSD, Link-16/C2/PNT, fire-control DLZ, SMS/CG, and passive IRST/RWR snapshots.
    /// Identical path for Live Mirror (mirror != nullptr) and Replay (mirror == nullptr).
    void update(const ipc::WorldMirror* mirror,
                const ipc::AvionicsShowcaseFrameV1* avionics,
                const ipc::TacticalOverlayFrameV1* tactical,
                std::shared_ptr<const ipc::WeaponDiagnosticFrameV1> weaponDiag,
                const sim::VehicleState* ownState,
                const std::vector<sim::VehicleState>* allStates,
                const std::vector<unsigned char>* alive,
                const std::vector<MonitorGui::VehicleMeta>* meta,
                int slot,
                const std::string& name,
                const std::string& type,
                double simTime);

    /// Clear all cached native snapshots cleanly on session reset / seek / loop / world replace.
    void reset();

    /// Modular inline widget body drawers hosted inside Plan-2's customizable Right Dock.
    void drawInlineHsdBody(float fontScale = 1.0f) const;
    void drawInlineWeaponsSmsBody(float fontScale = 1.0f) const;
    void drawInlineDatalinkC2Body(float fontScale = 1.0f) const;
    void drawInlineTelemetryCurvesBody(float fontScale = 1.0f) const;
    const ipc::AvionicsSmsCgWireV1* ownSmsCg() const noexcept { return ownSmsCg_ ? &(*ownSmsCg_) : nullptr; }

    struct TelemetryCurveSample {
        double simTimeS = 0.0;
        float mach = 0.0f;
        float altKm = 0.0f;
        float loadG = 1.0f;
        float targetRangeKm = -1.0f;  ///< Nearest confirmed track / engagement slant range (km, < 0 = none)
        float closingMs = 0.0f;       ///< Closing speed (+ approaching, m/s)
        float cpaMinM = -1.0f;        ///< Closest live distance to nearest threat/target (m, < 0 = none)
        float radarSnrDb = 0.0f;      ///< Peak confirmed radar track SNR (dB)
        float fuelPct = -1.0f;        ///< Remaining internal fuel fraction [0..100], < 0 if N/A
    };
    const std::deque<TelemetryCurveSample>& telemetryHistory() const noexcept { return telemetryHistory_; }

    void record(vsg::CommandBuffer&) const override;

private:
    struct DockRect {
        float x = 0.0f, y = 0.0f, w = 360.0f, h = 240.0f;
        float fontScale = 1.0f;
        bool dockedBorderless = false;
    };

    void drawDismissButton(std::uint32_t panelBit, std::uint32_t activePanels) const;
    void drawHsdSmsPanel(const DockRect& rect, std::uint32_t activePanels) const;

    std::shared_ptr<ViewerControls> controls_;
    bool activeSession_ = false;
    int slot_ = -1;
    std::string name_;
    std::string type_;
    double simTime_ = 0.0;
    bool hasOwnState_ = false;
    sim::VehicleState ownState_{};

    // Strictly own-platform filtered slices (zero truth leakage)
    std::vector<ipc::AvionicsOpticalContactWireV1> ownOptical_; ///< Bearing-only IRST/EOTS contacts on HSD
    std::optional<ipc::AvionicsSmsCgWireV1> ownSmsCg_;
    std::vector<ipc::TacticalRadarVolumeWireV1> ownRadars_;
    std::vector<ipc::TacticalRadarTrackWireV1> ownRadarTracks_;
    std::vector<ipc::TacticalEsmRayWireV1> ownEsmRays_;
    std::vector<ipc::TacticalWeaponCueWireV1> ownWeapons_;
    std::vector<ipc::TacticalLinkPulseWireV1> ownLinks_;
    std::vector<PeerSummary> ownPeers_;
    std::unique_ptr<ipc::FusionRecordV1> ownFusion_;
    std::unique_ptr<ipc::MissionRecord> ownMission_;
    bool fusionValid_ = false;
    bool missionValid_ = false;

    // Rolling real-telemetry history for TelemetryCurves widget (5 Hz sampling, up to 120 s = 600 points)
    static constexpr std::size_t kMaxCurveSamples = 600u;
    int historySlot_ = -1;
    std::string historyName_;
    double lastSampleSimTimeS_ = -1.0;
    float runningMinCpaM_ = -1.0f;
    std::deque<TelemetryCurveSample> telemetryHistory_;

    mutable int hsdRangeIdx_ = 1; ///< 0 = 40 km, 1 = 80 km, 2 = 160 km
};

} // namespace fsim::ui
