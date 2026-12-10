#pragma once

// Concrete IViewerSessionSource Strategy for recording playback (--replay).
// Owns the primary .fsrec Recording plus all optional companion streams
// (.debris, .vfx, .tact, bound .wdiag) and guarantees a single authoritative
// resetPlayback() path for both timeline seeks and loop wraparounds.

#include "applications/viewer/SessionSource.h"
#include "foundation/transport/CombatVfxSegmentV1.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/Recording.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/WeaponDiagnosticCaptureBindingV1.h"
#include "visualization/scene/Interpolator.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fsim::app {

class ReplaySessionSource final : public IViewerSessionSource {
public:
    /// Load a recording file and any optional companion streams (.wdiag, .debris, .vfx, .tact).
    /// Returns nullptr and sets `error` on failure.
    static std::unique_ptr<ReplaySessionSource> load(const std::string& replayPath,
                                                     const std::string& weaponDiagnosticsReplayPath,
                                                     std::string& error);

    /// Construct directly from an already-loaded Recording (used by headless unit tests).
    explicit ReplaySessionSource(ipc::Recording recording, std::string displayPath = "memory.fsrec");
    ~ReplaySessionSource() override;

    SessionMode mode() const noexcept override { return SessionMode::Replay; }
    std::size_t capacity() const noexcept override { return slots_; }
    std::string windowTitle() const override;
    std::string monitorLabel() const override;

    void advance(const SessionAdvanceInput& input, SessionFrame& out) override;

    void syncMissionGui(ui::MissionGui& gui,
                        int selectedSlot,
                        const std::string& followName,
                        const std::string& followType,
                        const sim::VehicleState* target,
                        const ipc::TacticalOverlayFrameV1* tactical,
                        double simTime,
                        const ipc::AvionicsShowcaseFrameV1* avionics = nullptr) override;

    void syncWeaponDiagnostics(ui::WeaponDiagnosticsGui& gui,
                               int selectedSlot,
                               bool paused) override;

    double currentReplayTime() const noexcept { return replayTime_; }
    std::size_t currentFrameIndex() const noexcept { return replayFrame_; }
    bool empty() const noexcept { return recording_.frames().empty(); }
    const ipc::Recording& recording() const noexcept { return recording_; }
    const std::string& replayPath() const noexcept { return replayPath_; }
    const std::vector<ui::DebriefEvent>& debriefEvents() const noexcept override { return debriefEvents_; }

private:
    static constexpr std::size_t kNoFrame = static_cast<std::size_t>(-1);

    void initBuffers();
    void rebuildDebriefTimeline();
    void resetPlayback(double toTime, SessionResetReason reason, SessionFrame& out);
    std::vector<ms::WeaponControlSnapshotV1> filterRecordedWeaponControls(const ipc::Recording::Frame& frame) const;

    std::string replayPath_;
    ipc::Recording recording_;
    ipc::DebrisReplayV1 debrisReplay_;
    ipc::CombatVfxReplayV1 combatVfxReplay_;
    ipc::TacticalOverlayReplayV1 tacticalReplay_;
    ipc::AvionicsShowcaseReplayV1 avionicsReplay_;
    std::unique_ptr<ipc::BoundWeaponDiagnosticsReplayV1> weaponDiagnosticsReplay_;
    bool weaponDiagnosticsLoaded_ = false;
    std::unique_ptr<ipc::WeaponDiagnosticFrameV1> weaponDiagnosticsScratch_;
    std::optional<double> lastWeaponDiagnosticsTime_;

    std::size_t slots_ = 1;
    std::size_t replayFrame_ = kNoFrame;
    double replayTime_ = 0.0;
    bool hasBatch_ = false;

    world::Interpolator interpolator_;
    sim::SnapshotBatch rawBatch_;
    sim::SnapshotBatch aheadBatch_;
    std::vector<unsigned char> alive_;
    std::vector<VehicleSlotDescriptor> slotDescriptors_;
    std::vector<ui::MonitorGui::VehicleMeta> meta_;
    std::vector<ipc::FlightStatus> flightStatus_;
    std::vector<std::array<double, sim::VehicleState::kMaxEngines>> fuelFlows_;
    std::vector<std::uint32_t> visualVehicleSeen_;
    std::vector<std::uint64_t> finGenerationSeen_;
    std::optional<sim::EnvironmentState> replayEnvironment_;

    ipc::DebrisFrameV1 activeDebrisFrame_;
    ipc::CombatVfxFrameV1 activeCombatVfxFrame_;
    ipc::TacticalOverlayFrameV1 activeTacticalFrame_;
    ipc::AvionicsShowcaseFrameV1 activeAvionicsFrame_;
    std::vector<ui::DebriefEvent> debriefEvents_;
};

} // namespace fsim::app
