#pragma once

// Concrete IViewerSessionSource Strategy for live shared-memory world mirroring.
// Owns WorldMirror, auto-paced Interpolator, DebrisInterpolatorV1, world discovery,
// and single-path attach/detach/replace lifecycle management.

#include "applications/viewer/SessionSource.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/WorldMirror.h"
#include "visualization/scene/Interpolator.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace fsim::app {

class LiveMirrorSessionSource final : public IViewerSessionSource {
public:
    LiveMirrorSessionSource(std::size_t capacity, std::string desiredWorldName, std::string defaultMonitorLabel);

    SessionMode mode() const noexcept override { return SessionMode::LiveMirror; }
    std::size_t capacity() const noexcept override { return slots_; }
    std::string windowTitle() const override;
    std::string monitorLabel() const override { return monitorLabel_; }

    void advance(const SessionAdvanceInput& input, SessionFrame& out) override;
    void acknowledgeFocus(std::uint32_t sequence) noexcept override { focusSeen_ = sequence; }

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

    const ipc::WorldMirror* liveMirror() const noexcept override { return mirror_.valid() ? &mirror_ : nullptr; }

    const std::string& desiredWorldName() const noexcept { return desiredWorldName_; }

private:
    void detachWorld(SessionResetReason reason, SessionFrame& out);
    void onWorldAttached(const std::string& name, double wallSeconds, SessionFrame& out);

    std::size_t slots_ = 256;
    std::string desiredWorldName_;
    std::string monitorLabel_;

    ipc::WorldMirror mirror_;
    world::Interpolator interpolator_;
    ipc::DebrisInterpolatorV1 debrisInterpolator_;
    ipc::DebrisFrameV1 activeDebrisFrame_;

    struct TacticalInterpSample {
        double simTime = 0.0;
        std::vector<ipc::TacticalRefuelWireV1> refuels;
        std::vector<ipc::TacticalRadarVolumeWireV1> radars;
    };
    std::deque<TacticalInterpSample> tactHistory_;
    ipc::TacticalOverlayFrameV1 activeTacticalFrame_;

    sim::SnapshotBatch rawBatch_;
    sim::SnapshotBatch interpBatch_;
    bool hasBatch_ = false;

    std::vector<unsigned char> alive_;
    std::vector<VehicleSlotDescriptor> slotDescriptors_;
    std::vector<ui::MonitorGui::VehicleMeta> meta_;
    std::vector<std::array<double, sim::VehicleState::kMaxEngines>> fuelFlows_;
    std::vector<std::uint32_t> visualVehicleSeen_;
    std::vector<std::uint64_t> generationSeen_;
    std::vector<std::uint64_t> storeRevision_;
    std::unique_ptr<ipc::MissionRecord> storeScratch_;

    std::vector<std::string> availableWorlds_;
    double lastDiscovery_ = -10.0;
    std::uint32_t focusSeen_ = 0;
    std::uint64_t lastVehicleSteps_ = 0;
    double lastStepsWall_ = 0.0;
    double publishedSps_ = 0.0;

    std::uint32_t weaponDiagFollowId_ = 0;
    std::uint64_t weaponDiagFollowGeneration_ = 0;
};

} // namespace fsim::app
