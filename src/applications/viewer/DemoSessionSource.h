#pragma once

// Concrete IViewerSessionSource Strategy for the built-in --demo publisher
// (flightsim-demo driven through DemoLink).

#include "applications/viewer/DemoLink.h"
#include "applications/viewer/SessionSource.h"
#include "visualization/scene/Interpolator.h"

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace fsim::app {

class DemoSessionSource final : public IViewerSessionSource {
public:
    DemoSessionSource(std::unique_ptr<DemoLink> runner, std::string aircraftName);

    SessionMode mode() const noexcept override { return SessionMode::Demo; }
    std::size_t capacity() const noexcept override { return slots_; }
    std::string windowTitle() const override;
    std::string monitorLabel() const override { return aircraft_; }

    void onSceneReady(bool initialPaused) override;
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

    void stop() noexcept override;

    const sim::SnapshotBatch* initialBatch() const noexcept { return hasBatch_ ? &rawBatch_ : nullptr; }

private:
    void ingestBatch(const sim::SnapshotBatch& fresh);

    std::unique_ptr<DemoLink> runner_;
    std::string aircraft_;
    std::size_t slots_ = 1;
    world::Interpolator interpolator_;
    std::vector<std::array<double, ipc::kDerivedCount>> demoDerived_;
    sim::SnapshotBatch rawBatch_;
    bool hasBatch_ = false;
    std::vector<unsigned char> alive_;
    std::vector<VehicleSlotDescriptor> slotDescriptors_;
    std::vector<ui::MonitorGui::VehicleMeta> meta_;
    std::vector<std::array<double, sim::VehicleState::kMaxEngines>> fuelFlows_;
};

} // namespace fsim::app
