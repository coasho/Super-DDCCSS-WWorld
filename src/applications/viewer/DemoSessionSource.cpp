#include "applications/viewer/DemoSessionSource.h"

#include "visualization/ui/MissionGui.h"
#include "visualization/ui/WeaponDiagnosticsGui.h"

#include <algorithm>
#include <cmath>

namespace fsim::app {

DemoSessionSource::DemoSessionSource(std::unique_ptr<DemoLink> runner, std::string aircraftName)
    : runner_(std::move(runner)),
      aircraft_(std::move(aircraftName)),
      slots_(runner_ ? std::max<std::size_t>(1, runner_->vehicles()) : 1),
      interpolator_(slots_) {
    demoDerived_.assign(slots_, {});
    for (std::size_t i = 0; i < slots_; ++i) {
        demoDerived_[i].fill(0.0);
        if (runner_) {
            runner_->cgFromOriginBodyM(i, demoDerived_[i].data() + ipc::kDerivedCgFromOriginM);
        }
    }
    alive_.assign(slots_, 1u);
    slotDescriptors_.resize(slots_);
    meta_.resize(slots_);
    fuelFlows_.assign(slots_, {});
    for (std::size_t i = 0; i < slots_; ++i) {
        slotDescriptors_[i].id = static_cast<std::uint32_t>(i + 1);
        slotDescriptors_[i].alive = true;
        slotDescriptors_[i].name = "v" + std::to_string(i);
        slotDescriptors_[i].type = "jsbsim:" + aircraft_;
        meta_[i].name = slotDescriptors_[i].name;
        meta_[i].type = slotDescriptors_[i].type;
        meta_[i].alive = true;
        fuelFlows_[i].fill(0.0);
    }
}

std::string DemoSessionSource::windowTitle() const {
    return "flightsim - demo " + aircraft_;
}

void DemoSessionSource::ingestBatch(const sim::SnapshotBatch& fresh) {
    rawBatch_ = fresh;
    if (rawBatch_.states.size() != slots_) rawBatch_.states.resize(slots_);
    for (std::size_t i = 0; i < slots_ && i < fresh.states.size(); ++i) {
        rawBatch_.states[i] = drawnStateFromCg(fresh.states[i], demoDerived_[i].data());
    }
    hasBatch_ = true;
    interpolator_.push(rawBatch_);
}

void DemoSessionSource::onSceneReady(bool initialPaused) {
    if (!runner_) return;
    runner_->setPaused(initialPaused);
    if (const auto* first = runner_->acquire()) {
        ingestBatch(*first);
    }
}

void DemoSessionSource::advance(const SessionAdvanceInput& input, SessionFrame& out) {
    out.clearPerFrameDeltas();
    if (!runner_) return;

    runner_->setPaused(input.paused);
    runner_->setTimeFactor(input.timeFactor);
    if (input.singleStep) runner_->singleStep();

    if (const auto* fresh = runner_->acquire()) {
        ingestBatch(*fresh);
        out.newBatch = true;
        out.hasWeaponControlsUpdate = true;
        out.weaponControlsSimTime = rawBatch_.simTime;
        out.weaponControls = runner_->weaponControls();
    }

    if (hasBatch_) {
        interpolator_.update(input.frameSeconds, input.timeFactor, input.paused);
        out.hasBatch = true;
        out.simTime = rawBatch_.simTime;
        out.displaySimTime = rawBatch_.simTime;
        out.sequence = rawBatch_.sequence;
        out.rawBatch = &rawBatch_;
        out.drawnStates = input.interpolate
            ? Span<const sim::VehicleState>(interpolator_.states())
            : Span<const sim::VehicleState>(rawBatch_.states);
        out.renderTime = (input.interpolate && std::isfinite(interpolator_.renderSimTime()))
            ? interpolator_.renderSimTime()
            : rawBatch_.simTime;
    }

    out.alive = &alive_;
    out.slots = &slotDescriptors_;
    out.vehicleMeta = &meta_;
    out.flightStatus = nullptr;
    out.fuelFlows = &fuelFlows_;
    out.throughput = runner_->throughput();
    out.interpMetrics = InterpolatorMetrics{
        interpolator_.renderSimTime(),
        interpolator_.oldestSimTime(),
        interpolator_.newestSimTime(),
        interpolator_.newestWallNs(),
        interpolator_.pace(),
        interpolator_.ringSize(),
    };
}

void DemoSessionSource::syncMissionGui(ui::MissionGui& gui,
                                       int selectedSlot,
                                       const std::string& followName,
                                       const std::string& followType,
                                       const sim::VehicleState* target,
                                       const ipc::TacticalOverlayFrameV1* tactical,
                                       double simTime,
                                       const ipc::AvionicsShowcaseFrameV1* avionics) {
    gui.updateReplay(tactical, target, selectedSlot, followName, followType, simTime, avionics);
}

void DemoSessionSource::syncWeaponDiagnostics(ui::WeaponDiagnosticsGui& gui,
                                              int /*selectedSlot*/,
                                              bool /*paused*/) {
    gui.setSource(ui::WeaponDiagnosticsGui::Source{});
    gui.update();
}

void DemoSessionSource::stop() noexcept {
    if (runner_) runner_->stop();
}

} // namespace fsim::app
