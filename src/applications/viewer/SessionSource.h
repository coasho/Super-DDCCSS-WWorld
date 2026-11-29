#pragma once

// Strategy interface for all viewer data sources (LiveMirror, Replay, Demo).
// The viewer composition root interacts solely through this contract so live
// mirroring, recording playback, and demo mode share one uniform frame pipeline.

#include "applications/viewer/SessionSnapshot.h"
#include "visualization/ui/DebriefTimeline.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fsim::ipc {
class WorldMirror;
}

namespace fsim::ui {
class MissionGui;
class WeaponDiagnosticsGui;
}

namespace fsim::app {

class IViewerSessionSource {
public:
    virtual ~IViewerSessionSource() = default;

    virtual SessionMode mode() const noexcept = 0;
    virtual std::size_t capacity() const noexcept = 0;
    virtual std::string windowTitle() const = 0;
    virtual std::string monitorLabel() const = 0;

    /// Advance the session by one display frame and populate normalized `out`.
    virtual void advance(const SessionAdvanceInput& input, SessionFrame& out) = 0;

    /// Acknowledge consumption of a publisher FocusRequest sequence so it is not re-emitted.
    virtual void acknowledgeFocus(std::uint32_t sequence) noexcept { (void)sequence; }

    /// Feed own-platform MissionGui panels using this source's native telemetry.
    virtual void syncMissionGui(ui::MissionGui& gui,
                                int selectedSlot,
                                const std::string& followName,
                                const std::string& followType,
                                const sim::VehicleState* target,
                                const ipc::TacticalOverlayFrameV1* tactical,
                                double simTime,
                                const ipc::AvionicsShowcaseFrameV1* avionics = nullptr) = 0;

    /// Feed referee WeaponDiagnosticsGui using live or bound-replay native capture.
    virtual void syncWeaponDiagnostics(ui::WeaponDiagnosticsGui& gui,
                                       int selectedSlot,
                                       bool paused) = 0;

    /// Optional read-only access to the active live WorldMirror (nullptr for Replay / Demo / detached).
    virtual const ipc::WorldMirror* liveMirror() const noexcept { return nullptr; }

    /// Optional chronological Tacview-grade debrief timeline events (populated by ReplaySessionSource).
    virtual const std::vector<ui::DebriefEvent>& debriefEvents() const noexcept {
        static const std::vector<ui::DebriefEvent> kEmpty;
        return kEmpty;
    }

    /// Optional initial-frame seed right after scene compilation (used by Demo to start moving cleanly).
    virtual void onSceneReady(bool initialPaused) { (void)initialPaused; }

    /// Clean shutdown hook (e.g. stops the child demo publisher process).
    virtual void stop() noexcept {}
};

} // namespace fsim::app
