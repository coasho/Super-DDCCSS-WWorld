#pragma once

// Builder / Adapter for strict Zero-God-View Fog-of-War HUD labels and
// off-screen edge indicators. Owns its live mission/fusion cache as proper
// instance state (eliminating hidden static globals) and resets cleanly via
// ViewerResetCoordinator on every seek, loop, attach, detach, or world replace.

#include "applications/viewer/SessionSnapshot.h"
#include "contracts/world_stream/FusionFrameV1.h"
#include "contracts/world_stream/WorldLayout.h"
#include "visualization/ui/MonitorGui.h"

#include <vsg/maths/mat4.h>
#include <vsg/maths/vec3.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace fsim::ipc {
class WorldMirror;
}

namespace fsim::app {

class TacticalHudBuilder {
public:
    TacticalHudBuilder();

    /// Clear cached live mission/fusion records cleanly on session reset.
    void reset();

    /// Build zero-god-view HUD labels (own-ship, modeled same-side Link16/C2 peers,
    /// own radar tracks & raw echoes, own fused tracks, own missile seeker targets).
    std::vector<ui::MonitorGui::Label> buildLabels(const SessionFrame& frame,
                                                   const ipc::WorldMirror* liveMirror,
                                                   int selectedSlot,
                                                   const vsg::dmat4& viewMat,
                                                   const vsg::dmat4& projMat,
                                                   std::uint32_t width,
                                                   std::uint32_t height,
                                                   const vsg::dvec3& eyeEcef);

    /// Build Tacview-style BVR tactical labels (constant-screen-pixel silhouettes, projected velocity vectors,
    /// and crisp "callsign · M · alt · G" callouts) across all permitted entities (respecting strict Agent Fog-of-War).
    std::vector<ui::MonitorGui::Label> buildTacviewLabels(const SessionFrame& frame,
                                                          const ipc::WorldMirror* liveMirror,
                                                          int selectedSlot,
                                                          bool strictAgentFog,
                                                          const std::vector<unsigned char>* agentVisibleMask,
                                                          const vsg::dmat4& viewMat,
                                                          const vsg::dmat4& projMat,
                                                          std::uint32_t width,
                                                          std::uint32_t height,
                                                          const vsg::dvec3& eyeEcef);

private:
    std::unique_ptr<ipc::MissionRecord> fogMission_;
    std::unique_ptr<ipc::FusionRecordV1> fogFusion_;
    int fogMissionSlot_ = -1;
    std::uint64_t fogMissionRev_ = ~0ull;
    bool fogMissionValid_ = false;
};

} // namespace fsim::app
