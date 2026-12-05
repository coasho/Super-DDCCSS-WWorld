#pragma once

// VIS-M15 "God View vs. Strict Agent Fog-of-War (truth == 0)" Dual-Reality Mode:
//   - computeAgentVisibleSlots(): strict zero-truth-leakage 3-D visibility filter
//     (exposes ONLY own slot + same-side modeled Link 16 / C2 peers; hides every
//     unperceived enemy truth entity).
//   - FogOfWarView: vsg::Command ImGui overlay that renders:
//       * Mode 0 (RefereeTruth): 0.000 ms no-op.
//       * Mode 1 (AgentFogOfWar): Agent status ribbon, pending C2 ROLE_QB banner,
//         projected 3-D FusionRecordV1 covariance rings, and bearing-only RWR/EO-IR strobes.
//       * Mode 2 (SplitComparison): Synchronized side-by-side Referee Truth (left) vs.
//         Strict Agent Fog-of-War (right) dual-reality tactical showcase with zero extra
//         3-D cloud/scene render pass cost.

#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "contracts/world_stream/FusionFrameV1.h"
#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "fsim/VehicleState.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fsim::ipc {
class WorldMirror;
}

namespace fsim::ui {

/// Compute strict Agent-legal 3-D slot visibility mask (`1` = visible, `0` = hidden).
/// Guarantees zero truth leakage: enemy slots are ALWAYS 0 in strict Agent Fog-of-War mode;
/// enemy presence is represented solely by own sensor detections, fused tracks, and DF rays.
std::vector<unsigned char> computeAgentVisibleSlots(
    std::size_t slotCount,
    int selectedSlot,
    const std::vector<unsigned char>& alive,
    const std::vector<MonitorGui::VehicleMeta>& meta,
    const ipc::TacticalOverlayFrameV1* tactical);

class FogOfWarView : public vsg::Inherit<vsg::Command, FogOfWarView> {
public:
    explicit FogOfWarView(std::shared_ptr<ViewerControls> controls);

    struct TruthEntity {
        std::uint32_t slot = 0;
        std::string name;
        std::string type;
        double relEastM = 0.0;
        double relNorthM = 0.0;
        double altitudeM = 0.0;
        double headingRad = 0.0;
        int side = 0; // 0=neutral, 1=blue, 2=red
        bool isMissile = false;
        bool isSelected = false;
    };

    struct AgentTrack {
        double relEastM = 0.0;
        double relNorthM = 0.0;
        double worldEcef[3] = {};
        float uncertaintyM = 450.0f;
        std::uint64_t trackId = 0;
        bool designated = false;
        bool linkOnly = false;
        int identity = 0; // 0=unknown, 2=friendly, 3=hostile
    };

    struct AgentBearingRay {
        double azNorthRad = 0.0; ///< Bearing clockwise from North in local EN plane
        double dirEcef[3] = {};
        bool isOptical = false;
        bool isWarning = false;
        bool hasLrfRange = false;
        float lrfRangeM = 0.0f;
        char label[24] = {};
    };

    /// Update snapshot data for the current frame (no-op when fogOfWarMode == RefereeTruth).
    void update(const ipc::WorldMirror* mirror,
                const ipc::AvionicsShowcaseFrameV1* avionics,
                const ipc::TacticalOverlayFrameV1* tactical,
                const std::vector<sim::VehicleState>* states,
                const std::vector<unsigned char>* alive,
                const std::vector<MonitorGui::VehicleMeta>* meta,
                int selectedSlot,
                const vsg::dmat4& viewMat,
                const vsg::dmat4& projMat,
                std::uint32_t width,
                std::uint32_t height,
                double simTime,
                std::uint32_t viewportX = 0u,
                std::uint32_t viewportY = 0u);

    void reset();
    void record(vsg::CommandBuffer&) const override;

    const std::vector<TruthEntity>& truthEntities() const noexcept { return truthEntities_; }
    const std::vector<AgentTrack>& agentTracks() const noexcept { return agentTracks_; }
    const std::vector<AgentBearingRay>& agentRays() const noexcept { return agentRays_; }

private:
    void drawAgentHudOverlay() const;
    void drawSplitComparisonCanvas() const;

    std::shared_ptr<ViewerControls> controls_;
    int activeMode_ = 0;
    int selectedSlot_ = -1;
    std::string selectedName_;
    double simTime_ = 0.0;
    bool hasOwn_ = false;
    sim::VehicleState ownState_{};
    vsg::dmat4 viewMat_{};
    vsg::dmat4 projMat_{};
    std::uint32_t originX_ = 0;
    std::uint32_t originY_ = 0;
    std::uint32_t width_ = 0;
    std::uint32_t height_ = 0;

    std::vector<TruthEntity> truthEntities_;
    std::vector<TruthEntity> agentPeerEntities_;
    std::vector<AgentTrack> agentTracks_;
    std::vector<AgentBearingRay> agentRays_;
    std::optional<ipc::TacticalRadarVolumeWireV1> ownRadar_;
    std::optional<ipc::AvionicsSmsCgWireV1> ownSmsCg_;
    std::unique_ptr<ipc::FusionRecordV1> fusionScratch_;
};

} // namespace fsim::ui
