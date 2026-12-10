#pragma once

#include "contracts/world_stream/WorldLayout.h"
#include "contracts/world_stream/SnapshotBatch.h"
#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace fsim::ui {

/// ImGui monitor + vehicle list layers (design 9.5). A vsg::Command recorded
/// by vsgImGui::RenderImGui each frame; it reads the latest snapshot batch the
/// viewer loop has set and edits ViewerControls.
class MonitorGui : public vsg::Inherit<vsg::Command, MonitorGui> {
public:
    MonitorGui(std::shared_ptr<ViewerControls> controls, std::string aircraft);

    /// Called by the viewer loop before recording each frame.
    void setBatch(const sim::SnapshotBatch* batch) { batch_ = batch; }

    /// Where the vehicles come from: the built-in demo or a mirrored world.
    struct Source {
        bool mirror = false;
        bool attached = false;
        std::string world;              ///< world name (mirror) or aircraft (demo)
        double ageSeconds = 0.0;        ///< since the last publish
        bool publisherAlive = false;
        double simTime = 0.0;
        double vehicleStepsPerSecond = 0.0;
        std::string environment;        ///< one-line summary
        std::vector<std::string> available; ///< worlds seen in the registry while waiting
    };
    void setSource(Source source) { source_ = std::move(source); }

    /// Authoritative Live Calculation vs Derived Child Replay context displayed in the Top Bar
    /// so the user NEVER mistakes a derived replay for real-time live simulation.
    struct ExecutionContext {
        bool isDerivedReplay = false;    ///< false = Live Real-Time Calculation; true = Derived Child Replay
        std::string scenarioId;          ///< Parent Live Scenario ID (e.g. "plan_carrier_group")
        std::string scenarioTitle;       ///< Human-readable Live Scenario title
        std::string childRunId;          ///< Derived run ID when isDerivedReplay == true
        std::uint64_t seed = 0;          ///< Active simulation RNG seed
        bool hasSeed = false;            ///< True when seed is known/active
        bool isRecordingDerived = false; ///< True when live run is simultaneously recording a derived replay
    };
    void setExecutionContext(ExecutionContext ctx) {
        execCtx_ = std::move(ctx);
        debriefTimeline_.setDerivedRunProvenance(execCtx_.scenarioTitle, execCtx_.childRunId, execCtx_.seed);
    }
    const ExecutionContext& executionContext() const noexcept { return execCtx_; }

    /// Per-slot identity (mirror mode); empty = "v<i>" for every slot.
    struct VehicleMeta {
        std::string name, type;
        bool alive = true;
        const char* level = "";
    };
    void setVehicles(std::vector<VehicleMeta> vehicles) { vehicles_ = std::move(vehicles); }
    const std::vector<VehicleMeta>& vehicles() const noexcept { return vehicles_; }

    /// Each slot's flight status as the world's Vehicle Interface has it (mirror mode: the mirror's, read with the
    /// batch; null: none known - the demo, a replay). docs/architecture/modules/simulation/vehicle-interface.md, 7.3.
    void setStatus(const std::vector<ipc::FlightStatus>* status) { status_ = status; }
    /// What a status calls for: 0 nothing, 1 a caution (low on energy: flown on its speed floor), 2 a warning (it
    /// deviates from the altitude it commands; a wing upset, far past its angle-of-attack limit). `word`, where given:
    /// what to say of it (the gravest), empty for 0.
    static int severity(const ipc::FlightStatus& status, const char** word = nullptr) noexcept;

    /// Distinct tactical icon category for entity and sensor-track labels.
    enum class LabelGlyph : std::uint8_t {
        Auto = 0,              ///< Legacy fallback inferred from iconKind (0..4)
        Fighter = 1,           ///< Swept-wing jet fighter
        Attack = 2,            ///< Straight-wing close air support / attack aircraft
        Awacs = 3,             ///< Early warning aircraft with overhead rotodome
        Bomber = 4,            ///< Heavy multi-engine strategic bomber
        Transport = 5,         ///< High-wing T-tail airlifter / cargo aircraft
        Tanker = 6,            ///< Aerial refueling tanker with aft boom
        Recon = 7,             ///< High-aspect long-wing ISR / reconnaissance aircraft
        ElectronicWarfare = 8, ///< Electronic warfare aircraft with RF emission waves
        Helicopter = 9,        ///< Rotorcraft with crossed main rotor & tail boom
        Multirotor = 10,       ///< Quadrotor / multirotor frame
        Uav = 11,              ///< Unmanned fixed-wing V-tail drone
        LightGa = 12,          ///< Light propeller / general aviation aircraft
        Missile = 13,          ///< Guided air-to-air / cruise missile
        BombStore = 14,        ///< Unguided bomb or jettisoned store
        RadarTrack = 15,       ///< Confirmed radar track (sweep wedge + blip)
        RadarLock = 16,        ///< Designated / STT locked track (lock brackets + reticle)
        RadarEcho = 17,        ///< Unconfirmed raw radar dwell echo / clutter / chaff
        LinkTrack = 18,        ///< Datalink / Link 16 peer track
        FusedTrack = 19,       ///< Multi-sensor fused track
    };

    /// Classify a vehicle or weapon type/name into a distinct tactical label icon.
    static LabelGlyph classifyVehicleGlyph(std::string_view type, std::string_view name = {}) noexcept;

    /// Screen-space known-entity / radar-track labels for this frame (window pixels).
    /// When `offscreen` is true, MonitorGui pins a sleek directional indicator at the safe viewport edge.
    struct Label {
        float x = 0.0f, y = 0.0f;
        std::string text;
        bool selected = false;
        int severity = 0;          ///< severity() of own vehicle: amber (1) or red (2)
        std::uint8_t iconKind = 0; ///< Affiliation/palette: 0=neutral, 1=blue, 2=red, 3=weapon, 4=sensor track
        bool offscreen = false;    ///< outside camera frustum or behind eye -> render edge directional badge
        float dirX = 0.0f, dirY = 0.0f; ///< unit screen direction from viewport center toward off-screen entity
        float rangeKm = -1.0f;     ///< slant range in km (shown on edge indicator when >= 0)
        LabelGlyph glyph = LabelGlyph::Auto; ///< Distinct silhouette/sensor icon
        bool tacviewGlyph = false; ///< Tacview BVR constant-screen-pixel silhouette centered at (x, y)
        bool hasVelocityVec = false; ///< Projected 3-D velocity leader vector from (x, y) -> (velTipX, velTipY)
        float velTipX = 0.0f, velTipY = 0.0f;
        int vehicleSlot = -1;            ///< Backed live vehicle slot (>= 0) for interactive double-click lock/jump
        std::uint32_t carrierId = 0u;    ///< Backed live carrier ID (> 0) for interactive double-click lock/jump
        bool hasWorldPos = false;        ///< True when worldPosEcef holds a valid 3-D ECEF point (e.g. sensor track Free jump)
        double worldPosEcef[3] = {0.0, 0.0, 0.0};
    };
    /// Project a 3-D ECEF position into a Label's on-screen coordinates or off-screen edge direction.
    static void projectLabel(const vsg::dvec3& posEcef, const vsg::dmat4& view, const vsg::dmat4& proj,
                             std::uint32_t width, std::uint32_t height, Label& out) noexcept;
    void setLabels(std::vector<Label> labels) { labels_ = std::move(labels); }
    void setDebriefEvents(std::vector<DebriefEvent> events) { debriefEvents_ = std::move(events); }
    const std::vector<DebriefEvent>& debriefEvents() const noexcept { return debriefEvents_; }
    void appendDebriefEvent(DebriefEvent ev) { debriefEvents_.push_back(std::move(ev)); }
    void setReplayChapters(std::vector<DebriefChapter> chapters) { debriefTimeline_.setChapters(std::move(chapters)); }
    const std::vector<DebriefChapter>& replayChapters() const noexcept { return debriefTimeline_.chapters(); }
    bool takeChapterSeekRequest(DebriefSeekRequest& out) const { return debriefTimeline_.takeSeekRequest(out); }
    DebriefTimeline& debriefTimeline() noexcept { return debriefTimeline_; }
    const DebriefTimeline& debriefTimeline() const noexcept { return debriefTimeline_; }
    void setEngineeringSummary(std::string summary) { engineeringSummary_ = std::move(summary); }
    void setAgentVisibleMask(std::vector<unsigned char> mask) { agentVisibleMask_ = std::move(mask); }
    /// Display a brief status toast banner above the replay bar (e.g. Tacview ACMI export receipt).
    void setReplayStatusToast(std::string message, double durationSeconds = 5.0, bool isError = false);

    void record(vsg::CommandBuffer&) const override;

private:
    void drawMonitor() const;
    void drawReplayBar() const;
    void drawVehicleList() const;
    /// A vehicle's flight status, as items along a line; `state`: its abnormal state's word first.
    void drawStatus(const sim::VehicleState& s, const ipc::FlightStatus& status, bool state) const;

    void drawLabels() const;

    std::shared_ptr<ViewerControls> controls_;
    std::string aircraft_;
    const sim::SnapshotBatch* batch_ = nullptr;
    std::vector<Label> labels_;
    std::vector<DebriefEvent> debriefEvents_;
    DebriefTimeline debriefTimeline_;
    std::string engineeringSummary_;
    std::vector<unsigned char> agentVisibleMask_;
    Source source_;
    ExecutionContext execCtx_;
    std::vector<VehicleMeta> vehicles_;
    const std::vector<ipc::FlightStatus>* status_ = nullptr;
    // Cached first-click target so fast-moving entity labels still trigger double-click reliably even if the pill shifts slightly.
    mutable double lastLabelClickWallS_ = -10.0;
    mutable float lastLabelClickX_ = 0.0f;
    mutable float lastLabelClickY_ = 0.0f;
    mutable int lastLabelClickSlot_ = -1;
    mutable std::uint32_t lastLabelClickCarrierId_ = 0u;
    mutable bool lastLabelClickHasPos_ = false;
    mutable double lastLabelClickWorldPos_[3] = {0.0, 0.0, 0.0};
    std::string replayToastMessage_;
    double replayToastExpiresWallS_ = 0.0;
    bool replayToastIsError_ = false;
};

} // namespace fsim::ui
