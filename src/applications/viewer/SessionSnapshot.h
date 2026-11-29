#pragma once

// Normalized per-frame data contract shared by all viewer session sources
// (LiveMirror, Replay, Demo). Every source produces the exact same frame shape
// with zeroed dead slots, unified store/event/sidecar deltas, and an explicit
// reset reason so downstream visuals, camera, and HUD never branch on source mode.

#include "contracts/world_stream/CombatVfxLayoutV1.h"
#include "contracts/world_stream/DebrisLayoutV1.h"
#include "contracts/world_stream/SnapshotBatch.h"
#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "contracts/world_stream/WorldLayout.h"
#include "foundation/transport/CombatVfxSegmentV1.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "fsim/EnvironmentState.h"
#include "fsim/MissionSystems.h"
#include "fsim/Span.h"
#include "fsim/VehicleState.h"
#include "fsim/WeaponControls.h"
#include "visualization/scene/Sky.h"
#include "visualization/scene/VehicleVisuals.h"
#include "visualization/ui/MonitorGui.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fsim::app {

enum class SessionMode : std::uint8_t {
    LiveMirror = 0,
    Replay = 1,
    Demo = 2,
};

enum class SessionResetReason : std::uint8_t {
    None = 0,
    Initial = 1,
    ReplaySeek = 2,
    ReplayLoop = 3,
    WorldAttach = 4,
    WorldReplace = 5,
    WorldDetach = 6,
};

inline const char* sessionResetReasonName(SessionResetReason reason) noexcept {
    switch (reason) {
    case SessionResetReason::None: return "none";
    case SessionResetReason::Initial: return "initial";
    case SessionResetReason::ReplaySeek: return "replay_seek";
    case SessionResetReason::ReplayLoop: return "replay_loop";
    case SessionResetReason::WorldAttach: return "world_attach";
    case SessionResetReason::WorldReplace: return "world_replace";
    case SessionResetReason::WorldDetach: return "world_detach";
    }
    return "unknown";
}

/// Normalized per-slot entity metadata independent of live/replay/demo wire type.
struct VehicleSlotDescriptor {
    std::uint32_t id = 0;
    std::uint64_t generation = 0;
    bool alive = false;
    std::uint8_t controlLevel = 0;
    std::string name;
    std::string type;
    std::string model;
};

/// Normalized per-slot carried stores and weapon bay door positions.
struct StoreSlotUpdate {
    std::size_t slot = 0;
    std::vector<world::VehicleVisuals::Carried> carried;
    std::vector<std::pair<int, double>> bayDoors;
};

/// Publisher-initiated focus request (e.g. World::focusViewer in live mirror mode).
struct FocusRequest {
    std::uint32_t sequence = 0;
    std::uint32_t vehicleId = 0;
};

/// Interpolator diagnostic summary for telemetry logging (pose trace / probe).
struct InterpolatorMetrics {
    double renderSimTime = 0.0;
    double oldestSimTime = 0.0;
    double newestSimTime = 0.0;
    std::int64_t newestWallNs = 0;
    double pace = 1.0;
    std::size_t ringSize = 0;
};

/// Inputs supplied by the viewer loop to advance the active session source by one render frame.
struct SessionAdvanceInput {
    double frameSeconds = 0.0;
    double wallSeconds = 0.0;
    bool paused = false;
    double timeFactor = 1.0;
    bool singleStep = false;
    double seekTo = -1.0;
    int attachWorldIndex = -1;
    bool interpolate = true;
    bool shotsOnReplay = false;
    double nextShotReplayTime = -1.0;
};

/// Normalized per-frame output produced by any IViewerSessionSource implementation.
struct SessionFrame {
    SessionResetReason resetReason = SessionResetReason::None;
    bool hasBatch = false;
    bool newBatch = false;
    double simTime = 0.0;
    double renderTime = 0.0;
    double displaySimTime = 0.0;
    std::uint64_t sequence = 0;

    /// Latest raw snapshot batch owned by the source (dead/unpopulated slots are guaranteed zeroed).
    const sim::SnapshotBatch* rawBatch = nullptr;
    /// States to render this frame (interpolated if enabled, else rawBatch->states; dead slots guaranteed zeroed).
    Span<const sim::VehicleState> drawnStates{};
    const std::vector<unsigned char>* alive = nullptr;
    const std::vector<VehicleSlotDescriptor>* slots = nullptr;
    const std::vector<ui::MonitorGui::VehicleMeta>* vehicleMeta = nullptr;
    const std::vector<ipc::FlightStatus>* flightStatus = nullptr;
    const std::vector<std::array<double, sim::VehicleState::kMaxEngines>>* fuelFlows = nullptr;

    /// Table / entity / store / event deltas that occurred since the previous render frame.
    bool tableChanged = false;
    std::vector<std::size_t> newEntitySlots;
    std::vector<std::size_t> resetGenerationSlots;
    std::vector<StoreSlotUpdate> storeUpdates;
    std::vector<ipc::EngagementEvent> events;

    /// Weapon control surface snapshots (live/demo/replay unified; optional ahead frame for exact replay screenshots).
    bool hasWeaponControlsUpdate = false;
    double weaponControlsSimTime = 0.0;
    std::vector<ms::WeaponControlSnapshotV1> weaponControls;
    bool hasWeaponControlsAhead = false;
    double weaponControlsAheadSimTime = 0.0;
    std::vector<ms::WeaponControlSnapshotV1> weaponControlsAhead;

    /// Latest environment state to apply to scene weather/air/sun.
    std::optional<sim::EnvironmentState> environment;

    /// Companion / sidecar visual frames sampled at renderTime (nullptr when absent).
    const ipc::DebrisFrameV1* debrisFrame = nullptr;
    const ipc::CombatVfxFrameV1* combatVfxFrame = nullptr;
    const ipc::TacticalOverlayFrameV1* tacticalFrame = nullptr;
    const ipc::AvionicsShowcaseFrameV1* avionicsFrame = nullptr;

    /// Optional unconsumed publisher focus request (acknowledged back via IViewerSessionSource::acknowledgeFocus).
    std::optional<FocusRequest> pendingFocus;

    /// Source status and timeline metadata for MonitorGui & ViewerControls.
    bool hasSourceStatus = false;
    ui::MonitorGui::Source sourceStatus{};
    bool hasReplayRange = false;
    double replayStart = 0.0;
    double replayEnd = 0.0;
    double throughput = 0.0;

    /// CameraPreview sidecar lifecycle signals (live world attach/detach).
    std::string attachCameraPreviewWorld;
    bool detachCameraPreview = false;

    InterpolatorMetrics interpMetrics{};

    void clearPerFrameDeltas() {
        resetReason = SessionResetReason::None;
        hasBatch = false;
        newBatch = false;
        simTime = 0.0;
        renderTime = 0.0;
        displaySimTime = 0.0;
        sequence = 0;
        rawBatch = nullptr;
        drawnStates = {};
        alive = nullptr;
        slots = nullptr;
        vehicleMeta = nullptr;
        flightStatus = nullptr;
        fuelFlows = nullptr;
        tableChanged = false;
        newEntitySlots.clear();
        resetGenerationSlots.clear();
        storeUpdates.clear();
        events.clear();
        hasWeaponControlsUpdate = false;
        weaponControlsSimTime = 0.0;
        weaponControls.clear();
        hasWeaponControlsAhead = false;
        weaponControlsAheadSimTime = 0.0;
        weaponControlsAhead.clear();
        environment.reset();
        debrisFrame = nullptr;
        combatVfxFrame = nullptr;
        tacticalFrame = nullptr;
        avionicsFrame = nullptr;
        pendingFocus.reset();
        hasSourceStatus = false;
        sourceStatus = {};
        hasReplayRange = false;
        replayStart = 0.0;
        replayEnd = 0.0;
        throughput = 0.0;
        attachCameraPreviewWorld.clear();
        detachCameraPreview = false;
        interpMetrics = {};
    }
};

/// Convert a vehicle state from CG position to its airframe model origin (ipc::originEcef).
inline sim::VehicleState drawnStateFromCg(const sim::VehicleState& state, const double* derived) {
    sim::VehicleState drawn = state;
    ipc::originEcef(state, derived, drawn.positionEcef);
    return drawn;
}

/// True when an ECEF position vector is finite and lies above Earth's core threshold (> 100 km radius).
inline bool isValidEcefPosition(const double p[3]) noexcept {
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) &&
           (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) >= 1.0e10;
}

/// Extract currently carried stores (excluding releasing/released/jettisoned) for VehicleVisuals.
inline std::vector<world::VehicleVisuals::Carried> carriedStoresOf(const ipc::MissionStore* stores, std::size_t n) {
    std::vector<world::VehicleVisuals::Carried> out;
    if (!stores) return out;
    out.reserve(n);
    for (std::size_t k = 0; k < n; ++k) {
        const auto status = static_cast<ms::StoreStatus>(stores[k].status);
        const std::string card(stores[k].store, ::strnlen(stores[k].store, sizeof stores[k].store));
        if (card.empty() || status == ms::StoreStatus::Releasing || status == ms::StoreStatus::Released ||
            status == ms::StoreStatus::Jettisoned) {
            continue;
        }
        out.push_back({stores[k].station, world::VehicleVisuals::storeType(card)});
    }
    return out;
}

/// Extract per-station weapon bay door openings [0..1] for VehicleVisuals.
inline std::vector<std::pair<int, double>> bayDoorsOf(const ipc::MissionStore* stores, std::size_t n) {
    std::vector<std::pair<int, double>> out;
    if (!stores) return out;
    out.reserve(n);
    for (std::size_t k = 0; k < n; ++k) {
        out.emplace_back(stores[k].station, static_cast<double>(stores[k].bayDoors) / 255.0);
    }
    return out;
}

/// Format an environment one-liner for MonitorGui's world header.
inline std::string describeEnvironment(const sim::EnvironmentState& e, double simTime) {
    int day = 0;
    double hours = 0.0;
    world::utcOf(e.epochUtcSeconds + simTime, day, hours);
    char buf[256];
    std::snprintf(buf, sizeof buf,
                  "UTC day %d %02d:%02d  wind %.0f deg / %.1f m/s  turb %.2f  T0 %.1f K  p0 %.0f hPa  vis %.0f km",
                  day, static_cast<int>(hours), static_cast<int>((hours - std::floor(hours)) * 60.0),
                  e.windDirectionDeg, e.windSpeedMs, e.turbulence, e.temperatureSeaLevelK,
                  e.pressureSeaLevelPa / 100.0, e.visibilityM / 1000.0);
    return buf;
}

} // namespace fsim::app
