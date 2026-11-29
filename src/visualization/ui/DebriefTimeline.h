#pragma once

// VIS-M15 Tacview-Grade .fsrec Debrief Event Timeline:
// Extracts chronological tactical, sensor, countermeasure, weapon, and damage
// events directly from native Recording (.fsrec) and companion replay streams
// (.tact, .vfx, .m15) for color-coded timeline markers and click-to-jump-and-focus.

#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/CombatVfxSegmentV1.h"
#include "foundation/transport/Recording.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"

#include <cstdint>
#include <string>
#include <vector>

namespace fsim::ui {

enum class DebriefEventKind : std::uint8_t {
    Detect = 0,         ///< First confirmed radar/optical detection
    Lock = 1,           ///< Radar STT lock or illumination
    Jam = 2,            ///< EA jammer emission / receiver jammed
    C2Consent = 3,      ///< C2 ROLE_QB consent request / task
    Launch = 4,         ///< Missile / store launch
    Countermeasure = 5, ///< Chaff / flare dispense burst
    GunBurst = 6,       ///< Cannon burst firing
    Detonation = 7,     ///< Proximity fuze / warhead detonation
    ComponentKill = 8,  ///< Fire / crew loss / internal component kill
    BreakupImpact = 9,  ///< Structural separation / breakup / impact
};

struct DebriefEvent {
    double simTime = 0.0;
    std::uint32_t slot = 0;
    DebriefEventKind kind = DebriefEventKind::Detect;
    std::string label;
};

/// Human-readable Chinese category tag for timeline tooltips and event list.
const char* debriefKindName(DebriefEventKind kind) noexcept;

/// Packed RGBA colour (matching ImU32) for timeline marker pins.
std::uint32_t debriefKindColor(DebriefEventKind kind) noexcept;

/// Clamp replay-only playback speed to the supported [0.05x .. 2.0x] range.
float clampReplaySpeed(float speed) noexcept;

/// Extract a deduplicated, chronologically sorted debrief timeline from loaded replay streams.
std::vector<DebriefEvent> extractDebriefEvents(
    const ipc::Recording& recording,
    const ipc::TacticalOverlayReplayV1* tactical = nullptr,
    const ipc::CombatVfxReplayV1* combatVfx = nullptr,
    const ipc::AvionicsShowcaseReplayV1* avionics = nullptr);

} // namespace fsim::ui
