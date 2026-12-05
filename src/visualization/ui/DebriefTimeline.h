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
#include <filesystem>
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

/// Named highlight chapter marker on a replay timeline for instant 1-click seeking & camera framing.
struct DebriefChapter {
    std::string label;           ///< Short zh-CN pill label, e.g. "辽宁舰滑跃"
    std::string detail;          ///< Optional descriptive tooltip text
    double simTimeS = 0.0;       ///< Target simulation timestamp in seconds
    int followSlot = -1;         ///< Target vehicle slot (-1 = preserve current focus)
    double cameraDistM = 0.0;    ///< Optional close-up camera distance (<= 0 = unchanged)
    double cameraAzDeg = 148.0;  ///< Optional camera azimuth deg
    double cameraElDeg = 14.0;   ///< Optional camera elevation deg
};

/// Pending chapter seek & focus request emitted when a chapter jump chip is clicked.
struct DebriefSeekRequest {
    double simTimeS = -1.0;
    int followSlot = -1;
    double cameraDistM = 0.0;
    double cameraAzDeg = 148.0;
    double cameraElDeg = 14.0;
    std::string chapterLabel;
};

/// Stateful replay chapter marker bar controller rendered above the timeline scrubber.
class DebriefTimeline {
public:
    void setChapters(std::vector<DebriefChapter> chapters);
    const std::vector<DebriefChapter>& chapters() const noexcept { return chapters_; }
    bool hasChapters() const noexcept { return !chapters_.empty(); }
    void clearChapters() noexcept { chapters_.clear(); }

    /// Optional parent Live Scenario provenance metadata attached to a derived child replay run.
    void setDerivedRunProvenance(std::string parentScenarioTitle, std::string runId, std::uint64_t seed = 0) {
        parentScenarioTitle_ = std::move(parentScenarioTitle);
        derivedRunId_ = std::move(runId);
        derivedRunSeed_ = seed;
    }
    const std::string& parentScenarioTitle() const noexcept { return parentScenarioTitle_; }
    const std::string& derivedRunId() const noexcept { return derivedRunId_; }
    std::uint64_t derivedRunSeed() const noexcept { return derivedRunSeed_; }

    /// Queue a chapter seek request programmatically or from UI click.
    void requestSeek(const DebriefChapter& chapter) const;

    /// Consume a pending chapter seek request (returns true if one was queued).
    bool takeSeekRequest(DebriefSeekRequest& out) const;

    /// Render the sleek horizontal Chapter Jump Chips strip above the timeline scrubber.
    /// If a chip is clicked, queues `pendingSeek_` and (if `clickedOut != nullptr`) writes the chapter.
    /// Returns true if a chip was clicked during this frame.
    bool drawChapterBar(double currentSimTimeS, float availWidth, float scale,
                        DebriefChapter* clickedOut = nullptr) const;

    /// Curated default chapter markers for known showcase `.fsrec` recordings (empty if unknown).
    static std::vector<DebriefChapter> defaultChaptersForReplay(const std::filesystem::path& fsrecPath);

private:
    std::vector<DebriefChapter> chapters_;
    std::string parentScenarioTitle_;
    std::string derivedRunId_;
    std::uint64_t derivedRunSeed_ = 0;
    mutable bool hasPendingSeek_ = false;
    mutable DebriefSeekRequest pendingSeek_{};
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
