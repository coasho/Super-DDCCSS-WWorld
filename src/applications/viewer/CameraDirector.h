#pragma once

// State / Policy Controller for viewer camera selection, unified weapon-launch
// auto-follow (identical across LiveMirror and Replay), smooth vehicle transitions,
// rocket detonation freeze-in-place, aircraft breakup debris glide, and StrikeCapture.
//
// Core decision logic (evaluateFrame) produces a pure CameraFramePlan with zero
// Vulkan/window dependency so every transition rule is directly unit-testable.

#include "applications/viewer/SessionSnapshot.h"
#include "applications/viewer/StrikeCapture.h"
#include "visualization/scene/CameraController.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/maths/vec3.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace fsim::ipc {
class WorldMirror;
}

namespace fsim::app {

struct CameraDirectorConfig {
    std::size_t capacity = 256;
    int initialFollowSlot = 0;
    double defaultChaseDistanceM = 40.0;
    bool isDemo = false;
};

struct CameraFrameContext {
    const SessionFrame& frame;
    ui::ViewerControls& controls;
    world::CameraController::Mode cameraMode = world::CameraController::Mode::Orbit;
    double cameraDistanceM = 40.0;
    double cameraTargetDistanceM = 40.0;
    bool cameraHasTarget = false;
    vsg::dvec3 cameraCenterEcef{0.0, 0.0, 0.0};
    vsg::dvec3 cameraFocusEcef{0.0, 0.0, 0.0};
    std::function<bool(std::size_t)> isRocketVisual;
    std::function<double(std::size_t)> targetReachM;
    std::function<std::optional<double>(double latRad, double lonRad)> groundHeightM;
    const vsg::EllipsoidModel* ellipsoid = nullptr;
    StrikeCapture* strikeCapture = nullptr;
    const ipc::WorldMirror* liveMirror = nullptr;
};

struct CameraFramePlan {
    int selectedSlot = -1;
    const sim::VehicleState* target = nullptr;
    bool targetPosePending = false;
    double targetRadiusM = 0.0;

    std::optional<std::uint32_t> acknowledgeFocusSeq;
    bool beginVehicleTransition = false;
    double transitionDurationS = 0.55;
    vsg::dvec3 transitionCarryVelEcef{0.0, 0.0, 0.0};

    bool holdAtFocus = false;
    bool jumpFreeFocus = false;
    double jumpMaxDistanceM = 0.0;
    vsg::dvec3 holdAtEcef{0.0, 0.0, 0.0};

    bool driftFocus = false;
    vsg::dvec3 driftDeltaEcef{0.0, 0.0, 0.0};

    bool resetView = false;
    bool strikeFailed = false;
};

class CameraDirector {
public:
    explicit CameraDirector(CameraDirectorConfig config);

    /// Record a native detonation event for post-impact freeze vs. debris-glide discrimination.
    void recordDetonation(const ipc::EngagementEvent& event);

    /// Reset all transient camera, auto-follow, death-glide, and detonation memory cleanly.
    void reset(SessionResetReason reason);

    /// Suppress publisher-initiated `World::focusViewer` hijacks during the initial spawn window
    /// of a restarted scenario (preserves user's camera mode, distance, angles, and followed entity).
    void setSuppressInitialFocus(bool suppress) noexcept { suppressInitialFocus_ = suppress; }
    bool suppressInitialFocus() const noexcept { return suppressInitialFocus_; }

    /// Evaluate camera focus, unified auto-follow, transitions, and death glide for one frame.
    CameraFramePlan evaluateFrame(const CameraFrameContext& ctx);

    /// Apply a computed CameraFramePlan to the live CameraController.
    static void applyPlan(const CameraFramePlan& plan, world::CameraController& camera, double frameSeconds);

    bool hadFollowedVehicle() const noexcept { return hadFollowedVehicle_; }
    bool deathGlideActive() const noexcept { return deathGlideActive_; }
    bool cameraHeldAfterDeath() const noexcept { return cameraHeldAfterDeath_; }
    int lastSelectedSlot() const noexcept { return lastSelectedSlot_; }
    std::uint32_t lastFollowedVehicleId() const noexcept { return lastFollowedVehicleId_; }

private:
    struct RecentDetonation {
        std::uint32_t slot = 0;
        double simTime = 0.0;
        vsg::dvec3 posEcef{0.0, 0.0, 0.0};
        double amountKg = 0.0;
    };

    const RecentDetonation* findRecentDetonation(int slot, double clockS, const vsg::dvec3* refPos) const noexcept;
    void updateKnownPositions(const SessionFrame& frame);
    bool isWeaponSlot(const SessionFrame& frame,
                      std::size_t idx,
                      const std::function<bool(std::size_t)>& isRocketVisual,
                      bool includeBombs) const;

    CameraDirectorConfig config_;
    bool followPending_ = false;
    bool hadFollowedVehicle_ = false;
    bool cameraHeldAfterDeath_ = false;
    bool deathGlideActive_ = false;
    bool deathGlideSawDebris_ = false;
    bool lastFollowedWasRocket_ = false;
    bool closeInPending_ = false;

    int prevCameraTargetSlot_ = -1;
    std::uint32_t prevCameraTargetId_ = 0;
    int lastSelectedSlot_ = -1;
    std::uint32_t lastFollowedVehicleId_ = 0;
    int strikeSelected_ = -1;

    int focusDeferFrames_ = 0;
    bool suppressInitialFocus_ = false;
    bool autoFollowPrimed_ = false;
    int autoFollowDeferFrames_ = 0;
    std::vector<std::uint32_t> autoFollowSeenVehicleId_;

    vsg::dvec3 lastLiveVelEcef_{0.0, 0.0, 0.0};
    double deathClockS_ = 0.0;
    double lastGlideClockS_ = 0.0;
    std::vector<vsg::dvec3> lastLivePosEcef_;
    std::vector<unsigned char> hasLastLivePos_;
    std::vector<RecentDetonation> recentDetonations_;
};

} // namespace fsim::app
