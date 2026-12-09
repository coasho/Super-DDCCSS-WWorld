#pragma once

#include "fsim/VehicleState.h"

#include <vsg/all.h>

#include <functional>
#include <optional>

namespace fsim::world {

/// Mouse-driven camera (design 8.2 "Cameras") with the feel of
/// OpenSceneGraph's manipulators. The eye sits on a sphere (azimuth,
/// elevation, distance) around a focus: the followed vehicle, or, in Free
/// mode and while no vehicle exists, a point on the globe. Mouse deltas are
/// window-normalised, so the response is the same at any window size or DPI.
///
/// The bindings:
///
///   left drag          rotate the view around the focus (middle drag too)
///   space + left drag  pan: the ground follows the cursor - detached only; locked
///                      to a vehicle the camera only rotates (and zooms) about it
///   wheel              zoom 12 % per notch, smoothed, towards the point under the
///                      cursor where that is on (osgEarth's zoomToMouse)
///   r / GUI            reset the view
///
/// The right button is deliberately left alone and the wheel does the zooming.
///
/// Dragging the globe rotates the focus about the centre of the Earth rather
/// than displacing it and reprojecting through latitude/longitude, and turns
/// the view by the same rotation: longitude is singular at the poles, and the
/// old scheme let a drag there spin the world.
///
/// The eye never goes below the terrain when a ground query is installed.
///
/// Modes:
///  - Chase:    azimuth relative to the vehicle's heading (view turns with the aircraft)
///  - Orbit:    azimuth relative to north (view stays put while the aircraft turns)
///  - Overview: straight down from `distance x 10`, north up
///  - Free:     detached: orbit a point on the globe that the left button moves
class CameraController : public vsg::Inherit<vsg::Visitor, CameraController> {
public:
    enum class Mode { Chase, Orbit, Overview, Free };
    static constexpr int kModeCount = 4;

    /// Terrain height (metres above the ellipsoid) at a position, or nullopt
    /// when unknown yet. Must not block (render thread).
    using GroundQuery = std::function<std::optional<double>(double latitudeRad, double longitudeRad)>;

    CameraController(vsg::ref_ptr<vsg::Camera> camera, vsg::ref_ptr<vsg::LookAt> lookAt,
                     vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid);

    void setMode(Mode mode);
    Mode mode() const noexcept { return mode_; }
    /// Align Chase/Orbit camera reference frame with the followed vehicle's 3-D nose sightline (pitch, yaw, roll).
    void setAlignWithNose(bool on) noexcept;
    bool alignWithNose() const noexcept { return alignWithNose_; }
    /// Smoothly blend camera eye/focus/up from the current viewpoint onto a newly followed vehicle over `durationS`.
    /// `carryVelocityEcef` advances the starting viewpoint during the blend so fast aircraft -> missile switches
    /// glide off the moving launcher instead of lagging behind a static world point.
    void beginVehicleTransition(double durationS = 0.65,
                                const vsg::dvec3& carryVelocityEcef = vsg::dvec3(0.0, 0.0, 0.0)) noexcept;
    void cancelVehicleTransition() noexcept { transActive_ = false; }
    void setGroundQuery(GroundQuery query) { ground_ = std::move(query); }

    /// Zoom towards whatever the pointer is over (osgEarth's zoomToMouse).
    /// On, as osgEarth has it. Sliding the globe to hold a point under the
    /// cursor is the whole point of the feature; what used to read as the
    /// wheel spinning the planet was the focus being thrown the whole way
    /// there in one frame, which it no longer is.
    void setZoomToCursor(bool on) noexcept { zoomToCursor_ = on; }
    bool zoomToCursor() const noexcept { return zoomToCursor_; }

    /// Initial/default distance behind and above; also the "reset" state.
    void setChaseOffset(double distanceM, double elevationDeg = 14.0, double azimuthDeg = 180.0);
    /// Override only the initial viewing angles without altering resetView()'s canonical tail-chase defaults.
    void setInitialAngles(double elevationDeg, double azimuthDeg) noexcept;

    /// How big the followed vehicle is drawn: the furthest its model reaches
    /// from its reference point (m; 0 = not known). The closest the camera
    /// comes to it, and how high the eye keeps over the ground at close
    /// range, scale with it below full size, so a 9 cm quadrotor can be
    /// followed as closely as an airliner is; a full-size vehicle keeps the
    /// fixed limits.
    void setTargetRadius(double radiusM) noexcept { targetRadius_ = radiusM > 0.0 ? radiusM : 0.0; }

    /// The angle the detached camera looks down at the ground from, in degrees
    /// above the focus' horizon, and what resetView() returns to while nothing
    /// is being followed.
    ///
    /// It is not the chase offset's angle. Sitting 14 degrees above an
    /// aircraft is a good way to watch an aircraft; pointing a camera at the
    /// ground from 14 degrees is a good way to look at the horizon. Sharing
    /// one default between them meant that zooming back in from orbit - where
    /// the view is levelled off over its focus - ended with the camera aimed
    /// at the horizon rather than at the ground it had been sent to.
    void setDetachedElevation(double elevationDeg) noexcept;
    /// Detach and look at a geodetic point from a given distance and angles (scripted views, screenshots).
    void setFreeView(double latitudeDeg, double longitudeDeg, double altitudeM, double distanceM, double azimuthDeg = 180.0, double elevationDeg = 45.0);
    /// Place the detached Free camera at orbital altitude above (centerLatDeg, centerLonDeg) looking directly through the
    /// WGS-84 Earth center so an empty scenario frames the complete 3-D planet centered in the active viewport sub-rect.
    void frameWholeEarth(double centerLatDeg = 22.0, double centerLonDeg = 112.0, double altitudeM = 26500000.0);
    void zoom(double factor) noexcept;
    /// Turn round what it looks at, as a sideways drag does (scripted views, screenshots).
    void turn(double radians) noexcept;
    void resetView() noexcept;

    /// Snapshot of user camera state preserved across same-scenario restarts.
    struct ViewSnapshot {
        bool valid = false;
        Mode mode = Mode::Orbit;
        bool alignWithNose = false;
        double azimuth = 3.14159265358979323846;
        double elevation = 0.244;
        double shownElevation = 0.244;
        double distance = 40.0;
        double targetDistance = 40.0;
        double defaultAzimuth = 3.14159265358979323846;
        double defaultElevation = 0.244;
        double defaultDistance = 40.0;
        double panRight = 0.0;
        double panUp = 0.0;
        vsg::dvec3 focus{6378137.0, 0.0, 0.0};
        vsg::dvec3 lastTargetPos{0.0, 0.0, 0.0};
        bool heldAltitude = false;
        double smoothedHeading = 0.0;
        bool haveHeading = false;
    };

    /// Capture complete camera mode, distance, angles, pan, and free-focus pose.
    ViewSnapshot captureViewSnapshot() const noexcept;
    /// Restore a previously captured camera state verbatim (no reset/zoom snap).
    void restoreViewSnapshot(const ViewSnapshot& snap) noexcept;

    /// Where the camera looks while no vehicle is followed (Free mode / no vehicle).
    void setFocus(const vsg::dvec3& ecef) noexcept { focus_ = ecef; }
    /// Hold the detached camera at an exact 3-D ECEF point (preserving altitude, e.g. final moment of a destroyed aircraft).
    void holdAt(const vsg::dvec3& ecef) noexcept { focus_ = ecef; lastTargetPos_ = ecef; heldAltitude_ = true; }
    /// Jump the detached Free camera cleanly to an entity/track 3-D ECEF point, clearing pan offset and clamping distant zoom.
    void jumpFreeFocusTo(const vsg::dvec3& ecef, double maxFramingDistanceM = 0.0) noexcept;
    /// Freeze the camera at an exact 3-D detonation point and smoothly widen framing distance so the explosion stays visible.
    /// Restores the prior chase distance automatically once a live vehicle is followed again (unless the user zooms manually).
    void holdAtExplosion(const vsg::dvec3& ecef, double minDistanceM = 0.0) noexcept;
    /// Smoothly carry a held focus along with dispersing wreckage before coming to rest.
    void driftFocus(const vsg::dvec3& deltaEcef) noexcept {
        if (heldAltitude_) {
            focus_ += deltaEcef;
            lastTargetPos_ = focus_;
        }
    }
    bool hasTarget() const noexcept { return hasTarget_; }
    const vsg::dvec3& focus() const noexcept { return focus_; }

    /// Set the active 3-D viewport sub-rectangle in physical window pixels used to normalise mouse events.
    void setInputViewportRect(int x, int y, std::uint32_t width, std::uint32_t height) noexcept {
        inputX_ = x;
        inputY_ = y;
        inputWidth_ = width;
        inputHeight_ = height;
    }
    /// Set the physical window input extent (pixels) used to normalise mouse events when 3-D render resolution differs from swapchain extent.
    void setInputViewport(std::uint32_t width, std::uint32_t height) noexcept {
        setInputViewportRect(0, 0, width, height);
    }
    int inputViewportX() const noexcept { return inputX_; }
    int inputViewportY() const noexcept { return inputY_; }
    std::uint32_t inputViewportWidth() const noexcept { return inputWidth_; }
    std::uint32_t inputViewportHeight() const noexcept { return inputHeight_; }

    /// Per-frame update. `target` is the followed vehicle's latest state, or
    /// null when there is none (the camera then orbits its focus point).
    void update(const sim::VehicleState* target, double dtSeconds);

    // VSG event handling (render thread). Events already consumed by ImGui are ignored.
    void apply(vsg::KeyPressEvent& e) override;
    void apply(vsg::KeyReleaseEvent& e) override;
    void apply(vsg::ButtonPressEvent& e) override;
    void apply(vsg::ButtonReleaseEvent& e) override;
    void apply(vsg::MoveEvent& e) override;
    void apply(vsg::ScrollWheelEvent& e) override;

    static const char* modeName(Mode m) noexcept;

    double distance() const noexcept { return distance_; }
    double targetDistance() const noexcept { return targetDistance_; } ///< where a zoom under way is going
    double azimuthDeg() const noexcept { return azimuth_ * 57.29577951308232; }
    double elevationDeg() const noexcept { return elevation_ * 57.29577951308232; }
    /// What was actually drawn last frame, after terrain clearance had its
    /// say. elevationDeg() is only what was asked for; when the two differ it
    /// is this one that is on screen.
    double shownElevationDeg() const noexcept { return shownElevation_ * 57.29577951308232; }
    /// Free-style input is active (Free mode, or no vehicle to follow).
    bool detached() const noexcept { return mode_ == Mode::Free || !hasTarget_; }

    /// Where the ray through the cursor meets the ellipsoid, or nothing when
    /// it misses the globe.
    std::optional<vsg::dvec3> groundUnderCursor() const;

private:
    void normalised(int x, int y, double& nx, double& ny) const;
    void rotate(double dxNdc, double dyNdc);
    void orbitGlobe(double dxNdc, double dyNdc);
    bool isOrbitalGlobeDistance() const noexcept;
    void moveFocus(int x0Px, int y0Px, int x1Px, int y1Px, double dxNdc, double dyNdc);
    std::optional<vsg::dvec3> horizontalPlanePoint(int x, int y, const vsg::dvec3& planeOrigin,
                                                   const vsg::dvec3& planeNormal) const;
    /// How the view is meant to behave when the focus moves. Azimuth and
    /// elevation are measured against the focus' own east/north/up, and that
    /// frame is rebuilt from the Earth's axis at every position - near a pole
    /// it swings hard - so moving the focus without saying what should happen
    /// to the view leaves it at the mercy of the frame.
    enum class Carry {
        WithGround, ///< the view turns with the focus: dragging the globe keeps the same view of the ground
        InWorld     ///< the view direction is held fixed in world terms: zooming must not rotate the camera
    };
    void moveFocusTo(const vsg::dvec3& newFocus, Carry carry);
    /// Slide the focus so the point under the cursor keeps its place on screen
    /// as the distance changes (osgEarth's zoomToMouse).
    void zoomTowardsCursor(double fromDistance, double toDistance);
    /// Carry the focus a frame's worth of the way towards the wheel's target.
    void followZoomTarget(double fromDistance, double toDistance);
    void localFrame(const vsg::dvec3& pos, vsg::dvec3& east, vsg::dvec3& north, vsg::dvec3& up) const;
    /// The closest the camera may come: to a followed vehicle (by its size)
    /// or to the ground point it orbits.
    double minDistance() const noexcept;

    vsg::ref_ptr<vsg::Camera> camera_;
    vsg::ref_ptr<vsg::LookAt> lookAt_;
    vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid_;
    GroundQuery ground_;
    Mode mode_ = Mode::Chase;
    bool hasTarget_ = false;
    double targetRadius_ = 0.0; ///< see setTargetRadius()

    // View offset in the local frame of the focus.
    double azimuth_ = 3.14159265358979323846; ///< 0 = looking from ahead, pi = from behind
    /// What the last frame actually drew, after the distance tilt and terrain
    /// clearance had their say. Those are functions of where the camera is,
    /// not things the user asked for, so they are never folded back into
    /// elevation_ - that turned the view a degree at a time and never turned
    /// it back. A drag starts from this instead, so there is no dead zone.
    double shownElevation_ = 0.0;
    double elevation_ = 0.244;                ///< radians above the horizontal (14 deg)
    double distance_ = 40.0, targetDistance_ = 40.0;
    double preHoldDistance_ = 40.0;
    bool hasPreHoldDistance_ = false;
    double defaultAzimuth_ = 3.14159265358979323846, defaultElevation_ = 0.244, defaultDistance_ = 40.0;
    double detachedElevation_ = 0.785; ///< 45 deg: looking down at the ground, not across it
    double panRight_ = 0.0, panUp_ = 0.0;     ///< look-at offset in the eye's screen plane, metres
    vsg::dvec3 focus_{6378137.0, 0.0, 0.0};   ///< ECEF focus for the detached camera
    vsg::dvec3 lastTargetPos_{};              ///< where the followed vehicle was (Free mode starts there)
    bool heldAltitude_ = false;               ///< a free view's point in the air (setFreeView): not put on the ground

    // Heading smoothing for Chase so the view does not twitch with the aircraft.
    double smoothedHeading_ = 0.0;
    double detachedHeading_ = 0.0;
    bool haveHeading_ = false;
    bool adoptHeadingOnAttach_ = false;
    bool foldedHeadingOnDetach_ = false;
    // 3-D nose sightline basis (forward, right, dorsal up) when alignWithNose_ is enabled.
    bool alignWithNose_ = false;
    bool haveAttitude_ = false;
    vsg::dvec3 attFwd_{1.0, 0.0, 0.0}, attRight_{0.0, 1.0, 0.0}, attUp_{0.0, 0.0, 1.0};
    // Smooth eased transition when switching focus between live vehicles (e.g. aircraft -> launched missile).
    bool transActive_ = false;
    double transElapsed_ = 0.0, transDuration_ = 0.65;
    vsg::dvec3 transFromEye_{}, transFromCenter_{}, transFromUp_{0.0, 0.0, 1.0};
    vsg::dvec3 transCarryVel_{0.0, 0.0, 0.0};
    // Saved body-relative view before a death-detach converts azimuth/elevation to frozen world ENU.
    bool savedBodyViewValid_ = false;
    double savedBodyAzimuth_ = 3.14159265358979323846, savedBodyElevation_ = 0.244, savedBodyDistance_ = 40.0;
    bool resetWhileDetached_ = false;

    // Mouse state (window pixels; converted to normalised coordinates per event)
    bool leftDown_ = false, middleDown_ = false, rightDown_ = false;
    bool spaceDown_ = false; ///< space held: a left drag pans
    bool zoomToCursor_ = true;
    // Where the wheel is taking the focus, and how much of the way to let it
    // go. Held across frames so the focus travels in step with the distance
    // rather than jumping the whole way the moment the wheel turns.
    vsg::dvec3 zoomTarget_{0.0, 0.0, 0.0};
    double zoomShare_ = 0.0; ///< 0 = no target

    int lastX_ = 0, lastY_ = 0;
    int inputX_ = 0, inputY_ = 0;
    std::uint32_t inputWidth_ = 0, inputHeight_ = 0;
    // Last frame's view vectors, for screen-plane operations.
    vsg::dvec3 viewRight_{1.0, 0.0, 0.0}, viewForward_{0.0, 1.0, 0.0}, viewUp_{0.0, 0.0, 1.0};
};

} // namespace fsim::world
