#include "visualization/scene/CameraController.h"

#include "visualization/scene/Frames.h"

#include <algorithm>
#include <cmath>

namespace fsim::world {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kMinDistance = 6.0;          // following a full-size vehicle ...
constexpr double kMinDistanceRadii = 1.5;     // ... or a smaller one, this many times its radius ...
constexpr double kMinDistanceSmallest = 0.05; // ... down to this
constexpr double kMinDistanceDetached = 25.0; // orbiting a ground point: stay clear of the drawn mesh
constexpr double kMaxDistance = 5.0e7;        // 50,000 km: the whole Earth with room around it
// Below the focus as far as straight up at it: the only bound under an aircraft is the terrain's, the eye kept out of
// the ground. (-60 deg was a bound of its own: an aircraft in clear air could not be looked up at from beneath it.)
constexpr double kMinElevation = -89.0 * kDeg;
constexpr double kMaxElevation = 89.0 * kDeg;
// Beyond this many Earth radii of distance the camera frames the planet rather
// than the spot on it (see the end of update()), and the wheel stops zooming
// towards the pointer.
constexpr double kFrameFromRadii = 0.25, kFrameToRadii = 1.5;
constexpr double kRotateRadPerNdc = 1.0;      // osgGA rotateYawPitch: 1 rad per normalised unit (57 deg per half window)
constexpr double kZoomPerNotch = 0.88;        // 12 % per wheel notch
constexpr double kZoomTimeConstant = 0.12;    // s, wheel/drag zoom smoothing
constexpr double kEyeClearanceM = 4.0;           // detached eye height above the sampled terrain at close range ...
constexpr double kEyeClearanceRatio = 0.03;      // ... plus 3 % of the distance (the drawn LOD gets coarser with range) ...
constexpr double kFollowEyeClearanceM = 1.75;    // human ground-crew eye height (~1.75 m) when orbiting followed aircraft on runway/deck
constexpr double kFollowEyeClearanceRatio = 0.015;
constexpr double kEyeClearanceMaxM = 80.0;       // ... up to this

double wrapAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}
} // namespace

CameraController::CameraController(vsg::ref_ptr<vsg::Camera> camera, vsg::ref_ptr<vsg::LookAt> lookAt,
                                   vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid)
    : camera_(camera), lookAt_(lookAt), ellipsoid_(ellipsoid) {}

const char* CameraController::modeName(Mode m) noexcept {
    switch (m) {
    case Mode::Chase: return "chase";
    case Mode::Orbit: return "orbit";
    case Mode::Overview: return "overview";
    case Mode::Free: return "free";
    }
    return "?";
}

void CameraController::setAlignWithNose(bool on) noexcept {
    if (on == alignWithNose_) return;
    const bool followingOrient = hasTarget_ && (mode_ == Mode::Chase || mode_ == Mode::Orbit);
    if (followingOrient && lookAt_ && vsg::length(lookAt_->eye - lookAt_->center) > 1e-3) {
        if (!on) {
            // Turning OFF: convert current world eye direction back into horizontal ENU angles so there is no jump.
            vsg::dvec3 east, north, up;
            localFrame(lastTargetPos_, east, north, up);
            const vsg::dvec3 dir = vsg::normalize(lookAt_->eye - lookAt_->center);
            elevation_ = std::clamp(std::asin(std::clamp(vsg::dot(dir, up), -1.0, 1.0)), kMinElevation, kMaxElevation);
            const vsg::dvec3 flat = dir - up * vsg::dot(dir, up);
            if (vsg::length(flat) > 1e-6) {
                const double worldAz = std::atan2(vsg::dot(flat, east), vsg::dot(flat, north));
                const double ref = (mode_ == Mode::Chase && haveHeading_) ? smoothedHeading_ : 0.0;
                azimuth_ = wrapAngle(worldAz - ref);
            }
            beginVehicleTransition(0.28);
        } else {
            // Turning ON: smoothly glide to look straight along the aircraft's nose sightline from behind/above.
            azimuth_ = defaultAzimuth_;
            elevation_ = defaultElevation_;
            haveAttitude_ = false;
            beginVehicleTransition(0.38);
        }
    } else if (on) {
        haveAttitude_ = false;
    }
    alignWithNose_ = on;
}

void CameraController::beginVehicleTransition(double durationS, const vsg::dvec3& carryVelocityEcef) noexcept {
    if (!lookAt_ || vsg::length(lookAt_->eye) <= 1.0 || vsg::length(lookAt_->center) <= 1.0) return;
    transFromEye_ = lookAt_->eye;
    transFromCenter_ = lookAt_->center;
    transFromUp_ = vsg::length(lookAt_->up) > 1e-6 ? vsg::normalize(lookAt_->up) : localUp(lookAt_->center);
    transCarryVel_ = (std::isfinite(carryVelocityEcef.x) && std::isfinite(carryVelocityEcef.y) && std::isfinite(carryVelocityEcef.z))
                         ? carryVelocityEcef
                         : vsg::dvec3(0.0, 0.0, 0.0);
    transElapsed_ = 0.0;
    transDuration_ = std::clamp(durationS, 0.08, 2.5);
    transActive_ = true;
    haveHeading_ = false;
    haveAttitude_ = false;
}

void CameraController::setMode(Mode mode) {
    if (mode == mode_) return;
    const Mode prev = mode_;
    // Keep the view where it is when switching between chase and orbit: the
    // azimuth reference changes (heading vs north), so convert.
    if (!alignWithNose_) {
        if (prev == Mode::Chase && mode != Mode::Chase && haveHeading_) azimuth_ = wrapAngle(azimuth_ + smoothedHeading_);
        if (prev != Mode::Chase && mode == Mode::Chase && haveHeading_) azimuth_ = wrapAngle(azimuth_ - smoothedHeading_);
    }
    if (mode == Mode::Free) {
        if (alignWithNose_ && (prev == Mode::Chase || prev == Mode::Orbit) && hasTarget_ && lookAt_ &&
            vsg::length(lookAt_->eye - lookAt_->center) > 1e-3) {
            vsg::dvec3 east, north, up;
            localFrame(lastTargetPos_, east, north, up);
            const vsg::dvec3 dir = vsg::normalize(lookAt_->eye - lookAt_->center);
            elevation_ = std::clamp(std::asin(std::clamp(vsg::dot(dir, up), -1.0, 1.0)), kMinElevation, kMaxElevation);
            const vsg::dvec3 flat = dir - up * vsg::dot(dir, up);
            if (vsg::length(flat) > 1e-6) azimuth_ = wrapAngle(std::atan2(vsg::dot(flat, east), vsg::dot(flat, north)));
        }
        if (prev == Mode::Overview && hasTarget_) {
            // Preserve the Overview camera's visual altitude instead of snapping 10x closer on detach.
            distance_ = targetDistance_ = std::clamp(std::max(200.0, distance_ * 10.0), kMinDistance, kMaxDistance);
            elevation_ = std::clamp(85.0 * kDeg, kMinElevation, kMaxElevation);
            azimuth_ = 0.0;
        }
        if (hasTarget_ && vsg::length(lastTargetPos_) > 1.0) {
            // Detach right at the followed vehicle's 3-D altitude (never drop 4-10 km onto the ground!).
            focus_ = lastTargetPos_;
            heldAltitude_ = true;
        } else if (lookAt_ && vsg::length(lookAt_->center) > 1.0) {
            focus_ = lookAt_->center;
            const double curDist = vsg::length(lookAt_->eye - lookAt_->center);
            if (std::isfinite(curDist) && curDist > 1.0) {
                distance_ = targetDistance_ = std::clamp(curDist, kMinDistance, kMaxDistance);
            }
            heldAltitude_ = true;
        }
        if (lookAt_ && vsg::length(lookAt_->eye - focus_) > 1.0 && prev != Mode::Overview) {
            const double curDist = vsg::length(lookAt_->eye - focus_);
            if (std::isfinite(curDist)) {
                distance_ = targetDistance_ = std::clamp(curDist, kMinDistance, kMaxDistance);
            }
        }
        transActive_ = false;
        savedBodyViewValid_ = false;
        resetWhileDetached_ = false;
        zoomShare_ = 0.0;
        panRight_ = panUp_ = 0.0;
    }
    mode_ = mode;
}

void CameraController::setFreeView(double latitudeDeg, double longitudeDeg, double altitudeM, double distanceM, double azimuthDeg, double elevationDeg) {
    mode_ = Mode::Free;
    transActive_ = false;
    foldedHeadingOnDetach_ = false;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
    focus_ = ellipsoid_->convertLatLongAltitudeToECEF(vsg::dvec3(latitudeDeg, longitudeDeg, altitudeM));
    lastTargetPos_ = focus_;
    // (a point asked for keeps its height - one in the air, a detonation's, was put on the terrain under it - until
    // the view is dragged)
    heldAltitude_ = true;
    hasPreHoldDistance_ = false;
    distance_ = targetDistance_ = std::clamp(distanceM, kMinDistance, kMaxDistance);
    azimuth_ = wrapAngle(azimuthDeg * kDeg);
    elevation_ = std::clamp(elevationDeg * kDeg, kMinElevation, kMaxElevation);
    panRight_ = panUp_ = 0.0;
}

void CameraController::frameWholeEarth(double centerLatDeg, double centerLonDeg, double altitudeM) {
    if (!ellipsoid_) return;
    const double lat = std::isfinite(centerLatDeg) ? std::clamp(centerLatDeg, -90.0, 90.0) : 22.0;
    const double lon = std::isfinite(centerLonDeg) ? centerLonDeg : 112.0;
    const double alt = std::isfinite(altitudeM) ? altitudeM : 26500000.0;

    mode_ = Mode::Free;
    hasTarget_ = false;
    transActive_ = false;
    foldedHeadingOnDetach_ = false;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
    heldAltitude_ = false;
    hasPreHoldDistance_ = false;
    zoomShare_ = 0.0;
    panRight_ = panUp_ = 0.0;

    focus_ = ellipsoid_->convertLatLongAltitudeToECEF(vsg::dvec3(lat, lon, 0.0));
    lastTargetPos_ = focus_;
    distance_ = targetDistance_ = std::clamp(alt, kMinDistanceDetached, kMaxDistance);
    azimuth_ = kPi; // North up on screen
    elevation_ = detachedElevation_;

    if (lookAt_) {
        update(nullptr, 0.0);
    }
}

void CameraController::setChaseOffset(double distanceM, double elevationDeg, double azimuthDeg) {
    // update() holds it off the followed vehicle by that vehicle's size
    defaultDistance_ = distance_ = targetDistance_ = std::clamp(distanceM, kMinDistanceSmallest, kMaxDistance);
    defaultElevation_ = elevation_ = std::clamp(elevationDeg * kDeg, kMinElevation, kMaxElevation);
    defaultAzimuth_ = azimuth_ = wrapAngle(azimuthDeg * kDeg);
    foldedHeadingOnDetach_ = false;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
}

void CameraController::setInitialAngles(double elevationDeg, double azimuthDeg) noexcept {
    elevation_ = std::clamp(elevationDeg * kDeg, kMinElevation, kMaxElevation);
    azimuth_ = wrapAngle(azimuthDeg * kDeg);
    foldedHeadingOnDetach_ = false;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
}

void CameraController::zoom(double factor) noexcept {
    hasPreHoldDistance_ = false;
    if (detached()) savedBodyViewValid_ = false;
    targetDistance_ = std::clamp(targetDistance_ * factor, minDistance(), kMaxDistance);
}

void CameraController::holdAtExplosion(const vsg::dvec3& ecef, double minDistanceM) noexcept {
    focus_ = ecef;
    lastTargetPos_ = ecef;
    heldAltitude_ = true;
    zoomShare_ = 0.0;
    if (minDistanceM > 0.0 && targetDistance_ < minDistanceM) {
        if (!hasPreHoldDistance_) {
            preHoldDistance_ = targetDistance_;
            hasPreHoldDistance_ = true;
        }
        targetDistance_ = std::clamp(minDistanceM, kMinDistance, kMaxDistance);
    }
}

void CameraController::jumpFreeFocusTo(const vsg::dvec3& ecef, double maxFramingDistanceM) noexcept {
    focus_ = ecef;
    lastTargetPos_ = ecef;
    heldAltitude_ = true;
    hasPreHoldDistance_ = false;
    zoomShare_ = 0.0;
    panRight_ = 0.0;
    panUp_ = 0.0;
    if (distance_ > 2.0e5 || elevation_ > 1.25) {
        elevation_ = std::clamp(0.32, kMinElevation, kMaxElevation);
    }
    if (maxFramingDistanceM > 0.0) {
        const double clampedMax = std::clamp(maxFramingDistanceM, minDistance(), kMaxDistance);
        if (targetDistance_ > clampedMax || distance_ > clampedMax) {
            distance_ = targetDistance_ = clampedMax;
        }
    }
}

void CameraController::turn(double radians) noexcept {
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
    azimuth_ = wrapAngle(azimuth_ + radians);
}

double CameraController::minDistance() const noexcept {
    if (detached() && !heldAltitude_) return kMinDistanceDetached;
    if (targetRadius_ <= 0.0) return kMinDistance;
    if (targetRadius_ < 4.0) {
        return std::clamp(kMinDistanceRadii * targetRadius_, kMinDistanceSmallest, kMinDistance);
    }
    // Scale minimum standoff cleanly with full-size airframes (e.g. 41 m KC-135R / 48 m B-52H)
    // so zooming in never clips inside the fuselage while keeping true monumental scale framing.
    return std::max(kMinDistance, 1.25 * targetRadius_);
}

void CameraController::setDetachedElevation(double elevationDeg) noexcept {
    detachedElevation_ = std::clamp(elevationDeg * kDeg, kMinElevation, kMaxElevation);
    if (detached()) elevation_ = detachedElevation_;
}

void CameraController::resetView() noexcept {
    if (hasTarget_ && mode_ == Mode::Orbit && !alignWithNose_ && haveHeading_) {
        azimuth_ = wrapAngle(smoothedHeading_ + defaultAzimuth_);
    } else {
        azimuth_ = defaultAzimuth_;
    }
    elevation_ = detached() ? detachedElevation_ : defaultElevation_;
    distance_ = targetDistance_ = defaultDistance_;
    hasPreHoldDistance_ = false;
    transActive_ = false;
    foldedHeadingOnDetach_ = false;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = detached();
    panRight_ = panUp_ = 0.0;
}

CameraController::ViewSnapshot CameraController::captureViewSnapshot() const noexcept {
    ViewSnapshot s{};
    s.valid = true;
    s.mode = mode_;
    s.alignWithNose = alignWithNose_;
    s.azimuth = azimuth_;
    s.elevation = elevation_;
    s.shownElevation = shownElevation_;
    s.distance = distance_;
    s.targetDistance = targetDistance_;
    s.defaultAzimuth = defaultAzimuth_;
    s.defaultElevation = defaultElevation_;
    s.defaultDistance = defaultDistance_;
    s.panRight = panRight_;
    s.panUp = panUp_;
    s.focus = focus_;
    s.lastTargetPos = lastTargetPos_;
    s.heldAltitude = heldAltitude_;
    s.smoothedHeading = smoothedHeading_;
    s.haveHeading = haveHeading_;
    return s;
}

void CameraController::restoreViewSnapshot(const ViewSnapshot& snap) noexcept {
    if (!snap.valid) return;
    mode_ = snap.mode;
    alignWithNose_ = snap.alignWithNose;
    azimuth_ = wrapAngle(snap.azimuth);
    elevation_ = std::clamp(snap.elevation, kMinElevation, kMaxElevation);
    shownElevation_ = std::clamp(snap.shownElevation, kMinElevation, kMaxElevation);
    distance_ = std::clamp(snap.distance, kMinDistanceSmallest, kMaxDistance);
    targetDistance_ = std::clamp(snap.targetDistance, kMinDistanceSmallest, kMaxDistance);
    defaultAzimuth_ = wrapAngle(snap.defaultAzimuth);
    defaultElevation_ = std::clamp(snap.defaultElevation, kMinElevation, kMaxElevation);
    defaultDistance_ = std::clamp(snap.defaultDistance, kMinDistanceSmallest, kMaxDistance);
    panRight_ = snap.panRight;
    panUp_ = snap.panUp;
    if (vsg::length(snap.focus) > 1.0) focus_ = snap.focus;
    if (vsg::length(snap.lastTargetPos) > 1.0) lastTargetPos_ = snap.lastTargetPos;
    heldAltitude_ = snap.heldAltitude;
    smoothedHeading_ = snap.smoothedHeading;
    haveHeading_ = snap.haveHeading;
    haveAttitude_ = false;
    transActive_ = false;
    hasPreHoldDistance_ = false;
    foldedHeadingOnDetach_ = false;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
    zoomShare_ = 0.0;
    if (mode_ == Mode::Free && lookAt_) {
        update(nullptr, 0.0);
    }
}

// Window pixels -> normalised device coordinates in [-1, 1] (x right, y up),
// as osgGA does, so the response is independent of window size and DPI.
/// Cursor in normalised coordinates with **y up**, the osgGA convention the
/// drag handlers are written against (drag up -> positive dy). This is not
/// Vulkan's NDC, whose y points down; anything unprojecting through the
/// projection matrix has to negate ny first.
void CameraController::normalised(int x, int y, double& nx, double& ny) const {
    double vpX = 0.0, vpY = 0.0;
    double w = 1.0, h = 1.0;
    if (inputWidth_ > 1u && inputHeight_ > 1u) {
        vpX = static_cast<double>(inputX_);
        vpY = static_cast<double>(inputY_);
        w = static_cast<double>(inputWidth_);
        h = static_cast<double>(inputHeight_);
    } else if (camera_) {
        const VkViewport vp = camera_->getViewport();
        if (vp.width > 1.0f) {
            vpX = static_cast<double>(vp.x);
            w = static_cast<double>(vp.width);
        }
        if (vp.height > 1.0f) {
            vpY = static_cast<double>(vp.y);
            h = static_cast<double>(vp.height);
        }
    }
    const double localX = static_cast<double>(x) - vpX;
    const double localY = static_cast<double>(y) - vpY;
    nx = (2.0 * localX - w) / w;
    ny = (h - 2.0 * localY) / h;
}

bool CameraController::isOrbitalGlobeDistance() const noexcept {
    if (!detached()) return false;
    const double radius = vsg::length(focus_);
    return radius > 1.0 && distance_ >= kFrameToRadii * radius;
}

void CameraController::orbitGlobe(double dxNdc, double dyNdc) {
    const double radius = vsg::length(focus_);
    if (radius < 1.0) return;
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;

    double tanHalfX = 0.48, tanHalfY = 0.27;
    if (camera_ && camera_->projectionMatrix) {
        const vsg::dmat4 proj = camera_->projectionMatrix->transform();
        if (std::abs(proj[0][0]) > 1e-4) tanHalfX = std::clamp(1.0 / std::abs(proj[0][0]), 0.1, 4.0);
        if (std::abs(proj[1][1]) > 1e-4) tanHalfY = std::clamp(1.0 / std::abs(proj[1][1]), 0.1, 4.0);
    }
    const double radPerNdcX = std::clamp((distance_ * tanHalfX) / radius, 0.35, 1.8);
    const double radPerNdcY = std::clamp((distance_ * tanHalfY) / radius, 0.35, 1.8);

    vsg::dvec3 east, north, up;
    localFrame(focus_, east, north, up);
    vsg::dvec3 right = viewRight_ - up * vsg::dot(viewRight_, up);
    vsg::dvec3 screenUp = viewUp_ - up * vsg::dot(viewUp_, up);
    if (vsg::length(right) < 1e-6) right = east;
    if (vsg::length(screenUp) < 1e-6) screenUp = north;
    right = vsg::normalize(right);
    screenUp = vsg::normalize(screenUp);

    const vsg::dvec3 tangent = -right * (dxNdc * radPerNdcX) - screenUp * (dyNdc * radPerNdcY);
    const double angle = vsg::length(tangent);
    if (!(angle > 1e-9)) return;

    const vsg::dvec3 axis = vsg::normalize(vsg::cross(focus_, tangent));
    vsg::dvec3 rotated = vsg::rotate(angle, axis) * focus_;
    if (!heldAltitude_ && ellipsoid_) {
        vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(rotated);
        lla.z = 0.0;
        if (ground_) {
            if (auto h = ground_(lla.x * kDeg, lla.y * kDeg)) lla.z = *h;
        }
        rotated = ellipsoid_->convertLatLongAltitudeToECEF(lla);
    }
    moveFocusTo(rotated, Carry::WithGround);
}

void CameraController::rotate(double dxNdc, double dyNdc) {
    // osgGA trackball: drag right -> the scene turns right (the eye goes left,
    // azimuth grows clockwise); drag up -> the near side rolls up (the eye sinks).
    // Starting from what was drawn rather than from elevation_ keeps the first
    // part of a drag from doing nothing whenever the distance tilt or the
    // terrain has raised the view above what was last asked for.
    savedBodyViewValid_ = false;
    resetWhileDetached_ = false;
    azimuth_ = wrapAngle(azimuth_ + dxNdc * kRotateRadPerNdc);
    elevation_ = std::clamp(shownElevation_ - dyNdc * kRotateRadPerNdc, kMinElevation, kMaxElevation);
}

void CameraController::moveFocusTo(const vsg::dvec3& newFocus, Carry carry) {
    if (vsg::length(newFocus) < 1.0) return;
    vsg::dvec3 east, north, up;
    localFrame(focus_, east, north, up);
    // The direction from the focus out to the eye, in world terms.
    const vsg::dvec3 horizontal = north * std::cos(azimuth_) + east * std::sin(azimuth_);
    const vsg::dvec3 toEye = horizontal * std::cos(elevation_) + up * std::sin(elevation_);

    vsg::dvec3 wanted = toEye;
    if (carry == Carry::WithGround) {
        // Turn the view by the same angle the focus travelled over the globe.
        // The local frame is rebuilt from the Earth's axis rather than carried
        // along, so the two are not the same thing: near a pole the frame
        // swings through half a turn while the ground does not, and it is that
        // difference this removes.
        const vsg::dvec3 a = vsg::normalize(focus_), b = vsg::normalize(newFocus);
        const double cosTurn = std::clamp(vsg::dot(a, b), -1.0, 1.0);
        if (cosTurn < 1.0 - 1e-15) {
            const vsg::dvec3 axis = vsg::cross(a, b);
            if (vsg::length(axis) > 1e-12) wanted = vsg::rotate(std::acos(cosTurn), vsg::normalize(axis)) * toEye;
        }
    }

    // Re-measure whichever direction that is against the frame the focus has now.
    focus_ = newFocus;
    localFrame(focus_, east, north, up);
    elevation_ = std::clamp(std::asin(std::clamp(vsg::dot(wanted, up), -1.0, 1.0)), kMinElevation, kMaxElevation);
    const vsg::dvec3 flat = wanted - up * vsg::dot(wanted, up);
    if (vsg::length(flat) > 1e-9) azimuth_ = wrapAngle(std::atan2(vsg::dot(flat, east), vsg::dot(flat, north)));
}

// Free camera: drag the ground with the middle button, so the terrain under
// the cursor follows the mouse.
//
// This is a rotation of the focus about the centre of the Earth, not a
// displacement reprojected through latitude/longitude. The difference only
// shows at the poles, and there it is the whole story: a metre of easting at
// 89.5 deg is a hundred times more longitude than at the equator, so a
// reprojected drag swung the focus' longitude wildly, which swung the local
// east/north frame the view direction is built from, which changed what the
// next drag meant - the globe spun out of control. A rotation has no such
// singularity.
//
// The same rotation is applied to the view direction, so the camera keeps
// looking the way it was: dragging past a pole no longer spins the world.
std::optional<vsg::dvec3> CameraController::horizontalPlanePoint(
    int x, int y, const vsg::dvec3& planeOrigin, const vsg::dvec3& planeNormal) const {
    if (!camera_ || !camera_->projectionMatrix || !lookAt_) return std::nullopt;
    double nx = 0.0, ny = 0.0;
    normalised(x, y, nx, ny);
    const vsg::dmat4 proj = camera_->projectionMatrix->transform();
    if (!(std::abs(proj[0][0]) > 1e-6 && std::abs(proj[1][1]) > 1e-6)) return std::nullopt;
    // Construct the cursor ray directly in camera space (immune to Reverse-Z z=0 far-plane
    // singularities and 6.37e6 m ECEF / 1e-8 near-far matrix-inversion conditioning loss).
    const vsg::dvec3 eye = lookAt_->eye;
    const vsg::dvec3 fwdRaw = lookAt_->center - eye;
    const double fLen = vsg::length(fwdRaw);
    if (!(fLen > 1e-9)) return std::nullopt;
    const vsg::dvec3 fwd = fwdRaw / fLen;
    vsg::dvec3 right = vsg::cross(fwd, lookAt_->up);
    if (vsg::length(right) < 1e-9) right = viewRight_;
    if (vsg::length(right) < 1e-9) return std::nullopt;
    right = vsg::normalize(right);
    const vsg::dvec3 screenUp = vsg::normalize(vsg::cross(right, fwd));
    const double tanHalfX = 1.0 / std::abs(proj[0][0]);
    const double tanHalfY = 1.0 / std::abs(proj[1][1]);
    const vsg::dvec3 dir = vsg::normalize(fwd + right * (nx * tanHalfX) + screenUp * (ny * tanHalfY));
    const double denom = vsg::dot(dir, planeNormal);
    if (std::abs(denom) < 0.035) return std::nullopt; // grazing horizon or parallel
    const double t = vsg::dot(planeOrigin - eye, planeNormal) / denom;
    if (!(t > 0.5 && t < std::max(distance_ * 12.0, 12000.0))) return std::nullopt;
    return eye + dir * t;
}

void CameraController::moveFocus(int x0Px, int y0Px, int x1Px, int y1Px, double dxNdc, double dyNdc) {
    vsg::dvec3 east, north, up;
    localFrame(focus_, east, north, up);
    vsg::dvec3 step(0.0, 0.0, 0.0);
    bool usedRayPlane = false;
    // Exact 1:1 cursor-grab on the horizontal plane through focus_ for responsive, natural Free-cam panning.
    if (distance_ < 2.5e5) {
        if (const auto p0 = horizontalPlanePoint(x0Px, y0Px, focus_, up); p0) {
            if (const auto p1 = horizontalPlanePoint(x1Px, y1Px, focus_, up); p1) {
                vsg::dvec3 raw = *p0 - *p1;
                raw -= up * vsg::dot(raw, up);
                const double rawLen = vsg::length(raw);
                if (std::isfinite(rawLen) && rawLen < std::max(distance_ * 6.0, 2500.0)) {
                    step = raw;
                    usedRayPlane = true;
                }
            }
        }
    }
    if (!usedRayPlane) {
        vsg::dvec3 right = viewRight_ - up * vsg::dot(viewRight_, up);
        vsg::dvec3 ahead = viewForward_ - up * vsg::dot(viewForward_, up);
        if (vsg::length(right) < 1e-6) right = east;
        if (vsg::length(ahead) < 1e-6) {
            ahead = viewUp_ - up * vsg::dot(viewUp_, up);
            if (vsg::length(ahead) < 1e-6) ahead = north;
        }
        right = vsg::normalize(right);
        ahead = vsg::normalize(ahead);
        double tanHalfX = 0.74, tanHalfY = 0.42;
        if (camera_ && camera_->projectionMatrix) {
            const vsg::dmat4 proj = camera_->projectionMatrix->transform();
            if (std::abs(proj[0][0]) > 1e-4) tanHalfX = std::clamp(1.0 / std::abs(proj[0][0]), 0.1, 4.0);
            if (std::abs(proj[1][1]) > 1e-4) tanHalfY = std::clamp(1.0 / std::abs(proj[1][1]), 0.1, 4.0);
        }
        const double effDist = std::max(distance_, 60.0);
        const double scaleX = effDist * tanHalfX * 1.15;
        const double scaleY = effDist * tanHalfY / std::max(std::abs(std::sin(shownElevation_)), 0.25);
        step = -right * (dxNdc * scaleX) - ahead * (dyNdc * scaleY);
    }
    const double arc = vsg::length(step);
    const double radius = vsg::length(focus_);
    if (arc < 1e-9 || radius < 1.0) return;

    const vsg::dvec3 axis = vsg::normalize(vsg::cross(focus_, step));
    // Preserve airborne altitude when dragging horizontally in Free mode after focusing an aircraft;
    // follow terrain elevation when detached on the ground.
    const bool keepAlt = heldAltitude_;
    const double prevAlt = ellipsoid_->convertECEFToLatLongAltitude(focus_).z;
    moveFocusTo(vsg::rotate(arc / radius, axis) * focus_, Carry::WithGround); // arc length -> angle at the centre

    vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(focus_);
    double terrainH = lla.z;
    bool haveTerrain = false;
    if (ground_) {
        if (auto h = ground_(lla.x * kDeg, lla.y * kDeg)) {
            terrainH = *h;
            haveTerrain = true;
        }
    }
    if (keepAlt) {
        lla.z = haveTerrain ? std::max(prevAlt, terrainH + 5.0) : prevAlt;
        heldAltitude_ = true;
    } else if (haveTerrain) {
        lla.z = terrainH;
    }
    focus_ = ellipsoid_->convertLatLongAltitudeToECEF(lla);
}

void CameraController::localFrame(const vsg::dvec3& pos, vsg::dvec3& east, vsg::dvec3& north, vsg::dvec3& up) const {
    up = localUp(pos);
    east = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up);
    if (vsg::length(east) < 1e-6) east = vsg::dvec3(1.0, 0.0, 0.0);
    east = vsg::normalize(east);
    north = vsg::cross(up, east);
}

void CameraController::apply(vsg::KeyPressEvent& e) {
    if (e.keyBase == vsg::KEY_Space) spaceDown_ = true; // (seen even when the key handler has it: space alone pauses)
}

void CameraController::apply(vsg::KeyReleaseEvent& e) {
    if (e.keyBase == vsg::KEY_Space) spaceDown_ = false;
}

void CameraController::apply(vsg::ButtonPressEvent& e) {
    if (e.handled) return; // ImGui has the mouse
    lastX_ = e.x;
    lastY_ = e.y;
    // Left drag rotates (with space held, pans); middle drag rotates; right drag pans horizontally in Free/detached mode.
    if (e.button == 1) leftDown_ = true;
    else if (e.button == 2) middleDown_ = true;
    else if (e.button == 3 && detached()) rightDown_ = true;
    else return;
    e.handled = true;
}

void CameraController::apply(vsg::ButtonReleaseEvent& e) {
    if (e.button == 1) leftDown_ = false;
    else if (e.button == 2) middleDown_ = false;
    else if (e.button == 3) rightDown_ = false;
}

void CameraController::apply(vsg::MoveEvent& e) {
    const int prevX = lastX_;
    const int prevY = lastY_;
    double x0, y0, x1, y1;
    normalised(prevX, prevY, x0, y0);
    normalised(e.x, e.y, x1, y1);
    const double dx = x1 - x0, dy = y1 - y0; // y up, as in osgGA
    // Track the cursor even when a panel took the event. ScrollWheelEvent
    // carries no position, so this is the only record of where the pointer
    // is, and zooming towards a position last seen before the mouse crossed
    // a panel sends the view somewhere nobody asked for.
    lastX_ = e.x;
    lastY_ = e.y;
    if (e.handled) return;
    if ((rightDown_ && (e.mask & vsg::BUTTON_MASK_3) && detached()) ||
        (leftDown_ && (e.mask & vsg::BUTTON_MASK_1) && spaceDown_)) {
        // Right drag (or space + left drag) pans horizontally in Free/detached mode.
        if (detached()) moveFocus(prevX, prevY, e.x, e.y, dx, dy);
        e.handled = true;
    } else if (leftDown_ && (e.mask & vsg::BUTTON_MASK_1)) {
        if (isOrbitalGlobeDistance()) orbitGlobe(dx, dy);
        else rotate(dx, dy);
        e.handled = true;
    } else if (middleDown_ && (e.mask & vsg::BUTTON_MASK_2)) {
        rotate(dx, dy); // middle drag rotates the view around the focus
        e.handled = true;
    }
}

std::optional<vsg::dvec3> CameraController::groundUnderCursor() const {
    if (!camera_ || !camera_->projectionMatrix || !lookAt_ || !ellipsoid_) return std::nullopt;
    double nx = 0.0, ny = 0.0;
    normalised(lastX_, lastY_, nx, ny);

    // Construct the cursor ray directly in camera space (avoids Reverse-Z z=0 far-plane
    // singularities and ECEF/near-far projection-inversion precision loss).
    const vsg::dmat4 proj = camera_->projectionMatrix->transform();
    if (!(std::abs(proj[0][0]) > 1e-6 && std::abs(proj[1][1]) > 1e-6)) return std::nullopt;
    const vsg::dvec3 eye = lookAt_->eye;
    const vsg::dvec3 fwdRaw = lookAt_->center - eye;
    const double fLen = vsg::length(fwdRaw);
    if (!(fLen > 1e-9)) return std::nullopt;
    const vsg::dvec3 fwd = fwdRaw / fLen;
    vsg::dvec3 right = vsg::cross(fwd, lookAt_->up);
    if (vsg::length(right) < 1e-9) right = viewRight_;
    if (vsg::length(right) < 1e-9) return std::nullopt;
    right = vsg::normalize(right);
    const vsg::dvec3 screenUp = vsg::normalize(vsg::cross(right, fwd));
    const double tanHalfX = 1.0 / std::abs(proj[0][0]);
    const double tanHalfY = 1.0 / std::abs(proj[1][1]);
    const vsg::dvec3 direction = vsg::normalize(fwd + right * (nx * tanHalfX) + screenUp * (ny * tanHalfY));

    // Ellipsoid intersection, done in the space where it is the unit sphere.
    const double a = ellipsoid_->radiusEquator(), b = ellipsoid_->radiusPolar();
    if (a <= 0.0 || b <= 0.0) return std::nullopt;
    const vsg::dvec3 o(eye.x / a, eye.y / a, eye.z / b);
    const vsg::dvec3 d(direction.x / a, direction.y / a, direction.z / b);
    const double qa = vsg::dot(d, d), qb = 2.0 * vsg::dot(o, d), qc = vsg::dot(o, o) - 1.0;
    const double discriminant = qb * qb - 4.0 * qa * qc;
    if (discriminant < 0.0 || qa < 1e-300) return std::nullopt; // the cursor is off the globe
    const double t = (-qb - std::sqrt(discriminant)) / (2.0 * qa);
    if (t <= 0.0) return std::nullopt;
    return eye + direction * t;
}

void CameraController::zoomTowardsCursor(double fromDistance, double toDistance) {
    zoomShare_ = 0.0;
    if (!zoomToCursor_ || !detached() || fromDistance <= 0.0 || toDistance <= 0.0) return;

    // Out where the view is framed on the planet, the wheel only changes the
    // distance. The middle of the screen is no longer the focus once the aim
    // has slid towards the Earth's centre, so a pointer resting there is over
    // ground tens of kilometres away and every notch drags the focus towards
    // it: measured at 127 km of walk, and a degree of turn, over a trip out to
    // ten times the distance and back. Zooming towards the pointer is for
    // looking at places, and by this range there is no place on screen - only
    // the globe.
    const double focusRadius = vsg::length(focus_);
    if (focusRadius > 1.0 && (fromDistance > kFrameFromRadii * focusRadius || distance_ > kFrameFromRadii * focusRadius)) return;

    std::optional<vsg::dvec3> targetPt;
    if (heldAltitude_ && ellipsoid_->convertECEFToLatLongAltitude(focus_).z > 5.0 && fromDistance < 2.5e5) {
        // Preserve airborne altitude plane when zooming towards cursor in Free mode after focusing an aircraft.
        targetPt = horizontalPlanePoint(lastX_, lastY_, focus_, localUp(focus_));
    }
    if (!targetPt) targetPt = groundUnderCursor();
    if (!targetPt) return;

    const vsg::dvec3 surfaceNormal = vsg::normalize(*targetPt);
    const vsg::dvec3 rayDirection = vsg::normalize(*targetPt - lookAt_->eye);
    if (-vsg::dot(rayDirection, surfaceNormal) < 0.05) return; // within ~3 deg of the silhouette

    const double cosSeparation = std::clamp(vsg::dot(vsg::normalize(focus_), surfaceNormal), -1.0, 1.0);
    if (cosSeparation <= 0.0) return;

    zoomTarget_ = *targetPt;
    zoomShare_ = cosSeparation * cosSeparation * cosSeparation;
}

void CameraController::followZoomTarget(double fromDistance, double toDistance) {
    if (zoomShare_ <= 0.0 || fromDistance <= 0.0) return;

    // Keeping a point T fixed on screen while the distance goes from d to d'
    // is one step: the focus F scales towards T by the ratio the distance
    // did, F' = T + (F - T) * d'/d. It is exact, it composes - doing it every
    // frame with that frame's ratio lands where doing it once with the whole
    // ratio would - and it is its own inverse, so scrolling out undoes what
    // scrolling in did instead of ratcheting the globe one way.
    //
    // The share damps it towards no movement for targets far off the middle
    // of the view; the clamp is only there so a huge single step cannot fling
    // the focus past the target and out the other side.
    const double t = std::clamp((1.0 - toDistance / fromDistance) * zoomShare_, -1.0, 1.0);
    if (t == 0.0) return;
    vsg::dvec3 nextFocus = focus_ + (zoomTarget_ - focus_) * t;
    if (!heldAltitude_ && ellipsoid_) {
        vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(nextFocus);
        lla.z = 0.0;
        if (ground_) {
            if (auto h = ground_(lla.x * kDeg, lla.y * kDeg)) lla.z = *h;
        }
        nextFocus = ellipsoid_->convertLatLongAltitudeToECEF(lla);
    }
    moveFocusTo(nextFocus, Carry::WithGround);
}

void CameraController::apply(vsg::ScrollWheelEvent& e) {
    if (e.handled) return;
    hasPreHoldDistance_ = false;
    if (detached()) savedBodyViewValid_ = false;
    const double from = targetDistance_;
    targetDistance_ = std::clamp(targetDistance_ * std::pow(kZoomPerNotch, static_cast<double>(e.delta.y)), minDistance(), kMaxDistance);
    zoomTowardsCursor(from, targetDistance_);
    e.handled = true;
}

void CameraController::update(const sim::VehicleState* target, double dtSeconds) {
    const bool hadTarget = hasTarget_;
    if (mode_ == Mode::Free) {
        // Detached Free / --view camera stays strictly at its configured focus & held altitude
        // even as vehicles appear or are destroyed in the scene. Keep hasTarget_ = false so a
        // subsequent Free -> Chase/Orbit switch triggers the !hadTarget re-attach sequence cleanly.
        hasTarget_ = false;
        if (target) lastTargetPos_ = positionEcef(*target);
    } else if (target) {
        hasTarget_ = true;
        if (!hadTarget) {
            heldAltitude_ = false;
            if (resetWhileDetached_) {
                elevation_ = defaultElevation_;
                resetWhileDetached_ = false;
            }
            if (savedBodyViewValid_) {
                azimuth_ = savedBodyAzimuth_;
                elevation_ = savedBodyElevation_;
                if (!hasPreHoldDistance_) {
                    distance_ = targetDistance_ = std::clamp(savedBodyDistance_, minDistance(), kMaxDistance);
                }
                savedBodyViewValid_ = false;
            }
            if (hasPreHoldDistance_) {
                targetDistance_ = std::clamp(preHoldDistance_, minDistance(), kMaxDistance);
                hasPreHoldDistance_ = false;
            }
            if (foldedHeadingOnDetach_) {
                if (mode_ == Mode::Chase) azimuth_ = wrapAngle(azimuth_ - detachedHeading_);
                foldedHeadingOnDetach_ = false;
            }
        }
        lastTargetPos_ = positionEcef(*target);
    } else {
        hasTarget_ = false;
        if (hadTarget && vsg::length(lastTargetPos_) > 1.0) {
        // Followed vehicle was destroyed/retired: hold camera cleanly at its exact final 3-D point & orientation,
        // while remembering the user's pre-detach body-frame view so the next live vehicle inherits it verbatim!
        if ((transActive_ || (alignWithNose_ && (mode_ == Mode::Chase || mode_ == Mode::Orbit))) &&
            lookAt_ && vsg::length(lookAt_->eye - lastTargetPos_) > 1e-3) {
            savedBodyAzimuth_ = azimuth_;
            savedBodyElevation_ = elevation_;
            savedBodyDistance_ = targetDistance_;
            savedBodyViewValid_ = true;
            vsg::dvec3 east0, north0, up0;
            localFrame(lastTargetPos_, east0, north0, up0);
            const vsg::dvec3 curOffset = lookAt_->eye - lastTargetPos_;
            const double curDist = std::clamp(vsg::length(curOffset), kMinDistanceSmallest, kMaxDistance);
            const vsg::dvec3 curDir = curOffset / std::max(vsg::length(curOffset), 1e-9);
            elevation_ = std::clamp(std::asin(std::clamp(vsg::dot(curDir, up0), -1.0, 1.0)), kMinElevation, kMaxElevation);
            const vsg::dvec3 flat = curDir - up0 * vsg::dot(curDir, up0);
            if (vsg::length(flat) > 1e-6) azimuth_ = wrapAngle(std::atan2(vsg::dot(flat, east0), vsg::dot(flat, north0)));
            distance_ = targetDistance_ = curDist;
            transActive_ = false;
            haveHeading_ = false;
            haveAttitude_ = false;
            foldedHeadingOnDetach_ = false;
        } else if (mode_ == Mode::Chase && haveHeading_) {
            azimuth_ = wrapAngle(azimuth_ + smoothedHeading_);
            detachedHeading_ = smoothedHeading_;
            foldedHeadingOnDetach_ = true;
            haveHeading_ = false;
        }
        focus_ = lastTargetPos_;
        heldAltitude_ = true;
        }
    }
    const bool followVehicle = target && mode_ != Mode::Free;
    if (!followVehicle && ground_ && !heldAltitude_) {
        // Keep the detached focus on the terrain surface (tiles arrive over time).
        vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(focus_);
        if (auto h = ground_(lla.x * kDeg, lla.y * kDeg); h && std::abs(*h - lla.z) > 0.5) {
            lla.z = *h;
            focus_ = ellipsoid_->convertLatLongAltitudeToECEF(lla);
        }
    }
    const vsg::dvec3 pos = followVehicle ? positionEcef(*target) : focus_;
    if (followVehicle) { // the followed vehicle (and so its size) may have changed
        targetDistance_ = std::max(targetDistance_, minDistance());
        distance_ = std::max(distance_, minDistance());
    }

    // Smooth zoom towards the wheel/drag target.
    if (distance_ != targetDistance_) {
        const double a = dtSeconds > 0.0 ? 1.0 - std::exp(-dtSeconds / kZoomTimeConstant) : 1.0;
        const double before = distance_;
        distance_ += (targetDistance_ - distance_) * a;
        if (std::abs(distance_ - targetDistance_) < 1e-3 * targetDistance_) distance_ = targetDistance_;
        followZoomTarget(before, distance_);
        if (distance_ == targetDistance_) zoomShare_ = 0.0;
    } else {
        zoomShare_ = 0.0;
    }

    vsg::dvec3 east, north, up;
    localFrame(pos, east, north, up);

    // Heading of the body x axis projected onto the horizontal plane, plus smoothed 3-D nose sightline basis.
    if (followVehicle) {
        vsg::dvec3 bodyFwd = bodyAxisEcef(*target, 0);
        vsg::dvec3 bodyRight = bodyAxisEcef(*target, 1);
        vsg::dvec3 bodyUp = -bodyAxisEcef(*target, 2); // FRD -> dorsal up
        if (vsg::length(bodyFwd) > 1e-6 && vsg::length(bodyUp) > 1e-6) {
            bodyFwd = vsg::normalize(bodyFwd);
            bodyUp = vsg::normalize(bodyUp);
            bodyRight = vsg::cross(bodyFwd, bodyUp);
            if (vsg::length(bodyRight) > 1e-6) {
                bodyRight = vsg::normalize(bodyRight);
                bodyUp = vsg::normalize(vsg::cross(bodyRight, bodyFwd));
                if (!haveAttitude_) {
                    attFwd_ = bodyFwd;
                    attRight_ = bodyRight;
                    attUp_ = bodyUp;
                    haveAttitude_ = true;
                } else {
                    const double attA = dtSeconds > 0.0 ? 1.0 - std::exp(-dtSeconds / 0.14) : 1.0;
                    vsg::dvec3 nf = attFwd_ + (bodyFwd - attFwd_) * attA;
                    vsg::dvec3 nu = attUp_ + (bodyUp - attUp_) * attA;
                    if (vsg::length(nf) > 1e-4 && vsg::length(nu) > 1e-4) {
                        nf = vsg::normalize(nf);
                        vsg::dvec3 nr = vsg::cross(nf, nu);
                        if (vsg::length(nr) > 1e-4) {
                            attFwd_ = nf;
                            attRight_ = vsg::normalize(nr);
                            attUp_ = vsg::normalize(vsg::cross(attRight_, attFwd_));
                        } else {
                            attFwd_ = bodyFwd;
                            attRight_ = bodyRight;
                            attUp_ = bodyUp;
                        }
                    } else {
                        attFwd_ = bodyFwd;
                        attRight_ = bodyRight;
                        attUp_ = bodyUp;
                    }
                }
            }
        }

        vsg::dvec3 fwd = bodyAxisEcef(*target, 0);
        fwd = fwd - up * vsg::dot(fwd, up);
        double heading = 0.0;
        if (vsg::length(fwd) > 1e-6) {
            fwd = vsg::normalize(fwd);
            heading = std::atan2(vsg::dot(fwd, east), vsg::dot(fwd, north)); // 0 = north, +east
        }
        if (!haveHeading_) {
            smoothedHeading_ = heading;
            haveHeading_ = true;
        } else {
            const double a = 1.0 - std::exp(-dtSeconds / 0.35);
            smoothedHeading_ = wrapAngle(smoothedHeading_ + wrapAngle(heading - smoothedHeading_) * a);
        }
    }

    if (mode_ == Mode::Overview && followVehicle) {
        transActive_ = false;
        const double height = std::max(200.0, distance_ * 10.0);
        lookAt_->eye = pos + up * height;
        lookAt_->center = pos;
        lookAt_->up = north;
        viewRight_ = east;
        viewForward_ = -up;
        viewUp_ = north;
        return;
    }

    vsg::dvec3 dstEye, dstCenter, dstUp, dstForward, dstRight, dstScreenUp;
    const bool useSightlineFrame = alignWithNose_ && followVehicle && haveAttitude_ &&
                                   (mode_ == Mode::Chase || mode_ == Mode::Orbit);
    if (useSightlineFrame) {
        // Measure camera azimuth/elevation in the vehicle's smoothed 3-D nose sightline frame:
        // azimuth = pi sits straight behind the tail looking forward along the nose sightline.
        const double elevation = std::clamp(elevation_, kMinElevation, kMaxElevation);
        shownElevation_ = elevation;
        const vsg::dvec3 horizBody = attFwd_ * std::cos(azimuth_) + attRight_ * std::sin(azimuth_);
        const vsg::dvec3 dir = vsg::normalize(horizBody * std::cos(elevation) + attUp_ * std::sin(elevation));
        dstForward = -dir;
        dstRight = vsg::cross(dstForward, attUp_);
        if (vsg::length(dstRight) < 1e-6) dstRight = attRight_;
        dstRight = vsg::normalize(dstRight);
        dstScreenUp = vsg::normalize(vsg::cross(dstRight, dstForward));
        dstCenter = pos + dstRight * panRight_ + dstScreenUp * panUp_;
        dstEye = dstCenter + dir * distance_;
        // Keep the eye strictly above terrain even during inverted dives or low-altitude rolls.
        if (ground_ && distance_ < 2.0e5) {
            const double close = targetRadius_ > 0.0 ? std::clamp(targetRadius_, kMinDistanceSmallest, kFollowEyeClearanceM) : kFollowEyeClearanceM;
            const double clearance = std::min(kEyeClearanceMaxM, close + kFollowEyeClearanceRatio * distance_);
            const vsg::dvec3 eyeLla = ellipsoid_->convertECEFToLatLongAltitude(dstEye);
            if (auto h = ground_(eyeLla.x * kDeg, eyeLla.y * kDeg); h && eyeLla.z < *h + clearance) {
                dstEye += localUp(dstEye) * ((*h + clearance) - eyeLla.z);
                dstForward = vsg::normalize(dstCenter - dstEye);
                dstRight = vsg::cross(dstForward, attUp_);
                if (vsg::length(dstRight) < 1e-6) dstRight = east;
                dstRight = vsg::normalize(dstRight);
                dstScreenUp = vsg::normalize(vsg::cross(dstRight, dstForward));
            }
        }
        dstUp = dstScreenUp;
    } else {
        // Direction from focus to eye: azimuth measured clockwise from the reference
        // (heading or north), elevation above the horizon.
        const double reference = (mode_ == Mode::Chase && followVehicle) ? smoothedHeading_ : 0.0;
        const double az = reference + azimuth_;
        const vsg::dvec3 horizontal = north * std::cos(az) + east * std::sin(az);

        double elevation = elevation_;

        // The pan offset moves the eye too: probe the terrain from where the eye really orbits.
        vsg::dvec3 orbitCentre = pos;
        if (panRight_ != 0.0 || panUp_ != 0.0) {
            const vsg::dvec3 dir0 = horizontal * std::cos(elevation) + up * std::sin(elevation);
            vsg::dvec3 right0 = vsg::cross(-dir0, up);
            if (vsg::length(right0) < 1e-6) right0 = east;
            right0 = vsg::normalize(right0);
            const vsg::dvec3 screenUp0 = vsg::normalize(vsg::cross(right0, -dir0));
            orbitCentre = pos + right0 * panRight_ + screenUp0 * panUp_;
        }

        if (ground_ && distance_ < 2.0e5) {
            const double focusAltitude = ellipsoid_->convertECEFToLatLongAltitude(orbitCentre).z;
            const double maxClose = followVehicle ? kFollowEyeClearanceM : kEyeClearanceM;
            const double clearRatio = followVehicle ? kFollowEyeClearanceRatio : kEyeClearanceRatio;
            const double close = followVehicle && targetRadius_ > 0.0 ? std::clamp(targetRadius_, kMinDistanceSmallest, maxClose) : maxClose;
            const double clearance = std::min(kEyeClearanceMaxM, close + clearRatio * distance_);
            double minElevation = (followVehicle || heldAltitude_) ? -kPi / 2.0 : std::asin(std::clamp(clearance / distance_, -1.0, 1.0));

            for (int pass = 0; pass < 2; ++pass) {
                const double probeElevation = std::max(elevation, minElevation);
                const vsg::dvec3 probeDir = horizontal * std::cos(probeElevation) + up * std::sin(probeElevation);
                const vsg::dvec3 lla = ellipsoid_->convertECEFToLatLongAltitude(orbitCentre + probeDir * distance_);
                if (auto h = ground_(lla.x * kDeg, lla.y * kDeg)) {
                    const double needed = (*h + clearance) - focusAltitude;
                    minElevation = std::max(minElevation, std::asin(std::clamp(needed / distance_, -1.0, 1.0)));
                }
            }
            if (elevation < minElevation) elevation = std::min(minElevation, kMaxElevation);
        }
        if (distance_ >= 2.0e5) elevation = std::max(elevation, 0.0);

        if (const double radius = vsg::length(pos); radius > 1.0) {
            const double s = std::clamp((distance_ / radius - kFrameFromRadii) / (kFrameToRadii - kFrameFromRadii), 0.0, 1.0);
            if (s > 0.0) elevation = std::max(elevation, s * s * (3.0 - 2.0 * s) * (0.5 * kPi));
        }

        shownElevation_ = elevation;

        const vsg::dvec3 dir = horizontal * std::cos(elevation) + up * std::sin(elevation);
        dstForward = -dir;
        dstRight = vsg::cross(dstForward, up);
        if (vsg::length(dstRight) < 1e-6) dstRight = -east * std::cos(az) + north * std::sin(az);
        dstRight = vsg::normalize(dstRight);
        dstScreenUp = vsg::normalize(vsg::cross(dstRight, dstForward));
        dstCenter = pos + dstRight * panRight_ + dstScreenUp * panUp_;
        dstEye = dstCenter + dir * distance_;
        dstUp = dstScreenUp;
    }

    if (transActive_) {
        const double stepDt = std::max(dtSeconds, 0.0);
        transElapsed_ += stepDt;
        transFromCenter_ += transCarryVel_ * stepDt;
        transFromEye_ += transCarryVel_ * stepDt;
        const double u = std::clamp(transElapsed_ / std::max(transDuration_, 1e-3), 0.0, 1.0);
        // C2 quintic smootherstep for silky aircraft -> missile focus transitions.
        const double w = u * u * u * (u * (u * 6.0 - 15.0) + 10.0);
        vsg::dvec3 blendCenter = transFromCenter_ + (dstCenter - transFromCenter_) * w;
        vsg::dvec3 blendEye = transFromEye_ + (dstEye - transFromEye_) * w;
        vsg::dvec3 blendUp = transFromUp_ + (dstUp - transFromUp_) * w;
        if (vsg::length(blendUp) < 1e-6) blendUp = dstUp;
        blendUp = vsg::normalize(blendUp);
        if (ground_ && distance_ < 2.0e5) {
            const vsg::dvec3 eyeLla = ellipsoid_->convertECEFToLatLongAltitude(blendEye);
            if (auto h = ground_(eyeLla.x * kDeg, eyeLla.y * kDeg); h && eyeLla.z < *h + kEyeClearanceM) {
                blendEye += localUp(blendEye) * ((*h + kEyeClearanceM) - eyeLla.z);
            }
        }
        vsg::dvec3 bFwd = blendCenter - blendEye;
        if (vsg::length(bFwd) > 1e-6) {
            bFwd = vsg::normalize(bFwd);
            vsg::dvec3 bRight = vsg::cross(bFwd, blendUp);
            if (vsg::length(bRight) < 1e-6) bRight = dstRight;
            bRight = vsg::normalize(bRight);
            const vsg::dvec3 bUp = vsg::normalize(vsg::cross(bRight, bFwd));
            lookAt_->eye = blendEye;
            lookAt_->center = blendCenter;
            lookAt_->up = blendUp;
            viewRight_ = bRight;
            viewForward_ = bFwd;
            viewUp_ = bUp;
        } else {
            lookAt_->eye = dstEye;
            lookAt_->center = dstCenter;
            lookAt_->up = dstUp;
            viewRight_ = dstRight;
            viewForward_ = dstForward;
            viewUp_ = dstScreenUp;
        }
        if (u >= 1.0) transActive_ = false;
        return;
    }

    lookAt_->eye = dstEye;
    lookAt_->center = dstCenter;
    lookAt_->up = dstUp;
    viewRight_ = dstRight;
    viewForward_ = dstForward;
    viewUp_ = dstScreenUp;
}

} // namespace fsim::world
