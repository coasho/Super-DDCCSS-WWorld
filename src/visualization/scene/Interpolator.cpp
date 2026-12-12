#include "visualization/scene/Interpolator.h"

#include "foundation/platform/Clock.h"
#include "foundation/core/Attitude.h"

#include <algorithm>
#include <cmath>

namespace fsim::world {

namespace {

using core::attitude::bodyToEcefFromQuaternion;
using core::attitude::slerp;

constexpr double kTwoPi = 6.28318530717958647692;

double lerp(double a, double b, double t) noexcept { return a + (b - a) * t; }

double lerpFinite(double a, double b, double t) noexcept {
    return (std::isfinite(a) && std::isfinite(b)) ? a + (b - a) * t : b;
}

double lerpAngle(double a, double b, double t) noexcept {
    if (!std::isfinite(a) || !std::isfinite(b)) return b;
    const double delta = std::remainder(b - a, kTwoPi);
    return std::remainder(a + delta * t, kTwoPi);
}

void rotateBodyToEcef(const double* R, const double* v, double* out) noexcept {
    for (int r = 0; r < 3; ++r)
        out[r] = R[r * 3 + 0] * v[0] + R[r * 3 + 1] * v[1] + R[r * 3 + 2] * v[2];
}

// Integrate Attitude.h's ECEF->body quaternion by body-frame angular rate
// omegaBody over dt (positive or negative): since bodyToEcefFromQuaternion maps
// q to R_b2e = R_std(q), body-fixed angular rate integrates by Hamilton
// right-multiplication q * exp(+0.5*w*dt).
void integrateBodyAttitude(const double* qIn, const double* omegaBody, double dt, double* qOut) noexcept {
    const double wx = std::isfinite(omegaBody[0]) ? omegaBody[0] : 0.0;
    const double wy = std::isfinite(omegaBody[1]) ? omegaBody[1] : 0.0;
    const double wz = std::isfinite(omegaBody[2]) ? omegaBody[2] : 0.0;
    const double omegaMag = std::hypot(std::hypot(wx, wy), wz);
    const double angle = omegaMag * dt;
    if (!(std::abs(angle) > 1e-12) || !(omegaMag > 0.0) || !std::isfinite(angle)) {
        for (int i = 0; i < 4; ++i) qOut[i] = qIn[i];
        return;
    }
    const double half = 0.5 * angle;
    const double s = std::sin(half) / omegaMag; // sin(|w|*dt/2) / |w| (signed with dt)
    const double dw = std::cos(half), dx = s * wx, dy = s * wy, dz = s * wz;
    const double aw = qIn[0], ax = qIn[1], ay = qIn[2], az = qIn[3];
    double rw = aw * dw - ax * dx - ay * dy - az * dz;
    double rx = aw * dx + ax * dw + ay * dz - az * dy;
    double ry = aw * dy - ax * dz + ay * dw + az * dx;
    double rz = aw * dz + ax * dy - ay * dx + az * dw;
    const double n = std::hypot(std::hypot(rw, rx), std::hypot(ry, rz));
    if (n > 0.0 && std::isfinite(n)) {
        qOut[0] = rw / n;
        qOut[1] = rx / n;
        qOut[2] = ry / n;
        qOut[3] = rz / n;
    } else {
        for (int i = 0; i < 4; ++i) qOut[i] = qIn[i];
    }
}

} // namespace

Interpolator::Interpolator(std::size_t vehicles) : vehicles_(vehicles), out_(vehicles) {}

void Interpolator::reset() noexcept {
    ring_.clear();
    stepSeconds_ = 1.0 / 60.0;
    renderTime_ = 0.0;
    frameSeconds_ = 0.0;
    frameWindow_.fill(0.0);
    frameWindowCount_ = 0;
    frameWindowPos_ = 0;
    clockStarted_ = false;
    spacingInitialized_ = false;
    pace_ = 1.0;
}

void Interpolator::push(const sim::SnapshotBatch& batch) {
    if (batch.states.size() != vehicles_) return;
    if (!ring_.empty() && batch.simTime < ring_.back().simTime - 1e-6) {
        // Simulation reset, replay loop, or world replacement: clear stale history cleanly.
        reset();
    }
    if (!ring_.empty() && batch.simTime <= ring_.back().simTime) {
        // Same sim time (paused / duplicate): refresh the newest sample and wall stamp.
        ring_.back().states = batch.states;
        if (batch.wallNs != 0) ring_.back().wallNs = batch.wallNs;
        return;
    }
    if (!ring_.empty()) {
        const double spacing = batch.simTime - ring_.back().simTime;
        if (spacing > 1e-6 && spacing < 1.0) {
            if (!spacingInitialized_) {
                stepSeconds_ = spacing;
                spacingInitialized_ = true;
            } else {
                stepSeconds_ = 0.9 * stepSeconds_ + 0.1 * spacing;
            }
        }
    }
    ring_.push_back(Sample{batch.simTime, batch.wallNs, batch.states});
    while (ring_.size() > kRing) ring_.pop_front();
    if (autoPace_ && ring_.size() >= 6 && ring_.back().wallNs != 0) {
        // Find the oldest contiguous sample after any > 0.25 s startup/attach gap so
        // initial world creation latency never depresses steady-state pace_.
        std::size_t baseIdx = 0;
        for (std::size_t k = ring_.size() - 1; k > 0; --k) {
            if (ring_[k].wallNs == 0 || ring_[k - 1].wallNs == 0 ||
                static_cast<double>(ring_[k].wallNs - ring_[k - 1].wallNs) * 1e-9 > 0.25) {
                baseIdx = k;
                break;
            }
        }
        if (baseIdx + 2 < ring_.size() && ring_.back().wallNs > ring_[baseIdx].wallNs) {
            const double dSim = ring_.back().simTime - ring_[baseIdx].simTime;
            const double dWall = static_cast<double>(ring_.back().wallNs - ring_[baseIdx].wallNs) * 1e-9;
            if (dSim > 1e-6 && dWall > 0.25) {
                double measured = std::clamp(dSim / dWall, 0.05, 20.0);
                // Near nominal 1x real time, lock cleanly to 1.0 so OS timer jitter or brief sim spikes never wobble pace.
                if (std::abs(measured - 1.0) < 0.08) measured = 1.0;
                pace_ += 0.06 * (measured - pace_);
            }
        }
    }
    if (!clockStarted_) {
        renderTime_ = batch.simTime - delaySteps_ * stepSeconds_;
        clockStarted_ = true;
    }
}

bool Interpolator::update(double frameSeconds, double timeFactor, bool paused) {
    if (ring_.empty()) return false;
    if (ring_.size() == 1) {
        out_ = ring_.back().states;
        renderTime_ = ring_.back().simTime;
        return false;
    }

    // Advance the render clock and keep it `delaySteps_` behind the simulation.
    // Clamp outlier display frames (e.g. first-frame .glb load or shader compile)
    // and filter via a 5-sample trimmed mean + EMA so neither a 350 ms load frame
    // nor 3.5 ms / 11.5 ms GPU jitter destabilizes per-frame motion.
    const double rawDt = std::isfinite(frameSeconds) ? std::clamp(frameSeconds, 0.0, 0.05) : 0.0;
    if (rawDt > 0.0) {
        const double sampleDt = (frameWindowCount_ == 0) ? std::min(rawDt, 1.0 / 60.0) : rawDt;
        frameWindow_[frameWindowPos_] = sampleDt;
        frameWindowPos_ = (frameWindowPos_ + 1) % frameWindow_.size();
        if (frameWindowCount_ < frameWindow_.size()) ++frameWindowCount_;
        double estDt = sampleDt;
        if (frameWindowCount_ >= 3) {
            std::array<double, 5> sorted = frameWindow_;
            const std::size_t n = std::min(frameWindowCount_, sorted.size());
            for (std::size_t i = 1; i < n; ++i) {
                const double v = sorted[i];
                std::size_t j = i;
                while (j > 0 && sorted[j - 1] > v) { sorted[j] = sorted[j - 1]; --j; }
                sorted[j] = v;
            }
            double sum = 0.0;
            for (std::size_t i = 1; i + 1 < n; ++i) sum += sorted[i];
            estDt = sum / static_cast<double>(n - 2);
        }
        if (frameSeconds_ <= 0.0) frameSeconds_ = estDt;
        else frameSeconds_ += 0.15 * (estDt - frameSeconds_);
    }
    const double stepDt = (rawDt > 0.0) ? frameSeconds_ : 0.0;
    const Sample& last = ring_.back();
    const double sincePublish = last.wallNs != 0
        ? static_cast<double>(platform::Clock::nanoseconds() - last.wallNs) * 1e-9
        : 0.0;
    double effectiveFactor = timeFactor;
    if (autoPace_) {
        effectiveFactor = (last.wallNs != 0 && sincePublish > 0.5) ? 0.0 : pace_;
    }
    const double prevRenderTime = renderTime_;
    const double maxExtrap = std::max(0.25, 4.0 * stepSeconds_);
    if (!paused && effectiveFactor > 0.0 && stepDt > 0.0) {
        // Smooth C1 ease-out brake when extrapolating ahead of the newest snapshot:
        // prevents running into a hard clamp wall (freeze -> teleport cycles) if a
        // simulation tick briefly stalls.
        const double lead = std::max(0.0, renderTime_ - last.simTime);
        const double frac = std::clamp(lead / maxExtrap, 0.0, 1.0);
        const double brake = (1.0 - frac) * (1.0 - frac);
        renderTime_ += stepDt * effectiveFactor * brake;
        double estimate = last.simTime;
        if (last.wallNs != 0) {
            estimate += std::clamp(sincePublish, 0.0, maxExtrap) * effectiveFactor;
        }
        const double target = estimate - delaySteps_ * stepSeconds_;
        const double err = target - renderTime_;
        if (std::abs(err) > 2.0) {
            // Large discontinuity (seek, reset, or multi-second pause): snap cleanly.
            renderTime_ = target;
        } else if (std::abs(err) > 2.0 * stepSeconds_) {
            // Moderate transient jitter or CPU hiccup: smooth bounded catch-up without visible jump.
            const double maxSlew = 0.25 * stepDt * effectiveFactor;
            renderTime_ += std::clamp(err * 0.10, -maxSlew, maxSlew);
        } else {
            // Fine drift correction: at most 2.5% speed modulation.
            const double maxDrift = 0.025 * stepDt * effectiveFactor;
            renderTime_ += std::clamp(err * 0.05, -maxDrift, maxDrift);
        }
        // Outside large timeline seeks, never rewind renderTime_ backwards (prevents
        // aircraft flying in reverse) and never exceed last.simTime + maxExtrap.
        if (std::abs(err) <= 2.0) {
            renderTime_ = std::clamp(renderTime_, prevRenderTime, last.simTime + maxExtrap);
        }
    }
    sample();
    return true;
}

bool Interpolator::updateAt(double simTime) {
    if (ring_.empty()) return false;
    if (ring_.size() == 1) {
        out_ = ring_.back().states;
        renderTime_ = ring_.back().simTime;
        return false;
    }
    renderTime_ = simTime;
    sample();
    return true;
}

void Interpolator::sample() {
    const double newest = ring_.back().simTime;
    // Find the bracketing pair.
    if (renderTime_ <= ring_.front().simTime) {
        out_ = ring_.front().states;
        return;
    }
    if (renderTime_ >= newest) {
        const double maxExtrap = std::max(0.25, 4.0 * stepSeconds_);
        const double dt = std::min(renderTime_ - newest, maxExtrap); // bounded extrapolation matching update()
        const auto& b = ring_.back().states;
        for (std::size_t i = 0; i < vehicles_; ++i) extrapolate(b[i], dt, out_[i]);
        return;
    }
    std::size_t hi = 1;
    while (hi < ring_.size() && ring_[hi].simTime < renderTime_) ++hi;
    const Sample& a = ring_[hi - 1];
    const Sample& b = ring_[hi];
    const double span = b.simTime - a.simTime;
    const double t = span > 0.0 ? std::clamp((renderTime_ - a.simTime) / span, 0.0, 1.0) : 1.0;
    for (std::size_t i = 0; i < vehicles_; ++i) blend(a.states[i], b.states[i], span, t, out_[i]);
}

void Interpolator::blend(const sim::VehicleState& a, const sim::VehicleState& b, double span, double t, sim::VehicleState& out) {
    out = b; // discrete fields (flags, counts, engine data) from the newer sample
    // A vehicle not yet present in the older sample (its slot empty, at Earth's centre):
    // never interpolate from (0,0,0). When the newer sample has valid motion, smoothly
    // back-extrapolate over the batch span so a newly released missile glides off its
    // rail at 1x speed (even when unpopulated a.simTime == 0.0 at t > 5 s).
    if (a.positionEcef[0] == 0.0 && a.positionEcef[1] == 0.0 && a.positionEcef[2] == 0.0) {
        const double dt = (std::isfinite(span) && span > 1e-9) ? span : (b.simTime - a.simTime);
        const double dtBack = -(1.0 - t) * dt;
        const double speed2 = b.velocityBodyMs[0] * b.velocityBodyMs[0] +
                              b.velocityBodyMs[1] * b.velocityBodyMs[1] +
                              b.velocityBodyMs[2] * b.velocityBodyMs[2];
        const double r0Norm2 = b.rotationBodyToEcef[0] * b.rotationBodyToEcef[0] +
                               b.rotationBodyToEcef[3] * b.rotationBodyToEcef[3] +
                               b.rotationBodyToEcef[6] * b.rotationBodyToEcef[6];
        if (std::isfinite(dt) && dt > 1e-9 && dt < 0.5 && dtBack < 0.0 &&
            std::isfinite(speed2) && speed2 > 1e-6 && std::isfinite(r0Norm2) && r0Norm2 > 0.5) {
            extrapolate(b, dtBack, out);
        }
        return;
    }

    // Slot-reuse / replay discontinuity guard: never interpolate a vehicle across a multi-km
    // non-physical teleport (e.g. a recycled slot or stale pre-spawn state). Snap cleanly to `b`.
    {
        const double dx = b.positionEcef[0] - a.positionEcef[0];
        const double dy = b.positionEcef[1] - a.positionEcef[1];
        const double dz = b.positionEcef[2] - a.positionEcef[2];
        const double jumpM = std::hypot(std::hypot(dx, dy), dz);
        const double maxSpd = std::max({std::isfinite(a.airspeedTrueMs) ? std::abs(a.airspeedTrueMs) : 0.0,
                                        std::isfinite(b.airspeedTrueMs) ? std::abs(b.airspeedTrueMs) : 0.0,
                                        500.0});
        const double effSpan = (std::isfinite(span) && span > 1e-6) ? span : 0.05;
        if (jumpM > std::max(1500.0, 8.0 * maxSpd * effSpan)) {
            return;
        }
    }

    // C1 Cubic Hermite position interpolation using ECEF velocities at both endpoints,
    // eliminating chord corner-cutting during high-G missile/fighter turns while falling
    // back cleanly to linear interpolation across discontinuities or synthetic zero-velocity tests.
    bool usedHermite = false;
    const double dt = b.simTime - a.simTime;
    if (std::isfinite(dt) && dt > 1e-9 && dt < 2.0) {
        double va[3], vb[3];
        rotateBodyToEcef(a.rotationBodyToEcef, a.velocityBodyMs, va);
        rotateBodyToEcef(b.rotationBodyToEcef, b.velocityBodyMs, vb);
        const double chord[3] = {b.positionEcef[0] - a.positionEcef[0], b.positionEcef[1] - a.positionEcef[1],
                                 b.positionEcef[2] - a.positionEcef[2]};
        const double midV[3] = {0.5 * (va[0] + vb[0]) * dt, 0.5 * (va[1] + vb[1]) * dt, 0.5 * (va[2] + vb[2]) * dt};
        const double chordLen = std::hypot(std::hypot(chord[0], chord[1]), chord[2]);
        const double midLen = std::hypot(std::hypot(midV[0], midV[1]), midV[2]);
        const double diffLen = std::hypot(std::hypot(chord[0] - midV[0], chord[1] - midV[1]), chord[2] - midV[2]);
        if (std::isfinite(chordLen) && std::isfinite(midLen) && std::isfinite(diffLen) &&
            midLen > 1e-3 && chordLen > 1e-6 && diffLen <= 0.35 * std::max(chordLen, midLen)) {
            const double t2 = t * t, t3 = t2 * t;
            const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
            const double h10 = (t3 - 2.0 * t2 + t) * dt;
            const double h01 = -2.0 * t3 + 3.0 * t2;
            const double h11 = (t3 - t2) * dt;
            for (int i = 0; i < 3; ++i)
                out.positionEcef[i] = h00 * a.positionEcef[i] + h10 * va[i] + h01 * b.positionEcef[i] + h11 * vb[i];
            usedHermite = true;
        }
    }
    for (int i = 0; i < 3; ++i) {
        if (!usedHermite) out.positionEcef[i] = lerp(a.positionEcef[i], b.positionEcef[i], t);
        out.velocityBodyMs[i] = lerpFinite(a.velocityBodyMs[i], b.velocityBodyMs[i], t);
        out.velocityNedMs[i] = lerpFinite(a.velocityNedMs[i], b.velocityNedMs[i], t);
        out.angularRateBodyRadS[i] = lerpFinite(a.angularRateBodyRadS[i], b.angularRateBodyRadS[i], t);
        out.eulerRad[i] = lerpAngle(a.eulerRad[i], b.eulerRad[i], t);
    }
    out.simTime = lerp(a.simTime, b.simTime, t);
    out.altitudeMslM = lerpFinite(a.altitudeMslM, b.altitudeMslM, t);
    out.altitudeAglM = lerpFinite(a.altitudeAglM, b.altitudeAglM, t);
    out.airspeedTrueMs = lerpFinite(a.airspeedTrueMs, b.airspeedTrueMs, t);
    out.mach = lerpFinite(a.mach, b.mach, t);
    out.alphaRad = lerpFinite(a.alphaRad, b.alphaRad, t);
    out.betaRad = lerpFinite(a.betaRad, b.betaRad, t);
    out.loadFactor = lerpFinite(a.loadFactor, b.loadFactor, t);
    out.aileronRad = lerpFinite(a.aileronRad, b.aileronRad, t);
    out.elevatorRad = lerpFinite(a.elevatorRad, b.elevatorRad, t);
    out.rudderRad = lerpFinite(a.rudderRad, b.rudderRad, t);
    out.flapsRad = lerpFinite(a.flapsRad, b.flapsRad, t);
    out.leadingEdgeFlapRad = lerpFinite(a.leadingEdgeFlapRad, b.leadingEdgeFlapRad, t);
    out.speedbrakePosition = static_cast<float>(lerpFinite(a.speedbrakePosition, b.speedbrakePosition, t));
    out.gearPosition = lerpFinite(a.gearPosition, b.gearPosition, t);
    if (a.wheelCount == b.wheelCount) {
        const int wc = std::min(b.wheelCount, sim::VehicleState::kMaxWheels);
        for (int w = 0; w < wc; ++w) {
            out.wheelCompressionM[w] = lerpFinite(a.wheelCompressionM[w], b.wheelCompressionM[w], t);
            out.wheelSteerRad[w] = lerpFinite(a.wheelSteerRad[w], b.wheelSteerRad[w], t);
            out.wheelSpeedMs[w] = lerpFinite(a.wheelSpeedMs[w], b.wheelSpeedMs[w], t);
        }
    }
    if (a.engineCount == b.engineCount) {
        const int ec = std::min(b.engineCount, sim::VehicleState::kMaxEngines);
        for (int e = 0; e < ec; ++e) {
            out.thrustN[e] = lerpFinite(a.thrustN[e], b.thrustN[e], t);
            out.afterburner[e] = lerpFinite(a.afterburner[e], b.afterburner[e], t);
            out.engineN2[e] = lerpFinite(a.engineN2[e], b.engineN2[e], t);
            out.nozzlePosition[e] = lerpFinite(a.nozzlePosition[e], b.nozzlePosition[e], t);
            out.throttlePosition[e] = lerpFinite(a.throttlePosition[e], b.throttlePosition[e], t);
            out.engineRpm[e] = lerpFinite(a.engineRpm[e], b.engineRpm[e], t);
        }
    }
    slerp(a.attitudeEcefToBody, b.attitudeEcefToBody, t, out.attitudeEcefToBody);
    bodyToEcefFromQuaternion(out.attitudeEcefToBody, out.rotationBodyToEcef);
}

void Interpolator::extrapolate(const sim::VehicleState& b, double dt, sim::VehicleState& out) {
    out = b;
    if (dt == 0.0 || !std::isfinite(dt)) return;
    // Integrate attitude with body angular rates (eliminates frozen-angle stepping on high-G turns)
    // and advance (or back-extrapolate on spawn) position with midpoint-rotated ECEF velocity.
    double qHalf[4], rHalf[9];
    integrateBodyAttitude(b.attitudeEcefToBody, b.angularRateBodyRadS, 0.5 * dt, qHalf);
    bodyToEcefFromQuaternion(qHalf, rHalf);
    integrateBodyAttitude(b.attitudeEcefToBody, b.angularRateBodyRadS, dt, out.attitudeEcefToBody);
    bodyToEcefFromQuaternion(out.attitudeEcefToBody, out.rotationBodyToEcef);
    double vMid[3];
    rotateBodyToEcef(rHalf, b.velocityBodyMs, vMid);
    for (int r = 0; r < 3; ++r) {
        out.positionEcef[r] = b.positionEcef[r] + vMid[r] * dt;
    }
    out.simTime = b.simTime + dt;
}

} // namespace fsim::world
