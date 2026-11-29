#pragma once

#include "contracts/world_stream/SnapshotBatch.h"
#include "fsim/VehicleState.h"

#include <array>
#include <deque>
#include <vector>

namespace fsim::world {

/// Turns the simulation's irregular, lower-rate snapshot stream into smooth
/// per-frame states (design 6.4 "Viewer time").
///
/// A render-side simulation clock advances with wall time x time factor and is
/// kept a small, fixed delay behind the newest snapshot; each frame the two
/// snapshots bracketing that clock (from a short ring of recent ones) are
/// interpolated: position lerp, attitude slerp. If the clock runs past the
/// newest snapshot (sim thread stalled or starved) the state is extrapolated
/// with the body velocity, up to a limit. A vehicle that is not in the older
/// snapshot (its slot empty) is where the newer one has it.
class Interpolator {
public:
    explicit Interpolator(std::size_t vehicles);

    /// Feed a freshly acquired batch (render thread).
    void push(const sim::SnapshotBatch& batch);

    /// Advance the render clock by `frameSeconds` of wall time and produce the
    /// interpolated states. Returns false until two batches have been seen
    /// (then `states()` holds the newest raw batch).
    bool update(double frameSeconds, double timeFactor, bool paused);

    /// The states at `simTime` exactly, on a clock of the caller's (a replay's, its next frame already pushed so the
    /// time is bracketed). Returns false until two batches have been seen.
    bool updateAt(double simTime);

    const std::vector<sim::VehicleState>& states() const noexcept { return out_; }
    double renderSimTime() const noexcept { return renderTime_; }
    double pace() const noexcept { return pace_; }
    double stepSeconds() const noexcept { return stepSeconds_; }
    double oldestSimTime() const noexcept { return ring_.empty() ? 0.0 : ring_.front().simTime; }
    double newestSimTime() const noexcept { return ring_.empty() ? 0.0 : ring_.back().simTime; }
    std::int64_t newestWallNs() const noexcept { return ring_.empty() ? 0 : ring_.back().wallNs; }
    std::size_t ringSize() const noexcept { return ring_.size(); }

    /// Delay behind the newest snapshot, in agent steps (default 2.0).
    void setDelaySteps(double steps) noexcept { delaySteps_ = steps; }

    /// In live mirror mode, automatically track the publisher's simulation-to-wall
    /// pace from the sliding snapshot window (biasing cleanly to 1.0x near real time)
    /// while keeping all interpolation on uniform simulation timestamps.
    void setAutoPace(bool on) noexcept { autoPace_ = on; if (!on) pace_ = 1.0; }

    /// Discard buffered snapshots and restart clock synchronization cleanly.
    void reset() noexcept;

private:
    struct Sample {
        double simTime = 0.0;
        std::int64_t wallNs = 0;
        std::vector<sim::VehicleState> states;
    };
    static void blend(const sim::VehicleState& a, const sim::VehicleState& b, double span, double t, sim::VehicleState& out);
    static void extrapolate(const sim::VehicleState& b, double dt, sim::VehicleState& out);
    void sample(); // out_ at renderTime_ (ring_ holds two samples or more)

    std::size_t vehicles_;
    std::deque<Sample> ring_;          ///< oldest .. newest, at most kRing entries
    static constexpr std::size_t kRing = 32;
    std::vector<sim::VehicleState> out_;
    double stepSeconds_ = 1.0 / 60.0;  ///< measured from snapshot spacing
    double renderTime_ = 0.0;
    double delaySteps_ = 2.0;
    double frameSeconds_ = 0.0;        ///< filtered frame period (the display cadence, without CPU-side jitter)
    std::array<double, 5> frameWindow_{};
    std::size_t frameWindowCount_ = 0;
    std::size_t frameWindowPos_ = 0;
    bool clockStarted_ = false;
    bool spacingInitialized_ = false;
    bool autoPace_ = false;
    double pace_ = 1.0;
};

} // namespace fsim::world
