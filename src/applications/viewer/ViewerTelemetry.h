#pragma once

// Diagnostic / Telemetry Facade encapsulating --stats, --perf-trace,
// FSIM_VIEWER_POSE_TRACE, --trace, and --probe cleanly outside main.cpp.

#include "applications/viewer/SessionSnapshot.h"
#include "visualization/render/GpuTimer.h"
#include "visualization/render/Viewer.h"
#include "visualization/scene/CameraController.h"
#include "visualization/scene/VehicleVisuals.h"
#include "visualization/vfx/effects/FlowVolumes.h"
#include "visualization/vfx/effects/WingVapour.h"

#include <vsg/maths/vec3.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace fsim::app {

struct ViewerTelemetryConfig {
    double statsDurationS = 0.0;
    double statsBudgetMs = 6.875;
    std::string perfTracePath;
    std::string poseTracePath;
    int traceSlot = -1;
    bool probe = false;
    bool interpolate = true;
};

class ViewerTelemetry {
public:
    explicit ViewerTelemetry(ViewerTelemetryConfig config);
    ~ViewerTelemetry();
    ViewerTelemetry(const ViewerTelemetry&) = delete;
    ViewerTelemetry& operator=(const ViewerTelemetry&) = delete;

    bool wantsGpuTimer() const noexcept { return config_.statsDurationS > 0.0 || perfTraceFile_ != nullptr; }

    void accumulateTactMs(double ms) noexcept { stats_.tactMs += ms; }
    void accumulateFlowCost(const world::FlowVolumes::Cost& cost) noexcept;

    /// Emit 1 Hz console trace for `--trace <slot>`.
    void maybePrintVehicleTrace(const SessionFrame& frame);

    /// Record pre-present pose trace and stage perf-trace row for the current GPU ring slot.
    void recordPreFrame(const SessionFrame& frame,
                        int selectedSlot,
                        const sim::VehicleState* target,
                        const world::VehicleVisuals& visuals,
                        const world::WingVapour& vapour,
                        const world::CameraController& camera,
                        const render::Viewer& viewer,
                        const vsg::EllipsoidModel& ellipsoid,
                        const vsg::dvec3& sunDir,
                        std::size_t perfWritePool);

    /// Complete post-present perf-trace CSV write, --stats summary, and --probe smoothness summary.
    /// Returns true if `--stats` or `--probe` completed and requests clean viewer exit.
    bool recordPostFrame(const SessionFrame& frame,
                         int selectedSlot,
                         double wallSeconds,
                         render::Viewer& viewer,
                         render::GpuTimer& gpuTimer,
                         std::size_t perfWritePool,
                         bool isDemo);

    void close() noexcept;

private:
    struct PerfTraceRow {
        bool populated = false;
        std::uint64_t frame = 0;
        double wallS = 0.0, simS = 0.0, dtMs = 0.0, fpsInst = 0.0, fpsSmooth = 0.0;
        std::string targetName;
        int isWeapon = 0, aliveCount = 0, debrisCount = 0;
        double altM = 0.0, mach = 0.0, alphaDeg = 0.0, betaDeg = 0.0, loadG = 0.0, afterburner = 0.0;
        int camMode = 0, alignNose = 0;
        double camDistM = 0.0, camAzBodyDeg = 0.0, camElBodyDeg = 0.0;
        double camAzEnuDeg = 0.0, camElEnuDeg = 0.0, camViewPitchDeg = 0.0, camAltM = 0.0;
        double camVsExhaustDeg = 0.0, camVsSunDeg = 0.0;
        world::WingVapour::Telemetry vap{};
        double cpuAppMs = 0.0, cpuRecordMs = 0.0, cpuPresentMs = 0.0;
    };

    struct Stats {
        double window = 0.0, cpu0 = 0.0, maxFrame = 0.0;
        int frames = 0, late = 0;
        double lastMean = 0.0;
        render::Viewer::FrameTiming sum{}, worst{};
        std::vector<float> each;
        double flowGpu = 0.0, flowCpu = 0.0, flowPack = 0.0;
        double flowGpuMax = 0.0, flowCpuMax = 0.0, flowWorker = 0.0, flowWorkerMax = 0.0;
        std::uint64_t flowWaiting = 0;
        std::uint64_t flowLeaves = 0, flowPages = 0;
        int flowFrames = 0;
        double tactMs = 0.0;
    };

    ViewerTelemetryConfig config_;

    std::FILE* poseTraceFile_ = nullptr;
    std::vector<char> poseTraceBuf_;
    std::int64_t poseTraceStartNs_ = 0;
    std::uint64_t poseTraceFrame_ = 0;

    std::FILE* perfTraceFile_ = nullptr;
    std::vector<char> perfTraceBuf_;
    std::int64_t perfTraceStartNs_ = 0;
    std::uint64_t perfTraceFrame_ = 0;
    std::array<PerfTraceRow, render::GpuTimer::kRing> perfTraceRing_{};

    Stats stats_{};
    double lastVehicleTraceTime_ = -1.0;

    std::vector<double> probeSpeeds_;
    std::vector<double> probeDistances_;
    vsg::dvec3 probeLastPos_{0.0, 0.0, 0.0};
    bool probeHavePos_ = false;
    int probeWarmup_ = 60;
};

} // namespace fsim::app
