#pragma once

// VIS-F optional native training-image provider (docs/architecture/modules/visualization/plan.md §6).
//
// Bridges fsim::World and fsim::vision::Sensors outside core simulation/training domains so headless
// builds never import graphics headers or link Vulkan/VSG. Enforces:
//  - Permitted-view separation: ActorPermitted mounts can never enable segmentation or read
//    diagnostic/referee metadata; RefereeDiagnostic mounts are segregated behind readDiagnostic().
//  - Explicit generation/tick/simTimeS/latency/validity metadata and owned buffer snapshots.
//  - Retained control-block generation checks: reset/close immediately invalidate stale handles.
//  - Drop policy semantics distinguishing presentation-only frame drops from strict observation cadence.
//  - Read-only rendering: capture() never steps World.

#include <fsim/Vision.h>
#include <fsim/World.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace fsim::training_vision {

enum class ViewPermission : std::uint8_t {
    ActorPermitted = 0,
    RefereeDiagnostic = 1,
};

enum class ImageFormat : std::uint8_t {
    Rgb8 = 0,
    Depth32F = 1,
    SegmentationU16 = 2,
};

enum class DropPolicy : std::uint8_t {
    PresentationOnly = 0,
    StrictObservationCadence = 1,
};

enum class CaptureStatus : std::uint8_t {
    Ok = 0,
    Empty = 1,
    StaleGeneration = 2,
    Closed = 3,
    PermissionDenied = 4,
    CadenceFrameDropped = 5,
    InvalidMount = 6,
};

struct MountSpec {
    std::uint64_t serviceId = 0;
    std::uint64_t vehicleId = 0; ///< optional; defaults to vehicle.id() when 0
    std::string mountName;
    vision::CameraSpec camera{};
    ViewPermission permission = ViewPermission::ActorPermitted;
    DropPolicy dropPolicy = DropPolicy::StrictObservationCadence;
    unsigned cadenceStride = 1; ///< render on ticks where (tick % cadenceStride) == 0
};

struct ImageFrameMeta {
    std::uint64_t serviceId = 0;
    std::uint64_t vehicleId = 0;
    std::string mountName;
    std::uint64_t generation = 0;
    std::uint64_t tick = 0;
    double simTimeS = 0.0;
    unsigned width = 0;
    unsigned height = 0;
    ImageFormat format = ImageFormat::Rgb8;
    ViewPermission permission = ViewPermission::ActorPermitted;
    DropPolicy dropPolicy = DropPolicy::StrictObservationCadence;
    double renderLatencyMs = 0.0;
    bool valid = false;
    bool diagnosticOnly = false;
    bool frameDropped = false;
};

/// Actor-safe owned image snapshot. Never carries segmentation IDs or referee timing diagnostics.
struct PermittedImageSnapshot {
    ImageFrameMeta meta{};
    std::vector<std::uint8_t> rgb; ///< width * height * 3 when valid
    std::vector<float> depthM;     ///< width * height when CameraSpec::depth is true, else empty
};

/// Referee/diagnostic-only owned snapshot. Only readable from a RefereeDiagnostic mount.
struct DiagnosticImageSnapshot {
    ImageFrameMeta meta{};
    std::vector<std::uint8_t> rgb;
    std::vector<float> depthM;
    std::vector<std::uint16_t> segmentationIds;
    vision::Sensors::Timing timing{};
};

struct ProviderOptions {
    vision::Options vision{};

    ProviderOptions() {
        // Strict actor isolation default: no shared-memory truth publication and no segmentation
        // unless the caller explicitly requests referee diagnostics.
        vision.publish = false;
        vision.segmentation = false;
    }
};

namespace detail {
struct ProviderState;
}

class TrainingVisionProvider;

/// Generation-checked child handle to a mounted camera. Safe to hold across provider moves,
/// resets, and close(): stale generations and closed providers fail cleanly without dangling access.
class MountHandle {
public:
    MountHandle() = default;

    bool valid() const noexcept;
    std::uint64_t generation() const noexcept { return generation_; }
    ViewPermission permission() const noexcept { return permission_; }
    std::uint64_t serviceId() const noexcept { return serviceId_; }
    std::uint64_t vehicleId() const noexcept { return vehicleId_; }

    /// Copy the latest actor-permitted snapshot into `out`.
    /// Non-consuming: repeated reads return identical owned bytes.
    CaptureStatus readPermitted(PermittedImageSnapshot& out) const;

    /// Copy the latest referee/diagnostic snapshot into `out`.
    /// Always returns CaptureStatus::PermissionDenied for ActorPermitted mounts.
    CaptureStatus readDiagnostic(DiagnosticImageSnapshot& out) const;

private:
    friend class TrainingVisionProvider;
    MountHandle(std::shared_ptr<detail::ProviderState> state,
                std::uint64_t generation,
                std::size_t slot,
                ViewPermission permission,
                std::uint64_t serviceId,
                std::uint64_t vehicleId) noexcept;

    std::shared_ptr<detail::ProviderState> state_;
    std::uint64_t generation_ = 0;
    std::size_t slot_ = 0;
    ViewPermission permission_ = ViewPermission::ActorPermitted;
    std::uint64_t serviceId_ = 0;
    std::uint64_t vehicleId_ = 0;
};

class TrainingVisionProvider {
public:
    explicit TrainingVisionProvider(World& world, const ProviderOptions& options = {});
    ~TrainingVisionProvider();

    TrainingVisionProvider(const TrainingVisionProvider&) = delete;
    TrainingVisionProvider& operator=(const TrainingVisionProvider&) = delete;
    TrainingVisionProvider(TrainingVisionProvider&& other) noexcept;
    TrainingVisionProvider& operator=(TrainingVisionProvider&& other) noexcept;

    /// Mount an offscreen camera for a service/vehicle.
    /// Throws fsim::Error if the provider is closed, parameters are invalid, or an ActorPermitted
    /// mount requests segmentation truth.
    MountHandle addMount(const Vehicle& vehicle, const MountSpec& spec);

    /// Remove an active mount for the current generation. Returns false for stale/invalid handles.
    bool removeMount(const MountHandle& handle);

    /// Render active mounts at `decisionTick` without stepping `World`, freezing owned per-mount
    /// snapshots. When `dropThisFrame` is true, no GPU render is submitted and each mount updates
    /// according to its DropPolicy (StrictObservationCadence vs PresentationOnly).
    CaptureStatus capture(std::uint64_t decisionTick, bool dropThisFrame = false);

    /// Advance the generation counter, invalidate all prior MountHandles, and rebind to `newWorld`
    /// (supporting full mission-episode reconstruction without dangling references).
    std::uint64_t notifyReset(World& newWorld, const ProviderOptions& options);
    std::uint64_t notifyReset(World& newWorld);
    std::uint64_t notifyReset();

    /// Release GPU resources and close the control block so all existing handles reject reads.
    void close() noexcept;

    std::uint64_t generation() const noexcept;
    bool closed() const noexcept;
    std::size_t activeMountCount() const noexcept;
    std::uint64_t captureCount() const noexcept;

private:
    std::shared_ptr<detail::ProviderState> state_;
};

} // namespace fsim::training_vision
