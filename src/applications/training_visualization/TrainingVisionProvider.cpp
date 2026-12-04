#include "applications/training_visualization/TrainingVisionProvider.h"

#include <algorithm>
#include <cstring>
#include <mutex>
#include <utility>

namespace fsim::training_vision {

namespace detail {

struct MountRecord {
    bool active = false;
    unsigned cameraIndex = 0;
    MountSpec spec{};
    bool hasValidFrame = false;
    bool cadenceDropped = false;
    PermittedImageSnapshot permitted{};
    DiagnosticImageSnapshot diagnostic{};
};

struct ProviderState {
    mutable std::mutex mutex;
    World* world = nullptr;
    ProviderOptions options{};
    std::unique_ptr<vision::Sensors> sensors;
    std::uint64_t generation = 1;
    std::uint64_t captures = 0;
    bool closed = false;
    std::vector<MountRecord> mounts;
};

} // namespace detail

namespace {

template <typename T>
void copyBuffer(const T* src, std::size_t count, std::vector<T>& dst) {
    if (!src || count == 0) {
        dst.clear();
        return;
    }
    dst.resize(count);
    std::memcpy(dst.data(), src, count * sizeof(T));
}

CaptureStatus validateHandleLocked(const detail::ProviderState& state,
                                   std::uint64_t generation,
                                   std::size_t slot) noexcept {
    if (state.closed) return CaptureStatus::Closed;
    if (generation == 0 || generation != state.generation) return CaptureStatus::StaleGeneration;
    if (slot >= state.mounts.size() || !state.mounts[slot].active) return CaptureStatus::InvalidMount;
    return CaptureStatus::Ok;
}

} // namespace

MountHandle::MountHandle(std::shared_ptr<detail::ProviderState> state,
                         std::uint64_t generation,
                         std::size_t slot,
                         ViewPermission permission,
                         std::uint64_t serviceId,
                         std::uint64_t vehicleId) noexcept
    : state_(std::move(state)),
      generation_(generation),
      slot_(slot),
      permission_(permission),
      serviceId_(serviceId),
      vehicleId_(vehicleId) {}

bool MountHandle::valid() const noexcept {
    if (!state_) return false;
    std::lock_guard<std::mutex> lock(state_->mutex);
    return validateHandleLocked(*state_, generation_, slot_) == CaptureStatus::Ok;
}

CaptureStatus MountHandle::readPermitted(PermittedImageSnapshot& out) const {
    out = PermittedImageSnapshot{};
    if (!state_) return CaptureStatus::InvalidMount;
    std::lock_guard<std::mutex> lock(state_->mutex);
    const CaptureStatus status = validateHandleLocked(*state_, generation_, slot_);
    if (status != CaptureStatus::Ok) return status;

    const detail::MountRecord& rec = state_->mounts[slot_];
    if (rec.cadenceDropped && rec.spec.dropPolicy == DropPolicy::StrictObservationCadence) {
        out.meta = rec.permitted.meta;
        out.meta.valid = false;
        out.meta.frameDropped = true;
        return CaptureStatus::CadenceFrameDropped;
    }
    if (!rec.hasValidFrame) return CaptureStatus::Empty;

    out = rec.permitted;
    return CaptureStatus::Ok;
}

CaptureStatus MountHandle::readDiagnostic(DiagnosticImageSnapshot& out) const {
    out = DiagnosticImageSnapshot{};
    if (permission_ != ViewPermission::RefereeDiagnostic) return CaptureStatus::PermissionDenied;
    if (!state_) return CaptureStatus::InvalidMount;
    std::lock_guard<std::mutex> lock(state_->mutex);
    const CaptureStatus status = validateHandleLocked(*state_, generation_, slot_);
    if (status != CaptureStatus::Ok) return status;

    const detail::MountRecord& rec = state_->mounts[slot_];
    if (rec.spec.permission != ViewPermission::RefereeDiagnostic) return CaptureStatus::PermissionDenied;
    if (rec.cadenceDropped && rec.spec.dropPolicy == DropPolicy::StrictObservationCadence) {
        out.meta = rec.diagnostic.meta;
        out.meta.valid = false;
        out.meta.frameDropped = true;
        return CaptureStatus::CadenceFrameDropped;
    }
    if (!rec.hasValidFrame) return CaptureStatus::Empty;

    out = rec.diagnostic;
    return CaptureStatus::Ok;
}

TrainingVisionProvider::TrainingVisionProvider(World& world, const ProviderOptions& options)
    : state_(std::make_shared<detail::ProviderState>()) {
    state_->world = &world;
    state_->options = options;
    state_->sensors = std::make_unique<vision::Sensors>(world, options.vision);
    state_->generation = 1;
}

TrainingVisionProvider::~TrainingVisionProvider() {
    close();
}

TrainingVisionProvider::TrainingVisionProvider(TrainingVisionProvider&& other) noexcept
    : state_(std::move(other.state_)) {}

TrainingVisionProvider& TrainingVisionProvider::operator=(TrainingVisionProvider&& other) noexcept {
    if (this != &other) {
        close();
        state_ = std::move(other.state_);
    }
    return *this;
}

MountHandle TrainingVisionProvider::addMount(const Vehicle& vehicle, const MountSpec& spec) {
    if (!state_) throw Error("training_vision: provider is moved-from");
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->closed || !state_->sensors) {
        throw Error("training_vision: cannot add mount to closed provider");
    }
    if (!vehicle.valid()) {
        throw Error("training_vision: cannot mount camera on invalid vehicle");
    }
    if (spec.camera.width == 0 || spec.camera.height == 0) {
        throw Error("training_vision: camera width and height must be positive");
    }
    if (spec.cadenceStride == 0) {
        throw Error("training_vision: cadenceStride must be at least 1");
    }
    if (spec.permission == ViewPermission::ActorPermitted && spec.camera.segmentation) {
        throw Error("training_vision: ActorPermitted mount cannot request segmentation truth");
    }
    if (spec.permission == ViewPermission::RefereeDiagnostic && spec.camera.segmentation &&
        !state_->options.vision.segmentation) {
        throw Error("training_vision: segmentation requires ProviderOptions::vision.segmentation = true");
    }

    MountSpec normalized = spec;
    if (normalized.vehicleId == 0) normalized.vehicleId = static_cast<std::uint64_t>(vehicle.id());
    if (normalized.permission == ViewPermission::ActorPermitted) {
        normalized.camera.segmentation = false;
    }

    const unsigned camIndex = state_->sensors->addCamera(vehicle, normalized.camera);
    detail::MountRecord rec{};
    rec.active = true;
    rec.cameraIndex = camIndex;
    rec.spec = std::move(normalized);

    const std::size_t slot = state_->mounts.size();
    const std::uint64_t gen = state_->generation;
    const ViewPermission perm = rec.spec.permission;
    const std::uint64_t svcId = rec.spec.serviceId;
    const std::uint64_t vehId = rec.spec.vehicleId;
    state_->mounts.push_back(std::move(rec));

    return MountHandle(state_, gen, slot, perm, svcId, vehId);
}

bool TrainingVisionProvider::removeMount(const MountHandle& handle) {
    if (!state_ || handle.state_.get() != state_.get()) return false;
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (validateHandleLocked(*state_, handle.generation_, handle.slot_) != CaptureStatus::Ok) {
        return false;
    }
    detail::MountRecord& rec = state_->mounts[handle.slot_];
    if (state_->sensors) state_->sensors->removeCamera(rec.cameraIndex);
    rec.active = false;
    rec.hasValidFrame = false;
    rec.permitted = PermittedImageSnapshot{};
    rec.diagnostic = DiagnosticImageSnapshot{};
    return true;
}

CaptureStatus TrainingVisionProvider::capture(std::uint64_t decisionTick, bool dropThisFrame) {
    if (!state_) return CaptureStatus::Closed;
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->closed || !state_->sensors || !state_->world) return CaptureStatus::Closed;

    const double simTimeS = state_->world->time();

    if (dropThisFrame) {
        for (auto& rec : state_->mounts) {
            if (!rec.active) continue;
            if (rec.spec.dropPolicy == DropPolicy::StrictObservationCadence) {
                rec.cadenceDropped = true;
                rec.hasValidFrame = false;
                rec.permitted.rgb.clear();
                rec.permitted.depthM.clear();
                rec.permitted.meta.serviceId = rec.spec.serviceId;
                rec.permitted.meta.vehicleId = rec.spec.vehicleId;
                rec.permitted.meta.mountName = rec.spec.mountName;
                rec.permitted.meta.generation = state_->generation;
                rec.permitted.meta.tick = decisionTick;
                rec.permitted.meta.simTimeS = simTimeS;
                rec.permitted.meta.permission = rec.spec.permission;
                rec.permitted.meta.dropPolicy = rec.spec.dropPolicy;
                rec.permitted.meta.diagnosticOnly = (rec.spec.permission == ViewPermission::RefereeDiagnostic);
                rec.permitted.meta.valid = false;
                rec.permitted.meta.frameDropped = true;
                if (rec.spec.permission == ViewPermission::RefereeDiagnostic) {
                    rec.diagnostic.rgb.clear();
                    rec.diagnostic.depthM.clear();
                    rec.diagnostic.segmentationIds.clear();
                    rec.diagnostic.meta = rec.permitted.meta;
                }
            } else {
                // PresentationOnly drop: preserve last owned observation snapshot if present,
                // marking frameDropped so callers can account for skipped presentation work.
                rec.cadenceDropped = false;
                rec.permitted.meta.frameDropped = true;
                if (rec.spec.permission == ViewPermission::RefereeDiagnostic) {
                    rec.diagnostic.meta.frameDropped = true;
                }
            }
        }
        return CaptureStatus::CadenceFrameDropped;
    }

    bool anyDue = false;
    for (const auto& rec : state_->mounts) {
        if (rec.active && (decisionTick % rec.spec.cadenceStride == 0)) {
            anyDue = true;
            break;
        }
    }
    if (!anyDue) return CaptureStatus::Ok;

    // Read-only render: Sensors::render() never advances World.
    state_->sensors->render();
    const double latencyMs = state_->sensors->lastRenderMs();
    const vision::Sensors::Timing timing = state_->sensors->timing();
    ++state_->captures;

    for (auto& rec : state_->mounts) {
        if (!rec.active) continue;
        if (decisionTick % rec.spec.cadenceStride != 0) continue;

        const vision::Image rgb = state_->sensors->image(rec.cameraIndex);
        if (!rgb.rgb || rgb.width == 0 || rgb.height == 0) {
            rec.hasValidFrame = false;
            continue;
        }

        ImageFrameMeta meta{};
        meta.serviceId = rec.spec.serviceId;
        meta.vehicleId = rec.spec.vehicleId;
        meta.mountName = rec.spec.mountName;
        meta.generation = state_->generation;
        meta.tick = decisionTick;
        meta.simTimeS = simTimeS;
        meta.width = rgb.width;
        meta.height = rgb.height;
        meta.format = ImageFormat::Rgb8;
        meta.permission = rec.spec.permission;
        meta.dropPolicy = rec.spec.dropPolicy;
        meta.renderLatencyMs = latencyMs;
        meta.valid = true;
        meta.diagnosticOnly = (rec.spec.permission == ViewPermission::RefereeDiagnostic);
        meta.frameDropped = false;

        rec.cadenceDropped = false;
        rec.hasValidFrame = true;
        rec.permitted.meta = meta;
        copyBuffer(rgb.rgb, rgb.size(), rec.permitted.rgb);

        if (rec.spec.camera.depth) {
            const vision::DepthImage depth = state_->sensors->depth(rec.cameraIndex);
            copyBuffer(depth.metres, depth.size(), rec.permitted.depthM);
        } else {
            rec.permitted.depthM.clear();
        }

        if (rec.spec.permission == ViewPermission::RefereeDiagnostic) {
            rec.diagnostic.meta = meta;
            rec.diagnostic.meta.diagnosticOnly = true;
            rec.diagnostic.rgb = rec.permitted.rgb;
            rec.diagnostic.depthM = rec.permitted.depthM;
            rec.diagnostic.timing = timing;
            if (rec.spec.camera.segmentation) {
                const vision::SegmentationImage seg = state_->sensors->segmentation(rec.cameraIndex);
                copyBuffer(seg.ids, seg.size(), rec.diagnostic.segmentationIds);
                rec.diagnostic.meta.format = ImageFormat::SegmentationU16;
            } else {
                rec.diagnostic.segmentationIds.clear();
            }
        } else {
            // ActorPermitted mounts never materialize diagnostic or segmentation buffers.
            rec.diagnostic = DiagnosticImageSnapshot{};
        }
    }

    return CaptureStatus::Ok;
}

std::uint64_t TrainingVisionProvider::notifyReset(World& newWorld, const ProviderOptions& options) {
    if (!state_) throw Error("training_vision: provider is moved-from");
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->closed) throw Error("training_vision: cannot reset closed provider");

    state_->mounts.clear();
    state_->sensors.reset();
    state_->world = &newWorld;
    state_->options = options;
    state_->sensors = std::make_unique<vision::Sensors>(newWorld, options.vision);
    ++state_->generation;
    return state_->generation;
}

std::uint64_t TrainingVisionProvider::notifyReset(World& newWorld) {
    if (!state_) throw Error("training_vision: provider is moved-from");
    ProviderOptions opts;
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        opts = state_->options;
    }
    return notifyReset(newWorld, opts);
}

std::uint64_t TrainingVisionProvider::notifyReset() {
    if (!state_) throw Error("training_vision: provider is moved-from");
    World* currentWorld = nullptr;
    ProviderOptions opts;
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (state_->closed || !state_->world) {
            throw Error("training_vision: cannot reset closed provider");
        }
        currentWorld = state_->world;
        opts = state_->options;
    }
    return notifyReset(*currentWorld, opts);
}

void TrainingVisionProvider::close() noexcept {
    if (!state_) return;
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->closed = true;
    state_->mounts.clear();
    state_->sensors.reset();
    state_->world = nullptr;
}

std::uint64_t TrainingVisionProvider::generation() const noexcept {
    if (!state_) return 0;
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->generation;
}

bool TrainingVisionProvider::closed() const noexcept {
    if (!state_) return true;
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->closed;
}

std::size_t TrainingVisionProvider::activeMountCount() const noexcept {
    if (!state_) return 0;
    std::lock_guard<std::mutex> lock(state_->mutex);
    std::size_t count = 0;
    for (const auto& rec : state_->mounts) {
        if (rec.active) ++count;
    }
    return count;
}

std::uint64_t TrainingVisionProvider::captureCount() const noexcept {
    if (!state_) return 0;
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->captures;
}

} // namespace fsim::training_vision
