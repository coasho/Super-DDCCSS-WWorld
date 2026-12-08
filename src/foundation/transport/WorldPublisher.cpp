#include "foundation/transport/WorldPublisher.h"

#include "foundation/core/Log.h"
#include "foundation/transport/WorldRegistry.h"
#include "foundation/platform/Clock.h"

#include <algorithm>
#include <cstring>
#include <new>

namespace fsim::ipc {

namespace {

void copyString(char* dst, std::size_t capacity, const char* src) noexcept {
    std::memset(dst, 0, capacity);
    if (src) std::memcpy(dst, src, std::min(std::strlen(src), capacity - 1));
}

} // namespace

WorldPublisher::WorldPublisher(const Options& options) : options_(options) {
    options_.capacity = std::max<std::uint32_t>(1, options_.capacity);
    const std::size_t size = Layout::totalSize(options_.capacity);
    const std::string mapped = std::string(kWorldPrefix) + options_.name;
    if (!memory_.create(mapped, size)) {
        LOG_WARN("ipc") << "could not create shared memory '" << mapped << "' (" << size << " bytes); world '" << options_.name
                        << "' will not be visible to viewers";
        return;
    }
    base_ = static_cast<unsigned char*>(memory_.data());
    auto* h = reinterpret_cast<WorldHeader*>(base_);
    if (!memory_.created() && h->magic == kMagic && h->alive.load(std::memory_order_acquire) != 0 &&
        platform::processAlive(h->publisherPid)) {
        LOG_WARN("ipc") << "world '" << options_.name << "' is already published by process " << h->publisherPid
                        << "; this world will not be visible to viewers";
        base_ = nullptr;
        memory_.close();
        return;
    }
    // Fresh or abandoned mapping: (re)initialise in place. Readers tolerate
    // this because every field they use is guarded by a sequence or the magic,
    // and a mirror attached to the world before sees the incarnation change.
    const std::uint32_t previous = memory_.created() ? 0u : h->incarnation.load(std::memory_order_acquire);
    std::uint32_t incarnation = static_cast<std::uint32_t>(static_cast<std::uint64_t>(platform::Clock::nanoseconds()) ^ (static_cast<std::uint64_t>(platform::currentProcessId()) << 20)) | 1u;
    if (incarnation == previous) incarnation += 2u;
    h->magic = 0;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    std::memset(base_, 0, size);
    new (h) WorldHeader();
    h->layoutVersion = kLayoutVersion;
    h->headerSize = sizeof(WorldHeader);
    h->capacity = options_.capacity;
    h->publisherPid = platform::currentProcessId();
    copyString(h->name, kNameLength, options_.name.c_str());
    h->dt = options_.dt;
    h->frameSkip = options_.frameSkip;
    const double initBudgetUs = options_.dt * std::max(1, options_.frameSkip) * 1e6;
    if (initBudgetUs > 0.0) {
        h->simStepBudgetUs.store(static_cast<std::uint32_t>(std::min(initBudgetUs, 60000000.0)),
                                 std::memory_order_relaxed);
    }
    h->tableOffset = Layout::tableOffset();
    h->slotOffset = Layout::slotOffset(options_.capacity);
    h->slotStride = Layout::slotStride(options_.capacity);
    h->totalSize = size;
    h->missionOffset = Layout::missionOffset(options_.capacity);
    h->missionStride = Layout::missionStride();
    h->engagementOffset = Layout::engagementOffset(options_.capacity);
    for (std::uint32_t i = 0; i < options_.capacity; ++i) new (base_ + h->tableOffset + sizeof(VehicleRecord) * i) VehicleRecord();
    for (std::uint32_t s = 0; s < kSlots; ++s) new (base_ + h->slotOffset + h->slotStride * s) StateSlotHeader();
    for (std::uint32_t i = 0; i < options_.capacity; ++i) new (base_ + h->missionOffset + h->missionStride * i) MissionRecord();
    new (base_ + h->engagementOffset) EngagementRing();
    h->alive.store(1, std::memory_order_release);
    h->incarnation.store(incarnation, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    h->magic = kMagic;
    finSegment_.create(options_.name,options_.capacity,h->publisherPid,h->incarnation.load(std::memory_order_acquire));
    fusionSegment_.create(options_.name,options_.capacity,h->publisherPid,incarnation);
    debrisSegment_.create(options_.name,kMaxDebrisV1,options_.capacity,h->publisherPid,incarnation);
    combatVfxSegment_.create(options_.name,kMaxProjectilesV1,kMaxDecoysV1,kMaxCombatVfxEventsV1,h->publisherPid,incarnation);
    tacticalSegment_.create(options_.name,h->publisherPid,incarnation);
    avionicsSegment_.create(options_.name,h->publisherPid,incarnation);
    fusionRows_.resize(options_.capacity);
    header_ = h;
    writeSlot_ = 1;
    WorldRegistry::add(options_.name);
    LOG_INFO("ipc") << "publishing world '" << options_.name << "' (" << options_.capacity << " vehicle slots, " << size / 1024
                    << " KiB) for viewers";
}

WorldPublisher::~WorldPublisher() {
    if (!header_) return;
    header_->alive.store(0, std::memory_order_release);
    WorldRegistry::remove(options_.name);
}

VehicleRecord* WorldPublisher::row(std::uint32_t index) noexcept {
    return reinterpret_cast<VehicleRecord*>(base_ + header_->tableOffset + sizeof(VehicleRecord) * index);
}

StateSlotHeader* WorldPublisher::slot(std::uint32_t index) noexcept {
    return reinterpret_cast<StateSlotHeader*>(base_ + header_->slotOffset + header_->slotStride * index);
}

void WorldPublisher::publishEvent(const EngagementEvent& event) noexcept {
    if (!header_ || header_->engagementOffset == 0) return;
    auto* ring = reinterpret_cast<EngagementRing*>(base_ + header_->engagementOffset);
    const std::uint64_t n = ring->written.load(std::memory_order_relaxed);
    ring->events[n % kEngagementRing] = event;
    ring->written.store(n + 1, std::memory_order_release);
}

VehicleSample* WorldPublisher::samples(std::uint32_t index) noexcept {
    return reinterpret_cast<VehicleSample*>(base_ + header_->slotOffset + header_->slotStride * index + Layout::align(sizeof(StateSlotHeader)));
}

void WorldPublisher::setVehicle(std::uint32_t index, const VehicleRecord& record) noexcept {
    if (!header_ || index >= header_->capacity) return;
    VehicleRecord* r = row(index);
    r->seq.fetch_add(1, std::memory_order_acq_rel);
    r->id = record.id;
    r->generation = record.generation;
    r->alive = record.alive;
    r->controlLevel = record.controlLevel;
    std::memcpy(r->name, record.name, kNameLength);
    std::memcpy(r->type, record.type, kTypeLength);
    std::memcpy(r->model, record.model, kPathLength);
    r->initialLatitudeDeg = record.initialLatitudeDeg;
    r->initialLongitudeDeg = record.initialLongitudeDeg;
    r->initialAltitudeMslM = record.initialAltitudeMslM;
    r->initialHeadingDeg = record.initialHeadingDeg;
    r->seq.fetch_add(1, std::memory_order_acq_rel);
    header_->tableGeneration.fetch_add(1, std::memory_order_acq_rel);
}

void WorldPublisher::setControlLevel(std::uint32_t index, std::uint8_t level) noexcept {
    if (!header_ || index >= header_->capacity) return;
    VehicleRecord* r = row(index);
    if (r->controlLevel == level) return;
    r->seq.fetch_add(1, std::memory_order_acq_rel);
    r->controlLevel = level;
    r->seq.fetch_add(1, std::memory_order_acq_rel);
    header_->tableGeneration.fetch_add(1, std::memory_order_acq_rel);
}

void WorldPublisher::clearVehicle(std::uint32_t index) noexcept {
    if (!header_ || index >= header_->capacity) return;
    fusionRows_[index].reset();
    VehicleRecord* r = row(index);
    r->seq.fetch_add(1, std::memory_order_acq_rel);
    r->alive = 0;
    ++r->generation;
    r->seq.fetch_add(1, std::memory_order_acq_rel);
    header_->tableGeneration.fetch_add(1, std::memory_order_acq_rel);
}

void WorldPublisher::setEnvironment(const sim::EnvironmentState& environment) noexcept {
    if (!header_) return;
    header_->environmentSeq.fetch_add(1, std::memory_order_acq_rel);
    header_->environment = environment;
    header_->environmentSeq.fetch_add(1, std::memory_order_acq_rel);
}

void WorldPublisher::setMission(std::uint32_t index, const MissionRecord& record) noexcept {
    if (!header_ || index >= header_->capacity) return;
    auto* m = reinterpret_cast<MissionRecord*>(base_ + header_->missionOffset + header_->missionStride * index);
    m->seq.fetch_add(1, std::memory_order_acq_rel);
    const std::uint64_t revision = m->revision + 1;
    std::memcpy(reinterpret_cast<char*>(m) + sizeof(SeqLock), reinterpret_cast<const char*>(&record) + sizeof(SeqLock),
                sizeof(MissionRecord) - sizeof(SeqLock));
    zeroPadding(&m->rangeDoppler, kRangeDopplerPadding); // (HC-10: the caller's padding never reaches the segment)
    m->revision = revision;
    m->seq.fetch_add(1, std::memory_order_acq_rel);
}

void WorldPublisher::requestFocus(std::uint32_t vehicleId) noexcept {
    if (!header_) return;
    header_->focusVehicle.store(vehicleId, std::memory_order_relaxed);
    header_->focusSequence.fetch_add(1, std::memory_order_release); // (the vehicle visible before the count moves)
}

bool WorldPublisher::due() const noexcept {
    if (!header_) return false;
    if (options_.publishIntervalSeconds <= 0.0 || lastPublishNs_ == 0) return true;
    const std::int64_t intervalNs = static_cast<std::int64_t>(options_.publishIntervalSeconds * 1e9);
    const std::int64_t gateNs = intervalNs - intervalNs / 7;
    return (platform::Clock::nanoseconds() - lastPublishNs_) >= gateNs;
}

void WorldPublisher::setFusion(std::uint32_t index,const FusionRecordV1& record) {
    if(!header_||index>=fusionRows_.size())return;
    if(!fusionRows_[index])fusionRows_[index]=std::make_unique<FusionRecordV1>();
    *fusionRows_[index]=record;
}

void WorldPublisher::setDebris(const DebrisFrameV1& frame) {
    if (!header_) return;
    debrisFrame_ = frame;
}

void WorldPublisher::setCombatVfx(const CombatVfxFrameV1& frame) {
    if (!header_) return;
    combatVfxFrame_ = frame;
}

void WorldPublisher::setTacticalOverlay(const TacticalOverlayFrameV1& frame) {
    if (!header_) return;
    tacticalFrame_ = frame;
}

void WorldPublisher::setAvionicsShowcase(const AvionicsShowcaseFrameV1& frame) {
    if (!header_) return;
    avionicsFrame_ = frame;
}

bool WorldPublisher::publish(double simTime, Span<const sim::VehicleState> states, Span<const sim::ControlInputs> inputs,
                             bool force, Span<const FlightStatus> status,
                             const std::vector<ms::WeaponControlSnapshotV1>& controls) noexcept {
    if (!header_) return false;
    const std::int64_t now = platform::Clock::nanoseconds();
    const std::int64_t intervalNs = options_.publishIntervalSeconds > 0.0
        ? static_cast<std::int64_t>(options_.publishIntervalSeconds * 1e9)
        : 0;
    if (!force && intervalNs > 0 && lastPublishNs_ != 0 && (now - lastPublishNs_) < (intervalNs - intervalNs / 7))
        return false;
    if (!force && intervalNs > 0 && lastPublishNs_ != 0) {
        const std::int64_t nextAnchor = lastPublishNs_ + intervalNs;
        lastPublishNs_ = (now > nextAnchor + intervalNs / 2) ? now : nextAnchor;
    } else {
        lastPublishNs_ = now;
    }

    // Rotate through the slots, skipping the latest one (readers copy from it;
    // a reader still copying an older slot simply retries its seqlock).
    const std::uint32_t latest = header_->latestSlot.load(std::memory_order_acquire);
    std::uint32_t target = (writeSlot_ + 1) % kSlots;
    if (target == latest) target = (target + 1) % kSlots;

    StateSlotHeader* s = slot(target);
    VehicleSample* v = samples(target);
    const std::uint32_t n = static_cast<std::uint32_t>(std::min<std::size_t>(states.size(), header_->capacity));
    s->seq.fetch_add(1, std::memory_order_acq_rel);
    s->sequence = header_->publishSequence.load(std::memory_order_relaxed) + 1;
    finSegment_.publish(s->sequence,controls);
    fusionSegment_.publish(s->sequence,fusionRows_);
    debrisSegment_.publish(s->sequence,debrisFrame_);
    combatVfxSegment_.publish(s->sequence,combatVfxFrame_);
    tacticalSegment_.publish(s->sequence,tacticalFrame_);
    avionicsSegment_.publish(s->sequence,avionicsFrame_);
    s->simTime = simTime;
    s->wallNs = now;
    for (std::uint32_t i = 0; i < n; ++i) {
        v[i].state = states[i];
        zeroPadding(&v[i].state, kVehicleStatePadding); // (HC-10: the caller's padding never reaches the segment)
        if (i < inputs.size()) v[i].inputs = inputs[i];
        if (i < status.size()) std::memcpy(v[i].derived, status[i].derived, sizeof v[i].derived);
    }
    s->seq.fetch_add(1, std::memory_order_acq_rel);
    header_->publishSequence.store(s->sequence, std::memory_order_release);
    header_->lastPublishWallNs.store(now, std::memory_order_release);
    header_->latestSlot.store(target, std::memory_order_release);
    writeSlot_ = target;
    return true;
}

void WorldPublisher::addSteps(std::uint64_t vehicleSteps, std::uint64_t worldSteps) noexcept {
    if (!header_) return;
    header_->vehicleSteps.fetch_add(vehicleSteps, std::memory_order_relaxed);
    header_->worldSteps.fetch_add(worldSteps, std::memory_order_relaxed);
}

void WorldPublisher::recordStepTimingUs(std::uint32_t lastUs, std::uint32_t avgUs,
                                        std::uint32_t peakUs, std::uint32_t budgetUs) noexcept {
    if (!header_) return;
    header_->simStepLastUs.store(lastUs, std::memory_order_relaxed);
    header_->simStepAvgUs.store(avgUs, std::memory_order_relaxed);
    header_->simStepPeakUs.store(peakUs, std::memory_order_relaxed);
    header_->simStepBudgetUs.store(budgetUs, std::memory_order_relaxed);
}

} // namespace fsim::ipc
