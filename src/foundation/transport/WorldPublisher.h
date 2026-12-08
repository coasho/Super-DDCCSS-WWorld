#pragma once

#include "foundation/core/Span.h"
#include "contracts/world_stream/WorldLayout.h"
#include "foundation/platform/SharedMemory.h"
#include "foundation/transport/WeaponControlsSegment.h"
#include "foundation/transport/FusionSegment.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/CombatVfxSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"

#include <cstdint>
#include <string>

namespace fsim::ipc {

/// Writer side of the world segment (design 9.7): created by every World,
/// wait-free, rate limited by wall clock. Never blocks, allocates, or notices
/// readers. If the mapping cannot be created the publisher is inert and every
/// call is a no-op, so a training application never fails because of it.
class WorldPublisher {
public:
    struct Options {
        std::string name = "default";
        std::uint32_t capacity = 256;
        double dt = 1.0 / 120.0;
        int frameSkip = 1;
        double publishIntervalSeconds = 1.0 / 60.0; ///< minimum wall time between snapshot copies
    };

    explicit WorldPublisher(const Options& options);
    ~WorldPublisher();
    WorldPublisher(const WorldPublisher&) = delete;
    WorldPublisher& operator=(const WorldPublisher&) = delete;

    bool active() const noexcept { return header_ != nullptr; }
    const std::string& name() const noexcept { return options_.name; }
    std::uint32_t capacity() const noexcept { return options_.capacity; }
    std::uint64_t publisherPid() const noexcept { return header_ ? header_->publisherPid : 0; }
    std::uint32_t incarnation() const noexcept { return header_ ? header_->incarnation.load(std::memory_order_acquire) : 0; }
    std::uint64_t publishSequence() const noexcept { return header_ ? header_->publishSequence.load(std::memory_order_acquire) : 0; }

    /// Vehicle table: create/reset (`alive` = 1) or remove (`alive` = 0).
    void setVehicle(std::uint32_t index, const VehicleRecord& record) noexcept;
    void setControlLevel(std::uint32_t index, std::uint8_t level) noexcept;
    void clearVehicle(std::uint32_t index) noexcept;

    void setEnvironment(const sim::EnvironmentState& environment) noexcept;
    /// A vehicle slot's Mission Systems record (its seq ignored): written whole, its revision bumped.
    void setMission(std::uint32_t index, const MissionRecord& record) noexcept;
    void setFusion(std::uint32_t index,const FusionRecordV1& record);
    /// Additive VIS-M11 debris & per-vehicle destruction state published alongside the next snapshot.
    void setDebris(const DebrisFrameV1& frame);
    /// Additive VIS-M13 combat VFX state (projectiles, decoys, events) published alongside the next snapshot.
    void setCombatVfx(const CombatVfxFrameV1& frame);
    /// Additive VIS-M14 tactical, EMSO & extended propulsion telemetry published alongside the next snapshot.
    void setTacticalOverlay(const TacticalOverlayFrameV1& frame);
    /// Additive VIS-M15 avionics MFD, EO/IR, RWR, SMS/CG, RCS polar, X-Ray & kill-cam snapshot.
    void setAvionicsShowcase(const AvionicsShowcaseFrameV1& frame);
    /// Ask the viewers to follow this vehicle (its id); each request is followed once, then the user's choice stands.
    void requestFocus(std::uint32_t vehicleId) noexcept;

    /// Copy the current samples into the next slot if the publish interval has
    /// elapsed (or `force`). `states`/`inputs` are indexed by vehicle slot and
    /// may be shorter than the capacity. Returns true when a copy was made.
    bool publish(double simTime, Span<const sim::VehicleState> states, Span<const sim::ControlInputs> inputs,
                 bool force = false, Span<const FlightStatus> status = {},
                 const std::vector<ms::WeaponControlSnapshotV1>& controls = {}) noexcept;
    /// Whether publish() would copy now: the publish interval has elapsed. What is worked out only to be published -
    /// each vehicle's flight status - is worked out when it is.
    bool due() const noexcept;
    /// An engagement's event as it happens (WorldLayout.h, EngagementRing): a live viewer draws it.
    void publishEvent(const EngagementEvent& event) noexcept;

    /// Counters shown by the viewer's monitor.
    void addSteps(std::uint64_t vehicleSteps, std::uint64_t worldSteps = 1) noexcept;
    /// Publish latest simulation-layer step compute timing (microseconds) for the viewer's stutter indicator.
    void recordStepTimingUs(std::uint32_t lastUs, std::uint32_t avgUs,
                            std::uint32_t peakUs, std::uint32_t budgetUs) noexcept;

private:
    VehicleRecord* row(std::uint32_t index) noexcept;
    StateSlotHeader* slot(std::uint32_t index) noexcept;
    VehicleSample* samples(std::uint32_t index) noexcept;

    Options options_;
    platform::SharedMemory memory_;
    WeaponControlsSegment finSegment_;
    FusionSegment fusionSegment_;
    DebrisSegmentV1 debrisSegment_;
    DebrisFrameV1 debrisFrame_;
    CombatVfxSegmentV1 combatVfxSegment_;
    CombatVfxFrameV1 combatVfxFrame_;
    TacticalOverlaySegmentV1 tacticalSegment_;
    TacticalOverlayFrameV1 tacticalFrame_;
    AvionicsShowcaseSegmentV1 avionicsSegment_;
    AvionicsShowcaseFrameV1 avionicsFrame_;
    std::vector<std::unique_ptr<FusionRecordV1>> fusionRows_;
    WorldHeader* header_ = nullptr;
    unsigned char* base_ = nullptr;
    std::uint32_t writeSlot_ = 0;
    std::int64_t lastPublishNs_ = 0;
};

} // namespace fsim::ipc
