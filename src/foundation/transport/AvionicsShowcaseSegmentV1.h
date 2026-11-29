#pragma once

#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "foundation/platform/SharedMemory.h"

#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace fsim::ipc {

struct AvionicsShowcaseFrameV1 {
    double simTime = 0.0;
    std::vector<AvionicsOpticalContactWireV1> opticalContacts;
    std::vector<AvionicsRadarContextWireV1> radarContexts;
    std::vector<AvionicsSmsCgWireV1> smsCg;
    std::vector<AvionicsSwathDetailWireV1> swathDetails;
    std::vector<AvionicsRcsPolarWireV1> rcsPolars;
    std::vector<AvionicsComponentStateWireV1> components;
    std::vector<AvionicsTerminalKillWireV1> terminalKills;
    std::vector<AvionicsRangeDopplerWireV1> rdMaps;

    bool empty() const noexcept {
        return opticalContacts.empty() && radarContexts.empty() && smsCg.empty() &&
               swathDetails.empty() && rcsPolars.empty() && components.empty() &&
               terminalKills.empty() && rdMaps.empty();
    }
};

/// Wait-free triple-buffered seqlock shared-memory segment for VIS-M15 avionics showcase,
/// Fog-of-War, X-Ray, RCS polar, and terminal kill-cam telemetry (`fsim.m15.v1.<world>`).
class AvionicsShowcaseSegmentV1 {
public:
    ~AvionicsShowcaseSegmentV1();
    bool create(const std::string& world, std::uint64_t pid, std::uint32_t incarnation);
    bool open(const std::string& world, std::uint64_t pid, std::uint32_t incarnation);
    void close() noexcept;
    bool publish(std::uint64_t sequence, const AvionicsShowcaseFrameV1& frame) noexcept;
    bool read(std::uint64_t sequence, AvionicsShowcaseFrameV1& out) const;

private:
    AvionicsShowcaseSlotV1* slot(std::uint64_t sequence) const noexcept;
    platform::SharedMemory memory_;
    AvionicsShowcaseHeaderV1* header_ = nullptr;
    std::uint64_t pid_ = 0;
    std::uint32_t incarnation_ = 0;
    std::uint32_t optCap_ = 0;
    std::uint32_t rctxCap_ = 0;
    std::uint32_t smsCap_ = 0;
    std::uint32_t swathCap_ = 0;
    std::uint32_t rcsCap_ = 0;
    std::uint32_t compCap_ = 0;
    std::uint32_t killCap_ = 0;
    std::uint32_t rdCap_ = 0;
    bool owner_ = false;
};

/// Companion `.m15` sidecar recorder for deterministic replay parity (leaves fsrec v8 untouched).
class AvionicsShowcaseRecorderV1 {
public:
    AvionicsShowcaseRecorderV1() = default;
    ~AvionicsShowcaseRecorderV1();
    AvionicsShowcaseRecorderV1(const AvionicsShowcaseRecorderV1&) = delete;
    AvionicsShowcaseRecorderV1& operator=(const AvionicsShowcaseRecorderV1&) = delete;

    bool open(const std::filesystem::path& path);
    bool isOpen() const noexcept { return file_ != nullptr; }
    bool write(const AvionicsShowcaseFrameV1& frame);
    void close();

private:
    std::FILE* file_ = nullptr;
};

/// Companion `.m15` sidecar reader for deterministic replay seeking and debrief timeline indexing.
class AvionicsShowcaseReplayV1 {
public:
    bool load(const std::filesystem::path& path, std::string* error = nullptr);
    void clear() noexcept { frames_.clear(); }
    bool empty() const noexcept { return frames_.empty(); }
    std::size_t frameCount() const noexcept { return frames_.size(); }
    const std::vector<AvionicsShowcaseFrameV1>& frames() const noexcept { return frames_; }
    bool atTime(double simTimeS, AvionicsShowcaseFrameV1& out) const;

private:
    std::vector<AvionicsShowcaseFrameV1> frames_;
};

} // namespace fsim::ipc
