#pragma once

#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/platform/SharedMemory.h"

#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace fsim::ipc {

struct TacticalOverlayFrameV1 {
    double simTime = 0.0;
    std::vector<TacticalRadarVolumeWireV1> radars;
    std::vector<TacticalJammerLobeWireV1> jammers;
    std::vector<TacticalEsmRayWireV1> esmRays;
    std::vector<TacticalLinkPulseWireV1> links;
    std::vector<TacticalWeaponCueWireV1> weapons;
    std::vector<TacticalSwathWireV1> swaths;
    std::vector<TacticalPropulsionExtWireV1> propulsion;
    std::vector<TacticalRadarTrackWireV1> radarTracks; ///< Additive own-radar tracks & electronic false targets
    std::vector<TacticalDircmBeamWireV1> dircmBeams;   ///< Additive optical MWIR/LWIR DIRCM laser beams
    std::vector<TacticalRefuelWireV1> refuels;         ///< Additive aerial refueling booms & centerline drogues

    bool empty() const noexcept {
        return radars.empty() && jammers.empty() && esmRays.empty() && links.empty() &&
               weapons.empty() && swaths.empty() && propulsion.empty() && radarTracks.empty() &&
               dircmBeams.empty() && refuels.empty();
    }
};

/// Optional wait-free triple-buffered Tactical & EMSO overlay sidecar segment (VIS-M14).
/// Preserves WorldLayout v9, VehicleState, DebrisLayoutV1, and CombatVfxLayoutV1 byte-for-byte.
class TacticalOverlaySegmentV1 {
public:
    ~TacticalOverlaySegmentV1();
    bool create(const std::string& world, std::uint64_t pid, std::uint32_t incarnation);
    bool open(const std::string& world, std::uint64_t pid, std::uint32_t incarnation);
    void close() noexcept;
    bool publish(std::uint64_t sequence, const TacticalOverlayFrameV1& frame) noexcept;
    bool read(std::uint64_t sequence, TacticalOverlayFrameV1& out) const;

private:
    TacticalOverlaySlotV1* slot(std::uint64_t sequence) const noexcept;
    platform::SharedMemory memory_;
    TacticalOverlayHeaderV1* header_ = nullptr;
    std::uint64_t pid_ = 0;
    std::uint32_t incarnation_ = 0;
    std::uint32_t radarCap_ = 0;
    std::uint32_t jammerCap_ = 0;
    std::uint32_t esmCap_ = 0;
    std::uint32_t linkCap_ = 0;
    std::uint32_t weaponCap_ = 0;
    std::uint32_t swathCap_ = 0;
    std::uint32_t propCap_ = 0;
    std::uint32_t dircmCap_ = 0;
    std::uint32_t radarTrackCap_ = 0;
    std::uint32_t refuelCap_ = 0;
    bool owner_ = false;
};

/// Companion .tact sidecar recorder for deterministic tactical/EMSO overlay replay (leaves fsrec v8 untouched).
class TacticalOverlayRecorderV1 {
public:
    TacticalOverlayRecorderV1() = default;
    ~TacticalOverlayRecorderV1();
    TacticalOverlayRecorderV1(const TacticalOverlayRecorderV1&) = delete;
    TacticalOverlayRecorderV1& operator=(const TacticalOverlayRecorderV1&) = delete;

    bool open(const std::filesystem::path& path);
    bool isOpen() const noexcept { return file_ != nullptr; }
    bool write(const TacticalOverlayFrameV1& frame);
    void close();

private:
    std::FILE* file_ = nullptr;
};

/// Time-synchronize aerial refueling boom/drogue rig poses between two bracketing snapshots
/// without blending across discrete state transitions (Ready <-> Contact <-> Breakaway).
void interpolateTacticalRefuelsV1(const std::vector<TacticalRefuelWireV1>& r0List,
                                  const std::vector<TacticalRefuelWireV1>& r1List,
                                  double alpha,
                                  std::vector<TacticalRefuelWireV1>& out);

/// Time-synchronize radar/seeker beam angles and lock-ray endpoints to renderTime for continuous
/// mechanical/raster sweeps and smooth STT/seeker tracking, while snapping cleanly across AESA
/// electronic track-update jumps, multi-bar frame wraps, and discrete mode changes (zero fake sweep).
void interpolateTacticalRadarsV1(const std::vector<TacticalRadarVolumeWireV1>& r0List,
                                 const std::vector<TacticalRadarVolumeWireV1>& r1List,
                                 double alpha,
                                 double dtS,
                                 std::vector<TacticalRadarVolumeWireV1>& out);

/// Companion .tact sidecar reader for deterministic replay seeking.
class TacticalOverlayReplayV1 {
public:
    bool load(const std::filesystem::path& path, std::string* error = nullptr);
    void clear() noexcept { frames_.clear(); }
    bool empty() const noexcept { return frames_.empty(); }
    std::size_t frameCount() const noexcept { return frames_.size(); }
    const std::vector<TacticalOverlayFrameV1>& frames() const noexcept { return frames_; }
    bool atTime(double simTimeS, TacticalOverlayFrameV1& out, bool interpolate = false) const;

private:
    std::vector<TacticalOverlayFrameV1> frames_;
};

} // namespace fsim::ipc
