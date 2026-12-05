#pragma once

// A-GRA Peer Protocol V1 typed messages over modeled RF DMS (header-only additive SDK extension).
//
// All messages are fixed-layout, trivially copyable binary structs carrying a 4-byte magic
// ("PEER") and schema version (1), sent over modeled RF DMS nets (topics 1100..1103) using
// SystemID and local/network track identities alone — never referee entity IDs.

#include "fsim/Comm.h"

#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>
#include <vector>

namespace fsim::comm {

inline constexpr std::uint32_t kPeerMessageMagicV1 = 0x50454552u; // "PEER"
inline constexpr std::uint16_t kPeerMessageVersionV1 = 1u;

namespace topic {
/// Structured A-GRA Peer V1 DMS topics (>= kFreeForm so Agents can send them directly over RF DMS).
inline constexpr Topic kPeerStateShareV1 = 1100;
inline constexpr Topic kPeerTargetAssignV1 = 1101;
inline constexpr Topic kPeerSensorCueV1 = 1102;
inline constexpr Topic kPeerLeaderHandoverV1 = 1103;
} // namespace topic

/// Electromagnetic emission control posture shared with peers.
enum class PeerEmconStateV1 : std::uint8_t {
    Active = 0,       ///< Radar & datalinks radiating normally
    ReceiveOnly = 1,  ///< Passive sensors & receive-only posture (burst/cued TX only)
    Silent = 2,       ///< Strict RF silence (EMCON)
    Count
};

inline const char* peerEmconStateNameV1(PeerEmconStateV1 state) noexcept {
    switch (state) {
    case PeerEmconStateV1::Active: return "active";
    case PeerEmconStateV1::ReceiveOnly: return "receive_only";
    case PeerEmconStateV1::Silent: return "silent";
    case PeerEmconStateV1::Count: break;
    }
    return "active";
}

/// Current tactical intent shared across a flight/package.
enum class PeerTacticalIntentV1 : std::uint8_t {
    Idle = 0,
    Cap = 1,
    Commit = 2,
    Cranking = 3,
    Defending = 4,
    Recommit = 5,
    Rtb = 6,
    Refueling = 7,
    Supporting = 8,
    Escort = 9,
    Airdrop = 10,
    Count
};

inline const char* peerTacticalIntentNameV1(PeerTacticalIntentV1 intent) noexcept {
    switch (intent) {
    case PeerTacticalIntentV1::Idle: return "idle";
    case PeerTacticalIntentV1::Cap: return "cap";
    case PeerTacticalIntentV1::Commit: return "commit";
    case PeerTacticalIntentV1::Cranking: return "cranking";
    case PeerTacticalIntentV1::Defending: return "defending";
    case PeerTacticalIntentV1::Recommit: return "recommit";
    case PeerTacticalIntentV1::Rtb: return "rtb";
    case PeerTacticalIntentV1::Refueling: return "refueling";
    case PeerTacticalIntentV1::Supporting: return "supporting";
    case PeerTacticalIntentV1::Escort: return "escort";
    case PeerTacticalIntentV1::Airdrop: return "airdrop";
    case PeerTacticalIntentV1::Count: break;
    }
    return "idle";
}

/// Shooter-to-track assignment / deconfliction message action.
enum class PeerAssignActionV1 : std::uint8_t {
    Propose = 0,
    Assign = 1,
    Ack = 2,
    Nack = 3,
    Cancel = 4,
    Complete = 5,
    Count
};

inline const char* peerAssignActionNameV1(PeerAssignActionV1 action) noexcept {
    switch (action) {
    case PeerAssignActionV1::Propose: return "propose";
    case PeerAssignActionV1::Assign: return "assign";
    case PeerAssignActionV1::Ack: return "ack";
    case PeerAssignActionV1::Nack: return "nack";
    case PeerAssignActionV1::Cancel: return "cancel";
    case PeerAssignActionV1::Complete: return "complete";
    case PeerAssignActionV1::Count: break;
    }
    return "propose";
}

/// Reason a peer refuses (NACKs) a target assignment.
enum class PeerAssignNackReasonV1 : std::uint8_t {
    None = 0,
    Winchester = 1,
    BingoFuel = 2,
    OutOfEnvelope = 3,
    Defending = 4,
    AlreadyTasked = 5,
    TrackNotHeld = 6,
    Count
};

inline const char* peerAssignNackReasonNameV1(PeerAssignNackReasonV1 reason) noexcept {
    switch (reason) {
    case PeerAssignNackReasonV1::None: return "none";
    case PeerAssignNackReasonV1::Winchester: return "winchester";
    case PeerAssignNackReasonV1::BingoFuel: return "bingo_fuel";
    case PeerAssignNackReasonV1::OutOfEnvelope: return "out_of_envelope";
    case PeerAssignNackReasonV1::Defending: return "defending";
    case PeerAssignNackReasonV1::AlreadyTasked: return "already_tasked";
    case PeerAssignNackReasonV1::TrackNotHeld: return "track_not_held";
    case PeerAssignNackReasonV1::Count: break;
    }
    return "none";
}

/// Source sensor modality of a peer sensor cue.
enum class PeerCueKindV1 : std::uint8_t {
    RadarTrack = 0,
    EsmBearing = 1,
    ComintDf = 2,
    OpticalTrack = 3,
    ThreatWarning = 4,
    Count
};

inline const char* peerCueKindNameV1(PeerCueKindV1 kind) noexcept {
    switch (kind) {
    case PeerCueKindV1::RadarTrack: return "radar_track";
    case PeerCueKindV1::EsmBearing: return "esm_bearing";
    case PeerCueKindV1::ComintDf: return "comint_df";
    case PeerCueKindV1::OpticalTrack: return "optical_track";
    case PeerCueKindV1::ThreatWarning: return "threat_warning";
    case PeerCueKindV1::Count: break;
    }
    return "radar_track";
}

/// Reason a package-leader handover occurred.
enum class PeerHandoverReasonV1 : std::uint8_t {
    Planned = 0,
    LeaderDestroyed = 1,
    LostLinkTimeout = 2,
    BingoFuel = 3,
    SystemFault = 4,
    Count
};

inline const char* peerHandoverReasonNameV1(PeerHandoverReasonV1 reason) noexcept {
    switch (reason) {
    case PeerHandoverReasonV1::Planned: return "planned";
    case PeerHandoverReasonV1::LeaderDestroyed: return "leader_destroyed";
    case PeerHandoverReasonV1::LostLinkTimeout: return "lost_link_timeout";
    case PeerHandoverReasonV1::BingoFuel: return "bingo_fuel";
    case PeerHandoverReasonV1::SystemFault: return "system_fault";
    case PeerHandoverReasonV1::Count: break;
    }
    return "planned";
}

/// PeerStateShareV1 (topic::kPeerStateShareV1): own fuel, playtime, remaining AAM/AG stores,
/// radar/EMCON posture, and tactical intent.
struct PeerStateShareV1 {
    std::uint32_t magic = kPeerMessageMagicV1;
    std::uint16_t version = kPeerMessageVersionV1;
    std::uint8_t emconState = static_cast<std::uint8_t>(PeerEmconStateV1::Active);
    std::uint8_t tacticalIntent = static_cast<std::uint8_t>(PeerTacticalIntentV1::Idle);
    std::uint8_t radarActive = 0;
    std::uint8_t jammerActive = 0;
    std::uint16_t aamRemaining = 0;
    std::uint16_t agRemaining = 0;
    std::uint16_t reserved = 0;
    double fuelKg = std::numeric_limits<double>::quiet_NaN();
    double playtimeS = std::numeric_limits<double>::quiet_NaN();
    double timeS = 0.0;
    std::uint64_t sequence = 0;
};
static_assert(std::is_trivially_copyable_v<PeerStateShareV1>, "PeerStateShareV1 must be trivially copyable");

/// PeerTargetAssignV1 (topic::kPeerTargetAssignV1): shooter-to-track assignment and deconfliction ack/nack.
struct PeerTargetAssignV1 {
    std::uint32_t magic = kPeerMessageMagicV1;
    std::uint16_t version = kPeerMessageVersionV1;
    std::uint8_t action = static_cast<std::uint8_t>(PeerAssignActionV1::Assign);
    std::uint8_t nackReason = static_cast<std::uint8_t>(PeerAssignNackReasonV1::None);
    std::uint16_t priority = 0;
    std::uint16_t reserved = 0;
    SystemId shooterSystem = kNoSystem;
    SystemId trackSourceSystem = kNoSystem;
    std::uint32_t trackPayload = 0;
    std::uint64_t assignmentId = 0;
    std::uint64_t trackId = 0;
    double timeS = 0.0;
};
static_assert(std::is_trivially_copyable_v<PeerTargetAssignV1>, "PeerTargetAssignV1 must be trivially copyable");

/// PeerSensorCueV1 (topic::kPeerSensorCueV1): silent-flight wingman or AWACS cue bearing & optional range estimate.
struct PeerSensorCueV1 {
    std::uint32_t magic = kPeerMessageMagicV1;
    std::uint16_t version = kPeerMessageVersionV1;
    std::uint8_t cueKind = static_cast<std::uint8_t>(PeerCueKindV1::RadarTrack);
    std::uint8_t hasRange = 0;
    std::uint32_t reserved = 0;
    SystemId sourceSystem = kNoSystem;
    std::uint64_t cueId = 0;
    std::uint64_t targetTrackId = 0;
    double bearingRad = 0.0;    ///< Azimuth from true north (rad, clockwise)
    double elevationRad = 0.0;  ///< Elevation angle from cue origin (rad)
    double rangeEstM = std::numeric_limits<double>::quiet_NaN(); ///< NaN for bearing-only passive cues
    double originLatRad = std::numeric_limits<double>::quiet_NaN();
    double originLonRad = std::numeric_limits<double>::quiet_NaN();
    double originAltM = std::numeric_limits<double>::quiet_NaN();
    double frequencyHz = std::numeric_limits<double>::quiet_NaN();
    double timeS = 0.0;
};
static_assert(std::is_trivially_copyable_v<PeerSensorCueV1>, "PeerSensorCueV1 must be trivially copyable");

/// PeerLeaderHandoverV1 (topic::kPeerLeaderHandoverV1): deterministic package-leader succession / handover.
struct PeerLeaderHandoverV1 {
    std::uint32_t magic = kPeerMessageMagicV1;
    std::uint16_t version = kPeerMessageVersionV1;
    std::uint8_t reason = static_cast<std::uint8_t>(PeerHandoverReasonV1::Planned);
    std::uint8_t accepted = 1;
    std::uint32_t packageId = 0;
    std::uint32_t handoverEpoch = 1;
    SystemId previousLeader = kNoSystem;
    SystemId newLeader = kNoSystem;
    double timeS = 0.0;
};
static_assert(std::is_trivially_copyable_v<PeerLeaderHandoverV1>, "PeerLeaderHandoverV1 must be trivially copyable");

/// Encode a Peer*V1 struct into a DMS message targeting `destinations` (empty = publish).
template <typename T>
inline DmsMessage makePeerDmsMessageV1(Topic topicId, const T& payload, const std::vector<SystemId>& destinations = {}) {
    static_assert(std::is_trivially_copyable_v<T>, "Peer message payload must be trivially copyable");
    T stamped = payload;
    stamped.magic = kPeerMessageMagicV1;
    stamped.version = kPeerMessageVersionV1;
    DmsMessage msg;
    msg.topic = topicId;
    msg.bytes = encode(stamped);
    msg.destinations = destinations;
    return msg;
}

/// Strictly decode and validate magic/version of a Peer*V1 wire struct.
template <typename T>
inline bool decodePeerMessageV1(const std::vector<std::uint8_t>& bytes, T& out) noexcept {
    static_assert(std::is_trivially_copyable_v<T>, "Peer message payload must be trivially copyable");
    T tmp{};
    if (!decode(bytes, tmp)) return false;
    if (tmp.magic != kPeerMessageMagicV1 || tmp.version != kPeerMessageVersionV1) return false;
    out = tmp;
    return true;
}

/// Received peer message envelope with modeled DMS provenance (no referee entity truth).
template <typename T>
struct ReceivedPeerMessageV1 {
    SystemId source = kNoSystem;
    NetId net = 0;
    double timeSent = 0.0;
    double timeDelivered = 0.0;
    T payload{};
};

} // namespace fsim::comm
