#pragma once

// Aerial Refueling V1 value contracts (header-only additive SDK extension).
//
// Preserves all existing ABI layouts and exported DLL symbols. All state enums,
// contact-box envelope parameters, and status figures are strictly free of
// referee entity truth when surfaced through Agent::payloadReport() or OMS.

#include <cstdint>
#include <limits>

namespace fsim::ms {

/// Tanker aerial refueling transfer hardware method.
enum class RefuelMethodV1 : std::uint8_t {
    FlyingBoom = 0,     ///< Rigid telescoping flying boom (KC-135R, KC-46A primary)
    ProbeAndDrogue = 1, ///< Trailing flexible hose & drogue basket
    BoomAndDrogue = 2,  ///< Dual-capable tanker (KC-46A: flying boom + centerline drogue)
    Count
};

inline const char* refuelMethodNameV1(RefuelMethodV1 method) noexcept {
    switch (method) {
    case RefuelMethodV1::FlyingBoom: return "flying_boom";
    case RefuelMethodV1::ProbeAndDrogue: return "probe_and_drogue";
    case RefuelMethodV1::BoomAndDrogue: return "boom_and_drogue";
    case RefuelMethodV1::Count: break;
    }
    return "flying_boom";
}

/// Aerial refueling boom/drogue operational state machine.
enum class RefuelStateV1 : std::uint8_t {
    Stowed = 0,     ///< Boom/hose retracted and locked
    Deploying = 1,  ///< Extending boom/hose into trail position
    Ready = 2,      ///< Deployed and cleared for receiver astern contact
    Contact = 3,    ///< Coupled inside contact box; live mass-conserving transfer active
    Breakaway = 4,  ///< Emergency or envelope-violation disconnect cooldown
    Count
};

inline const char* refuelStateNameV1(RefuelStateV1 state) noexcept {
    switch (state) {
    case RefuelStateV1::Stowed: return "stowed";
    case RefuelStateV1::Deploying: return "deploying";
    case RefuelStateV1::Ready: return "ready";
    case RefuelStateV1::Contact: return "contact";
    case RefuelStateV1::Breakaway: return "breakaway";
    case RefuelStateV1::Count: break;
    }
    return "stowed";
}

/// Action selector carried in PayloadTask::rounds for TaskKind::Refuel.
enum class RefuelActionV1 : std::uint8_t {
    Deploy = 0,     ///< Transition Stowed -> Deploying -> Ready
    Stow = 1,       ///< Disconnect (if any) and retract to Stowed
    Breakaway = 2,  ///< Immediate disconnect into Breakaway cooldown
};

/// Reason code for a breakaway or non-contact evaluation.
enum class RefuelBreakawayReasonV1 : std::uint8_t {
    None = 0,
    Commanded = 1,
    OutOfEnvelope = 2,
    ExcessRelativeVelocity = 3,
    HeadingMismatch = 4,
    TankerReserveReached = 5,
    ReceiverFull = 6,
    PayloadStopped = 7,
};

inline const char* refuelBreakawayReasonNameV1(RefuelBreakawayReasonV1 reason) noexcept {
    switch (reason) {
    case RefuelBreakawayReasonV1::None: return "none";
    case RefuelBreakawayReasonV1::Commanded: return "commanded";
    case RefuelBreakawayReasonV1::OutOfEnvelope: return "out_of_envelope";
    case RefuelBreakawayReasonV1::ExcessRelativeVelocity: return "excess_relative_velocity";
    case RefuelBreakawayReasonV1::HeadingMismatch: return "heading_mismatch";
    case RefuelBreakawayReasonV1::TankerReserveReached: return "tanker_reserve_reached";
    case RefuelBreakawayReasonV1::ReceiverFull: return "receiver_full";
    case RefuelBreakawayReasonV1::PayloadStopped: return "payload_stopped";
    }
    return "none";
}

/// Physical 3-D tanker-tail refueling envelope parameters (tanker body axes: x forward, y right, z down).
struct RefuelEnvelopeV1 {
    RefuelMethodV1 method = RefuelMethodV1::FlyingBoom;
    double pivotBodyM[3] = {-18.5, 0.0, 1.6};      ///< Boom/hose attach point from tanker CG (m)
    double boomMinLengthM = 8.5;                   ///< Minimum telescoping boom length (m)
    double boomMaxLengthM = 14.3;                  ///< Maximum telescoping boom length (m)
    double boomAzLimitRad = 0.5235987755982988;    ///< +-30 deg azimuth envelope
    double boomElMinRad = -0.6981317007977318;     ///< -40 deg lowest boom elevation
    double boomElMaxRad = -0.3490658503988659;     ///< -20 deg highest boom elevation
    double drogueHoseLengthM = 15.2;               ///< Trailing centerline hose length (m)
    double drogueDropZBodyM = 3.2;                 ///< Nominal drogue vertical trail below pivot (+z down, m)
    double drogueBoxHalfM[3] = {2.5, 2.2, 2.0};    ///< Drogue basket capture box half-extents (m)
    double maxRelativeSpeedMs = 1.5;               ///< Maximum relative closure/drift speed for contact (m/s)
    double minHeadingCos = 0.9396926207859084;     ///< cos(20 deg) heading alignment bound
    double maxBoomRateKgS = 50.0;                  ///< Flying boom peak transfer rate (kg/s)
    double maxDrogueRateKgS = 0.0;                 ///< Centerline drogue peak transfer rate (kg/s; 0 if boom-only)
    double deployTimeS = 5.0;                      ///< Stowed -> Ready extension duration (s)
    double breakawayCooldownS = 4.0;               ///< Breakaway -> Ready safety cooldown (s)
    double reserveFuelKg = 12000.0;                ///< Minimum tanker fuel reserve floor (kg)
};

/// Geometric contact evaluation result in tanker body coordinates.
struct RefuelGeometryEvalV1 {
    bool inContactBox = false;
    bool velocityOk = false;
    bool headingOk = false;
    double boomLengthM = std::numeric_limits<double>::quiet_NaN();
    double boomAzRad = std::numeric_limits<double>::quiet_NaN();
    double boomElRad = std::numeric_limits<double>::quiet_NaN();
    double relativeSpeedMs = std::numeric_limits<double>::quiet_NaN();
    double headingCos = std::numeric_limits<double>::quiet_NaN();
};

/// Agent-safe aerial refueling status snapshot (strictly zero referee entity truth).
struct RefuelStatusV1 {
    RefuelStateV1 state = RefuelStateV1::Stowed;
    RefuelMethodV1 activeMethod = RefuelMethodV1::FlyingBoom;
    RefuelBreakawayReasonV1 lastBreakaway = RefuelBreakawayReasonV1::None;
    bool receiverInBox = false;
    double commandedRateKgS = 0.0;
    double actualTransferRateKgS = 0.0;
    double totalTransferredKg = 0.0;
    double boomLengthM = std::numeric_limits<double>::quiet_NaN();
    double boomAzRad = std::numeric_limits<double>::quiet_NaN();
    double boomElRad = std::numeric_limits<double>::quiet_NaN();
    double relativeSpeedMs = std::numeric_limits<double>::quiet_NaN();
    double reserveFuelKg = 0.0;
    double tankerFuelKg = std::numeric_limits<double>::quiet_NaN();
};

/// Agent-safe cockpit optical/visual aerial refueling perception sample (additive V1 contract).
/// Strictly zero referee vehicle IDs or internal tanker truth: reports only what a pilot or
/// forward optical/VisNav tracker can see inside visual range (< 140 m) and cockpit FOV, with
/// realistic stereo depth/angular measurement noise and neuromuscular/optical transport latency.
struct RefuelVisualCueV1 {
    bool visible = false;                    ///< Tanker refueling rig currently within optical range & cockpit FOV
    RefuelMethodV1 method = RefuelMethodV1::FlyingBoom;
    RefuelStateV1 rigState = RefuelStateV1::Stowed;
    double sampleTimeS = 0.0;                ///< Delayed observation timestamp (s)
    double tankerPivotRelBodyM[3] = {};      ///< Noisy optically observed tanker ventral pivot in receiver body frame (m)
    double targetRelBodyM[3] = {};           ///< Noisy optically observed drogue basket or boom nozzle in receiver body frame (m)
    double tankerHeadingRelRad = 0.0;        ///< Visually estimated tanker heading minus receiver heading (rad)
    double rangeM = 0.0;                     ///< Noisy optical range to basket/nozzle (m)
    int pdlUpDown = 0;                       ///< Tanker belly PDL elevation cue (-2 red UP .. 0 green .. +2 red DN)
    int pdlFwdAft = 0;                       ///< Tanker belly PDL extension cue (-2 red AFT .. 0 green .. +2 red FWD)
    bool pdlVisible = false;                 ///< Belly PDL strip visible (FlyingBoom tankers inside < 95 m)
    bool rimStrikeWarning = false;           ///< Basket visibly whipping from recent rim impact / hose-whip transient
};

} // namespace fsim::ms
