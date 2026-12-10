#pragma once

// Additive VIS-M15 Physical-Fidelity Avionics Showcase, Fog-of-War, X-Ray &
// Terminal Kill-Cam Wire Contract.
//
// Strictly read-only presentation snapshots populated exclusively inside
// fsim::session::World from native SDK simulation state (never duplicated in
// client code). Preserves WorldLayout v9, VehicleState, VehicleSample, fsrec v8,
// DebrisLayoutV1, CombatVfxLayoutV1, TacticalOverlayLayoutV1, FusionFrameV1,
// and WeaponDiagnosticsV1 byte-for-byte frozen.
//
// Transport: wait-free triple-buffered seqlock shared-memory segment
// (`fsim.m15.v1.<world>`) and lazy `<recordPath>.m15` (`FSM15V1`) companion
// sidecar ensuring 100% Live-Mirror and Replay parity.

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace fsim::ipc {

inline constexpr std::uint32_t kAvionicsShowcaseMagicV1   = 0x4D313556u; // "M15V"
inline constexpr std::uint32_t kAvionicsShowcaseVersionV1 = 1u;
inline constexpr char kAvionicsShowcaseRecordMagicV1[6]   = {'F', 'S', 'M', '1', '5', '1'};

inline constexpr std::uint32_t kMaxAvionicsOpticalV1      = 64u;
inline constexpr std::uint32_t kMaxAvionicsRadarCtxV1     = 32u;
inline constexpr std::uint32_t kMaxAvionicsSmsCgV1        = 32u;
inline constexpr std::uint32_t kMaxAvionicsSwathDetailV1  = 16u;
inline constexpr std::uint32_t kMaxAvionicsRcsPolarV1     = 16u;
inline constexpr std::uint32_t kMaxAvionicsComponentsV1   = 256u;
inline constexpr std::uint32_t kMaxAvionicsKillsV1        = 8u;
inline constexpr std::uint32_t kMaxAvionicsRdMapsV1       = 4u;

inline constexpr std::uint32_t kAvionicsRcsAzBinsV1       = 36u; ///< 0..350 deg (10 deg step)
inline constexpr std::uint32_t kAvionicsRcsElBinsV1       = 9u;  ///< -80..+80 deg (20 deg step)
inline constexpr std::uint32_t kAvionicsRcsSampleCountV1  = kAvionicsRcsAzBinsV1 * kAvionicsRcsElBinsV1; // 324
inline constexpr std::uint32_t kAvionicsMaxJamStrobesV1   = 8u;
inline constexpr std::uint32_t kAvionicsSwathGridCellsV1  = 128u; ///< 16 az x 8 range
inline constexpr std::uint32_t kAvionicsTerrainBinsV1     = 16u;
inline constexpr std::uint32_t kAvionicsMaxFragRaysV1     = 32u;
inline constexpr std::uint32_t kAvionicsMaxThorHitsV1     = 16u;
inline constexpr std::uint32_t kAvionicsRdMaxRowsV1       = 128u;
inline constexpr std::uint32_t kAvionicsRdMaxColsV1       = 64u;
inline constexpr std::uint32_t kAvionicsRdMaxPeaksV1      = 16u;

// AvionicsOpticalContactWireV1::flags
inline constexpr std::uint32_t kAvOptLrfActive  = 1u << 0; ///< Active LRF valid measured slant range (otherwise PASSIVE - NO RNG)
inline constexpr std::uint32_t kAvOptTracking   = 1u << 1; ///< Gimbal locked onto this optical contact
inline constexpr std::uint32_t kAvOptWarning    = 1u << 2; ///< MAWS / DAS missile plume warning
inline constexpr std::uint32_t kAvOptFlare      = 1u << 3; ///< Countermeasure flare blackbody signature
inline constexpr std::uint32_t kAvOptPlume      = 1u << 4; ///< Rocket / afterburner hot plume present
inline constexpr std::uint32_t kAvOptLrfCapable = 1u << 5; ///< Sensor payload carries an active LRF

// AvionicsRadarContextWireV1::flags
inline constexpr std::uint32_t kAvRadarHasNotch   = 1u << 0;
inline constexpr std::uint32_t kAvRadarJammed     = 1u << 1;
inline constexpr std::uint32_t kAvRadarSignalLvl  = 1u << 2;

// AvionicsSmsCgWireV1::flags
inline constexpr std::uint32_t kAvSmsHasCg      = 1u << 0;
inline constexpr std::uint32_t kAvSmsHasGun     = 1u << 1;
inline constexpr std::uint32_t kAvSmsC2Pending  = 1u << 2;

// AvionicsSwathDetailWireV1::kind
enum class AvionicsSwathKindV1 : std::uint32_t {
    None = 0,
    SarSpotlight = 1,
    WeatherSweep = 2,
    TerrainProfile = 3,
};
inline constexpr std::uint32_t kAvSwathJammed = 1u << 0;

// AvionicsComponentStateWireV1::flags
inline constexpr std::uint32_t kAvCompTank      = 1u << 0;
inline constexpr std::uint32_t kAvCompEngine    = 1u << 1;
inline constexpr std::uint32_t kAvCompCrew      = 1u << 2;
inline constexpr std::uint32_t kAvCompControl   = 1u << 3;
inline constexpr std::uint32_t kAvCompBurning       = 1u << 4;
inline constexpr std::uint32_t kAvCompLeaking       = 1u << 5;
inline constexpr std::uint32_t kAvCompDestroyed     = 1u << 6;
inline constexpr std::uint32_t kAvCompPilotGreyout  = 1u << 7;  ///< Crew physiological greyout (reduced peripheral vision)
inline constexpr std::uint32_t kAvCompPilotBlackout = 1u << 8;  ///< Crew physiological blackout (severe cerebral hypoperfusion)
inline constexpr std::uint32_t kAvCompPilotRedout   = 1u << 9;  ///< Crew physiological negative-G redout
inline constexpr std::uint32_t kAvCompPilotGloc     = 1u << 10; ///< Crew G-LOC unconsciousness (limp-stick unload active)

// AvionicsFragRayV1::hitFlag
inline constexpr std::uint32_t kAvFragHitSkin      = 1u << 0;
inline constexpr std::uint32_t kAvFragHitComponent = 1u << 1;

/// Native EO/IR / EOTS / IRST / DAS / LRF optical contact & thermal radiometry (128 B, align 8).
/// Strictly own-sensor perception: when `kAvOptLrfActive` is 0, `lrfRangeM` is 0 (PASSIVE - NO RNG).
struct alignas(8) AvionicsOpticalContactWireV1 {
    double originEcef[3] = {};       ///< Observer sensor platform ECEF (m)
    double targetDirEcef[3] = {};    ///< Unit bearing direction in ECEF (bearing-only when passive)
    std::uint32_t observerSlot = 0;
    std::uint32_t observerVehicleId = 0;
    std::uint32_t localContactId = 0; ///< Own sensor local track id (never truth id)
    std::uint32_t flags = 0;          ///< kAvOpt*
    float gimbalAzRad = 0.0f;         ///< Sensor gimbal azimuth in body axes (rad)
    float gimbalElRad = 0.0f;         ///< Sensor gimbal elevation in body axes (rad)
    float contactAzRad = 0.0f;        ///< Contact azimuth in body axes (rad)
    float contactElRad = 0.0f;        ///< Contact elevation in body axes (rad)
    float lrfRangeM = 0.0f;           ///< Active LRF measured slant range (m); 0 when passive
    float lrfClosureMs = 0.0f;        ///< Active LRF closing rate (m/s); 0 when passive
    float skinTempK = 0.0f;           ///< Native aerodynamic skin recovery temp T_skin (K)
    float radiantIntensityWSr = 0.0f; ///< Native in-band contrast radiant intensity (W/sr)
    float snrDb = 0.0f;               ///< Native optical detection SNR (dB)
    float bandMinUm = 3.0f;           ///< Spectral passband lower wavelength (um)
    float bandMaxUm = 5.0f;           ///< Spectral passband upper wavelength (um)
    float fovHalfRad = 0.08f;         ///< Active pod half-FOV (rad)
    char designation[16] = {};        ///< e.g. "AN/AAQ-40", "OEPS-27", "OSF"
};

/// Native own-radar receiver jammer azimuth strobes, Doppler notch & track counts (160 B, align 8).
struct alignas(8) AvionicsRadarContextWireV1 {
    std::uint32_t slot = 0;
    std::uint32_t vehicleId = 0;
    std::uint32_t jamStrobeCount = 0; ///< Valid entries in jamStrobe* [0..8]
    std::uint32_t flags = 0;          ///< kAvRadar*
    float notchCentreMs = 0.0f;       ///< Main-beam clutter Doppler notch center (m/s)
    float notchHalfWidthMs = 0.0f;    ///< Doppler notch half-width (m/s)
    float clutterFloorDb = 0.0f;      ///< Ground clutter floor relative to noise (dB)
    float ambientNoiseDb = 0.0f;      ///< Receiver noise elevation under jamming (dB)
    float jamStrobeAzRad[kAvionicsMaxJamStrobesV1] = {};      ///< Jammed azimuth bearing in body frame (rad)
    float jamStrobeWidthRad[kAvionicsMaxJamStrobesV1] = {};   ///< Strobe angular half-width (rad)
    float jamStrobeStrengthDb[kAvionicsMaxJamStrobesV1] = {}; ///< J0/N0 strobe intensity (dB)
    std::uint32_t tentativeTrackCount = 0;
    std::uint32_t confirmedTrackCount = 0;
    std::uint32_t falseAlarmCount = 0;
    std::uint32_t reserved0 = 0;
    char designation[16] = {};
};

/// Native Stores Management System (SMS), Gun Magazine, C2 Consent & Live Mass/CG (B-33, 128 B, align 8).
struct alignas(8) AvionicsSmsCgWireV1 {
    std::uint32_t slot = 0;
    std::uint32_t vehicleId = 0;
    std::uint32_t gunRoundsRemaining = 0;
    std::uint32_t gunRoundsCapacity = 0;
    float massKg = 0.0f;
    float emptyMassKg = 0.0f;
    float fuelKg = 0.0f;
    float fuelCapacityKg = 0.0f;
    float totalFuelFlowKgS = 0.0f;
    float playtimeMinutes = 0.0f;
    float cgBodyM[3] = {};       ///< Live CG offset from model origin (x fwd, y right, z down, m)
    float emptyCgBodyM[3] = {};  ///< Reference dry/empty CG offset (m)
    std::uint16_t aamReadyCount = 0;
    std::uint16_t agmReadyCount = 0;
    std::uint16_t bombReadyCount = 0;
    std::uint16_t tankCount = 0;
    std::uint16_t c2PendingCount = 0;
    std::uint16_t flags = 0;     ///< kAvSms*
    std::uint32_t bayOpenMask = 0;
    char c2Banner[48] = {};      ///< Pending C2 ROLE_QB consent / task summary
};

/// Native SAR spotlight, Weather radar dBZ sweep & Ground-Map terrain clearance profile (256 B, align 8).
struct alignas(8) AvionicsSwathDetailWireV1 {
    std::uint32_t slot = 0;
    std::uint32_t vehicleId = 0;
    std::uint32_t kind = 0;  ///< AvionicsSwathKindV1
    std::uint32_t flags = 0; ///< kAvSwath*
    float rangeMinM = 0.0f;
    float rangeMaxM = 0.0f;
    float azHalfRad = 0.0f;
    float neszDb = 0.0f;            ///< SAR NESZ (dB)
    float resolutionM = 0.0f;       ///< SAR resolution (m)
    float jamDegradationDb = 0.0f;  ///< In-band RF jamming degradation (dB)
    float integrationTimeS = 0.0f;  ///< Coherent SAR integration time (s)
    float peakDbz = 0.0f;           ///< Weather radar peak reflectivity (dBZ)
    std::uint8_t grid[kAvionicsSwathGridCellsV1] = {};      ///< 16x8 SAR backscatter or Weather dBZ
    float terrainProfileM[kAvionicsTerrainBinsV1] = {};     ///< 16 range bins terrain clearance AGL (m)
    char designation[16] = {};
};

/// Native 3-D RCS Polar Lobe Shell (Clean vs. Loaded Stores B-37, 1408 B, align 8).
/// Sample index = elIdx * 36 + azIdx, elDeg = -80 + 20 * elIdx, azDeg = 10 * azIdx.
/// Values stored in centi-dBsm (dBsm * 100, clamped [-5000, +5000]).
struct alignas(8) AvionicsRcsPolarWireV1 {
    std::uint32_t slot = 0;
    std::uint32_t vehicleId = 0;
    std::uint32_t externalStoreCount = 0;
    std::uint32_t flags = 0;
    float frequencyGhz = 10.0f;
    float cleanNoseDbsm = 0.0f;
    float loadedNoseDbsm = 0.0f;
    float cleanBeamDbsm = 0.0f;
    float loadedBeamDbsm = 0.0f;
    float externalDeltaDb = 0.0f; ///< Average RCS increase from external stores / open bays (dB)
    float minDbsm = -40.0f;
    float maxDbsm = 20.0f;
    std::int16_t cleanDbsmQ100[kAvionicsRcsSampleCountV1] = {};
    std::int16_t loadedDbsmQ100[kAvionicsRcsSampleCountV1] = {};
    char aircraftType[32] = {};
    char loadoutSummary[32] = {};
};

/// Native vulnerable internal airframe component health for X-Ray cutaway (64 B, align 8).
struct alignas(8) AvionicsComponentStateWireV1 {
    std::uint32_t slot = 0;
    std::uint32_t vehicleId = 0;
    std::uint32_t flags = 0;          ///< kAvComp*
    std::uint32_t componentIndex = 0; ///< Index in Airframe / manifest component list
    float health01 = 1.0f;            ///< 1.0 intact .. 0.0 failed/destroyed
    float fuelFraction01 = 0.0f;      ///< Tank fill fraction [0..1] for fuel tanks
    float tempK = 300.0f;             ///< Core thermal state (K)
    float holeAreaCm2 = 0.0f;         ///< Fragment hole area (cm^2)
    char name[32] = {};               ///< Manifest component name
};

/// Single native FragmentFieldV1 fragment trajectory ray for Terminal Kill-Cam (32 B, align 8).
struct alignas(8) AvionicsFragRayV1 {
    float dirEcef[3] = {};
    float speedMs = 0.0f;
    float lengthM = 0.0f;
    float energyJ = 0.0f;
    std::uint32_t hitFlag = 0; ///< kAvFrag*
    std::uint32_t reserved = 0;
};

/// Single native Project THOR skin entry / internal component impact record (40 B, align 8).
struct alignas(8) AvionicsThorHitV1 {
    float pointBodyM[3] = {};
    float penetratedEnergyJ = 0.0f;
    float healthAfter = 1.0f;
    std::uint32_t flags = 0;
    char componentName[16] = {};
};

/// Native Terminal Kill-Cam forensic snapshot (FragmentFieldV1 + Kingery-Bulmash + THOR, 1824 B, align 8).
struct alignas(8) AvionicsTerminalKillWireV1 {
    double burstEcef[3] = {};
    double victimOriginEcef[3] = {};
    double burstSimTimeS = 0.0;
    std::uint32_t weaponSlot = 0;
    std::uint32_t victimSlot = 0;
    std::uint32_t weaponId = 0;
    std::uint32_t victimId = 0;
    float fuzeRadiusM = 0.0f;
    float explosiveTntKg = 0.0f;
    float blastR50kPaM = 0.0f; ///< Kingery-Bulmash 50 kPa structural-damage radius (m)
    float blastR20kPaM = 0.0f; ///< Kingery-Bulmash 20 kPa overpressure radius (m)
    float missDistanceM = 0.0f;
    float fragmentsThrown = 0.0f;
    float fragmentsStriking = 0.0f;
    float peakOverpressurePa = 0.0f;
    std::uint32_t rayCount = 0;
    std::uint32_t hitCount = 0;
    std::uint32_t flags = 0;
    std::uint32_t reserved0 = 0;
    AvionicsFragRayV1 rays[kAvionicsMaxFragRaysV1] = {};
    AvionicsThorHitV1 hits[kAvionicsMaxThorHitsV1] = {};
    char weaponName[32] = {};
    std::uint8_t reserved[8] = {};
};

/// Native Signal-Level 128x64 Range-Doppler Snapshot for Live + Replay Parity (8320 B, align 8).
struct alignas(8) AvionicsRangeDopplerWireV1 {
    std::uint32_t slot = 0;
    std::uint32_t vehicleId = 0;
    std::uint32_t rows = 0;
    std::uint32_t columns = 0;
    std::uint16_t rowBin = 1;
    std::uint16_t columnBin = 1;
    std::uint16_t peakCount = 0;
    std::uint16_t flags = 0;
    float firstRangeM = 0.0f;
    float rowM = 0.0f;
    float prfHz = 0.0f;
    float ambiguousRangeM = 0.0f;
    float ambiguousRateMs = 0.0f;
    float mainBeamRateMs = 0.0f;
    float notchMs = 0.0f;
    float altitudeM = 0.0f;
    std::uint8_t peakRow[kAvionicsRdMaxPeaksV1] = {};
    std::uint8_t peakCol[kAvionicsRdMaxPeaksV1] = {};
    char designation[32] = {};
    std::uint8_t db[kAvionicsRdMaxRowsV1 * kAvionicsRdMaxColsV1] = {};
    std::uint8_t reserved[8] = {};
};

struct alignas(64) AvionicsShowcaseHeaderV1 {
    std::uint32_t magic = 0;
    std::uint32_t version = kAvionicsShowcaseVersionV1;
    std::uint32_t opticalCapacity = 0;
    std::uint32_t radarCtxCapacity = 0;
    std::uint32_t smsCgCapacity = 0;
    std::uint32_t swathDetailCapacity = 0;
    std::uint32_t rcsPolarCapacity = 0;
    std::uint32_t componentCapacity = 0;
    std::uint32_t killCapacity = 0;
    std::uint32_t rdMapCapacity = 0;
    std::uint32_t incarnation = 0;
    std::uint32_t reserved = 0;
    std::uint64_t publisherPid = 0;
    std::atomic<std::uint32_t> alive{0};
};

struct alignas(64) AvionicsShowcaseSlotV1 {
    std::atomic<std::uint32_t> seq{0};
    std::uint32_t opticalCount = 0;
    std::uint32_t radarCtxCount = 0;
    std::uint32_t smsCgCount = 0;
    std::uint32_t swathDetailCount = 0;
    std::uint32_t rcsPolarCount = 0;
    std::uint32_t componentCount = 0;
    std::uint32_t killCount = 0;
    std::uint32_t rdMapCount = 0;
    std::uint32_t reserved = 0;
    std::uint64_t sequence = 0;
    double simTime = 0.0;
};

static_assert(std::is_trivially_copyable_v<AvionicsOpticalContactWireV1>, "optical wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsRadarContextWireV1>, "radar ctx wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsSmsCgWireV1>, "sms cg wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsSwathDetailWireV1>, "swath detail wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsRcsPolarWireV1>, "rcs polar wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsComponentStateWireV1>, "component wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsTerminalKillWireV1>, "terminal kill wire must be trivially copyable");
static_assert(std::is_trivially_copyable_v<AvionicsRangeDopplerWireV1>, "rd map wire must be trivially copyable");

static_assert(sizeof(AvionicsOpticalContactWireV1) == 128 && alignof(AvionicsOpticalContactWireV1) == 8, "AvionicsOpticalContactWireV1 stride frozen");
static_assert(sizeof(AvionicsRadarContextWireV1) == 160 && alignof(AvionicsRadarContextWireV1) == 8, "AvionicsRadarContextWireV1 stride frozen");
static_assert(sizeof(AvionicsSmsCgWireV1) == 128 && alignof(AvionicsSmsCgWireV1) == 8, "AvionicsSmsCgWireV1 stride frozen");
static_assert(sizeof(AvionicsSwathDetailWireV1) == 256 && alignof(AvionicsSwathDetailWireV1) == 8, "AvionicsSwathDetailWireV1 stride frozen");
static_assert(sizeof(AvionicsRcsPolarWireV1) == 1408 && alignof(AvionicsRcsPolarWireV1) == 8, "AvionicsRcsPolarWireV1 stride frozen");
static_assert(sizeof(AvionicsComponentStateWireV1) == 64 && alignof(AvionicsComponentStateWireV1) == 8, "AvionicsComponentStateWireV1 stride frozen");
static_assert(sizeof(AvionicsFragRayV1) == 32 && alignof(AvionicsFragRayV1) == 8, "AvionicsFragRayV1 stride frozen");
static_assert(sizeof(AvionicsThorHitV1) == 40 && alignof(AvionicsThorHitV1) == 8, "AvionicsThorHitV1 stride frozen");
static_assert(sizeof(AvionicsTerminalKillWireV1) == 1824 && alignof(AvionicsTerminalKillWireV1) == 8, "AvionicsTerminalKillWireV1 stride frozen");
static_assert(sizeof(AvionicsRangeDopplerWireV1) == 8320 && alignof(AvionicsRangeDopplerWireV1) == 8, "AvionicsRangeDopplerWireV1 stride frozen");

inline bool validAvionicsOpticalV1(const AvionicsOpticalContactWireV1& o) noexcept {
    if (!o.observerVehicleId) return false;
    for (double v : o.originEcef) if (!std::isfinite(v)) return false;
    for (double v : o.targetDirEcef) if (!std::isfinite(v)) return false;
    if ((o.flags & kAvOptLrfActive) == 0u && o.lrfRangeM != 0.0f) return false;
    return std::isfinite(o.gimbalAzRad) && std::isfinite(o.gimbalElRad) &&
           std::isfinite(o.contactAzRad) && std::isfinite(o.contactElRad) &&
           std::isfinite(o.lrfRangeM) && o.lrfRangeM >= 0.0f &&
           std::isfinite(o.lrfClosureMs) &&
           std::isfinite(o.skinTempK) && o.skinTempK >= 0.0f &&
           std::isfinite(o.radiantIntensityWSr) && o.radiantIntensityWSr >= 0.0f &&
           std::isfinite(o.snrDb) && std::isfinite(o.bandMinUm) && std::isfinite(o.bandMaxUm) &&
           std::isfinite(o.fovHalfRad) && o.fovHalfRad > 0.0f;
}

inline bool validAvionicsRadarCtxV1(const AvionicsRadarContextWireV1& r) noexcept {
    if (!r.vehicleId || r.jamStrobeCount > kAvionicsMaxJamStrobesV1 || r.reserved0 != 0u) return false;
    if (!std::isfinite(r.notchCentreMs) || !std::isfinite(r.notchHalfWidthMs) || r.notchHalfWidthMs < 0.0f ||
        !std::isfinite(r.clutterFloorDb) || !std::isfinite(r.ambientNoiseDb)) return false;
    for (std::uint32_t i = 0; i < r.jamStrobeCount; ++i) {
        if (!std::isfinite(r.jamStrobeAzRad[i]) || !std::isfinite(r.jamStrobeWidthRad[i]) ||
            r.jamStrobeWidthRad[i] < 0.0f || !std::isfinite(r.jamStrobeStrengthDb[i])) return false;
    }
    return true;
}

inline bool validAvionicsSmsCgV1(const AvionicsSmsCgWireV1& s) noexcept {
    if (!s.vehicleId) return false;
    for (float v : s.cgBodyM) if (!std::isfinite(v)) return false;
    for (float v : s.emptyCgBodyM) if (!std::isfinite(v)) return false;
    return std::isfinite(s.massKg) && s.massKg >= 0.0f &&
           std::isfinite(s.emptyMassKg) && s.emptyMassKg >= 0.0f &&
           std::isfinite(s.fuelKg) && s.fuelKg >= 0.0f &&
           std::isfinite(s.fuelCapacityKg) && s.fuelCapacityKg >= 0.0f &&
           std::isfinite(s.totalFuelFlowKgS) && s.totalFuelFlowKgS >= 0.0f &&
           std::isfinite(s.playtimeMinutes) && s.playtimeMinutes >= 0.0f;
}

inline bool validAvionicsSwathDetailV1(const AvionicsSwathDetailWireV1& s) noexcept {
    if (!s.vehicleId || s.kind == 0u || s.kind > static_cast<std::uint32_t>(AvionicsSwathKindV1::TerrainProfile)) return false;
    for (float v : s.terrainProfileM) if (!std::isfinite(v)) return false;
    return std::isfinite(s.rangeMinM) && s.rangeMinM >= 0.0f &&
           std::isfinite(s.rangeMaxM) && s.rangeMaxM >= s.rangeMinM &&
           std::isfinite(s.azHalfRad) && s.azHalfRad >= 0.0f &&
           std::isfinite(s.neszDb) && std::isfinite(s.resolutionM) && s.resolutionM >= 0.0f &&
           std::isfinite(s.jamDegradationDb) && std::isfinite(s.integrationTimeS) && s.integrationTimeS >= 0.0f &&
           std::isfinite(s.peakDbz);
}

inline bool validAvionicsRcsPolarV1(const AvionicsRcsPolarWireV1& r) noexcept {
    if (!r.vehicleId) return false;
    return std::isfinite(r.frequencyGhz) && r.frequencyGhz > 0.0f &&
           std::isfinite(r.cleanNoseDbsm) && std::isfinite(r.loadedNoseDbsm) &&
           std::isfinite(r.cleanBeamDbsm) && std::isfinite(r.loadedBeamDbsm) &&
           std::isfinite(r.externalDeltaDb) && std::isfinite(r.minDbsm) && std::isfinite(r.maxDbsm) &&
           r.maxDbsm >= r.minDbsm;
}

inline bool validAvionicsComponentV1(const AvionicsComponentStateWireV1& c) noexcept {
    if (!c.vehicleId) return false;
    return std::isfinite(c.health01) && c.health01 >= 0.0f && c.health01 <= 1.0f &&
           std::isfinite(c.fuelFraction01) && c.fuelFraction01 >= 0.0f && c.fuelFraction01 <= 1.0f &&
           std::isfinite(c.tempK) && c.tempK >= 0.0f &&
           std::isfinite(c.holeAreaCm2) && c.holeAreaCm2 >= 0.0f;
}

inline bool validAvionicsTerminalKillV1(const AvionicsTerminalKillWireV1& k) noexcept {
    if (k.rayCount > kAvionicsMaxFragRaysV1 || k.hitCount > kAvionicsMaxThorHitsV1 || k.reserved0 != 0u) return false;
    for (std::uint8_t b : k.reserved) if (b != 0u) return false;
    for (double v : k.burstEcef) if (!std::isfinite(v)) return false;
    for (double v : k.victimOriginEcef) if (!std::isfinite(v)) return false;
    if (!std::isfinite(k.burstSimTimeS) || !std::isfinite(k.fuzeRadiusM) || k.fuzeRadiusM < 0.0f ||
        !std::isfinite(k.explosiveTntKg) || k.explosiveTntKg < 0.0f ||
        !std::isfinite(k.blastR50kPaM) || k.blastR50kPaM < 0.0f ||
        !std::isfinite(k.blastR20kPaM) || k.blastR20kPaM < 0.0f ||
        !std::isfinite(k.missDistanceM) || k.missDistanceM < 0.0f ||
        !std::isfinite(k.fragmentsThrown) || !std::isfinite(k.fragmentsStriking) ||
        !std::isfinite(k.peakOverpressurePa)) return false;
    for (std::uint32_t i = 0; i < k.rayCount; ++i) {
        const auto& r = k.rays[i];
        if (r.reserved != 0u || !std::isfinite(r.speedMs) || !std::isfinite(r.lengthM) || r.lengthM < 0.0f || !std::isfinite(r.energyJ)) return false;
        for (float v : r.dirEcef) if (!std::isfinite(v)) return false;
    }
    for (std::uint32_t i = 0; i < k.hitCount; ++i) {
        const auto& h = k.hits[i];
        if (!std::isfinite(h.penetratedEnergyJ) || !std::isfinite(h.healthAfter)) return false;
        for (float v : h.pointBodyM) if (!std::isfinite(v)) return false;
    }
    return true;
}

inline bool validAvionicsRangeDopplerV1(const AvionicsRangeDopplerWireV1& rd) noexcept {
    if (!rd.vehicleId || rd.rows == 0u || rd.rows > kAvionicsRdMaxRowsV1 ||
        rd.columns == 0u || rd.columns > kAvionicsRdMaxColsV1 ||
        rd.peakCount > kAvionicsRdMaxPeaksV1 || rd.rowBin == 0u || rd.columnBin == 0u) return false;
    for (std::uint8_t b : rd.reserved) if (b != 0u) return false;
    return std::isfinite(rd.firstRangeM) && std::isfinite(rd.rowM) && rd.rowM > 0.0f &&
           std::isfinite(rd.prfHz) && rd.prfHz > 0.0f &&
           std::isfinite(rd.ambiguousRangeM) && rd.ambiguousRangeM > 0.0f &&
           std::isfinite(rd.ambiguousRateMs) && rd.ambiguousRateMs > 0.0f &&
           std::isfinite(rd.mainBeamRateMs) && std::isfinite(rd.notchMs) && std::isfinite(rd.altitudeM);
}

} // namespace fsim::ipc
