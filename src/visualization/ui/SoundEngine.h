#pragma once

// Physically-driven 3-D acoustic synthesizer for flightsim-viewer.
// Every continuous and transient sound is strictly derived from live native simulation
// telemetry (VehicleState, camera ECEF pose/velocity, TacticalOverlayFrameV1,
// CombatVfxFrameV1, AvionicsShowcaseFrameV1, CarrierDeckFrameV1) — zero scripted/fake sound.
//
// Uses native Windows Multimedia waveOut (winmm, zero external DLL dependencies) on Windows
// and compiles cleanly to a silent no-op output device on headless/non-Windows builds while
// keeping the full deterministic DSP mixer (`renderBlock`) testable everywhere.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace fsim::audio {

inline constexpr int kAudioSampleRate = 48000;
inline constexpr std::size_t kMaxContinuousVoices = 6;
inline constexpr std::size_t kMaxPendingTransients = 32;

enum class PropulsionAudioKind : std::uint8_t {
    Silent = 0,
    Jet = 1,
    Rocket = 2,
    Helicopter = 3,
    Propeller = 4,
    SurfaceShip = 5,
};

struct AcousticVehicleInput {
    std::uint32_t slot = 0;
    double posEcef[3] = {0.0, 0.0, 0.0};
    double velEcef[3] = {0.0, 0.0, 0.0};
    double mach = 0.0;
    double airspeedMs = 0.0;
    double throttle = 0.0;     ///< Mean throttle [0..1]
    double afterburner = 0.0;  ///< Max afterburner fraction [0..1]
    double engineN2 = 0.0;     ///< Max core N2 [0..105+]
    double engineRpm = 0.0;    ///< Max RPM / rotor RPM
    double totalThrustN = 0.0; ///< Total instantaneous thrust (N)
    int engineCount = 0;
    bool onGround = false;
    bool isFocused = false;
    PropulsionAudioKind kind = PropulsionAudioKind::Silent;
};

struct AcousticFrameInput {
    double simTimeS = 0.0;
    double realDtS = 0.016;
    double eyeEcef[3] = {0.0, 0.0, 0.0};
    double eyeVelEcef[3] = {0.0, 0.0, 0.0};
    double rightEcef[3] = {1.0, 0.0, 0.0};
    double forwardEcef[3] = {0.0, 1.0, 0.0};
    double eyeAltM = 0.0;
    float masterVolume = 0.70f;
    bool muted = false;
    bool rwrEnabled = true;
    bool paused = false;
    bool activeSession = false;
    bool rwrSttLock = false;   ///< True strictly when focused vehicle is under live STT radar lock
    bool mawsWarning = false;  ///< True strictly when focused vehicle has active missile/MAWS warning
    bool pilotGloc = false;    ///< True strictly when focused manned aircraft crew is in G-LOC
    bool pilotBlackout = false;///< True strictly when focused manned aircraft crew is in blackout/greyout
    float pilotBloodSupply01 = 1.0f; ///< Live cerebral perfusion [0..1] from simulation PilotPhysiology
    std::vector<AcousticVehicleInput> vehicles;
};

struct AcousticTelemetry {
    bool deviceOpen = false;
    int activeVoices = 0;
    int pendingDelayedEvents = 0;
    float focusedDopplerRatio = 1.0f;
    float focusedDistanceM = 0.0f;
    float lastExplosionDelayS = 0.0f;
    bool rwrToneActive = false;
    bool mawsToneActive = false;
    bool pilotMuffleActive = false;
};

/// ISA speed of sound c(h) in m/s at geometric altitude `altM`.
double speedOfSoundMs(double altM) noexcept;

/// Physical acoustic Doppler frequency ratio f_obs / f_src for source & listener moving in ECEF.
/// Returns a bounded ratio in [0.45, 2.25].
double computeDopplerRatio(const double srcPosEcef[3], const double srcVelEcef[3],
                           const double eyePosEcef[3], const double eyeVelEcef[3],
                           double cSoundMs) noexcept;

/// Equal-power 3-D stereo pan in [-1, +1] and distance attenuation gain in [0, 1].
void computeSpatialAttenuation(const double srcPosEcef[3], const double eyePosEcef[3],
                               const double rightEcef[3], double refDistM,
                               double& outDistM, float& outGain, float& outPan,
                               float& outAirLpfAlpha) noexcept;

class SoundEngine {
public:
    SoundEngine();
    ~SoundEngine();

    SoundEngine(const SoundEngine&) = delete;
    SoundEngine& operator=(const SoundEngine&) = delete;

    /// Open native audio output device and start synthesis worker thread.
    /// Returns false gracefully on headless / no-audio-device systems without throwing.
    bool start();

    /// Stop synthesis thread and close native audio output cleanly.
    void stop();

    /// Clear all active transients, delayed explosions, and Mach-cone state on session reset/seek.
    void reset();

    /// Push latest simulation frame telemetry from the viewer render thread.
    void updateFrame(const AcousticFrameInput& input);

    /// Queue physical discrete acoustic events (automatically delayed by exact distance / c_sound).
    void triggerExplosion(const double posEcef[3], double tntKg);
    void triggerMissileLaunch(const double posEcef[3], double thrustN);
    void triggerGunBurst(const double posEcef[3]);
    void triggerCountermeasure(const double posEcef[3]);
    void triggerCatapult(const double posEcef[3]);
    void triggerArrestingWire(const double posEcef[3]);

    /// Render `frames` stereo interleaved float samples (2 * frames floats) deterministically.
    /// Called internally by the audio worker thread and directly by unit tests.
    void renderBlock(float* interleavedStereo, std::size_t frames);

    /// Read-only status snapshot for Viewer top-bar audio popover.
    AcousticTelemetry telemetry() const noexcept;

private:
    enum class TransientKind : std::uint8_t {
        Explosion = 0,
        SonicBoom = 1,
        MissileIgnition = 2,
        GunBurst = 3,
        CountermeasurePop = 4,
        CatapultStroke = 5,
        ArrestingSnap = 6,
    };

    struct ContinuousVoice {
        bool active = false;
        std::uint32_t slot = 0;
        PropulsionAudioKind kind = PropulsionAudioKind::Silent;
        float gain = 0.0f;
        float pan = 0.0f;
        float doppler = 1.0f;
        float airLpfAlpha = 1.0f;
        float throttle = 0.0f;
        float afterburner = 0.0f;
        float engineN2 = 0.0f;
        float engineRpm = 0.0f;
        float thrustNorm = 0.0f;
        float mach = 0.0f;
        float airspeedMs = 0.0f;
        // Per-voice oscillator & filter phase state (preserved across blocks by slot match)
        double phase1 = 0.0;
        double phase2 = 0.0;
        double phase3 = 0.0;
        float lpfState = 0.0f;
        float rumbleState = 0.0f;
    };

    struct TransientEvent {
        bool active = false;
        TransientKind kind = TransientKind::Explosion;
        double delayRemainingS = 0.0;
        double elapsedS = 0.0;
        double durationS = 1.0;
        float gain = 0.0f;
        float pan = 0.0f;
        float airLpfAlpha = 1.0f;
        float intensity = 1.0f;
        double phase = 0.0;
        float lpfState = 0.0f;
    };

    struct MachConeTrack {
        std::uint32_t slot = 0;
        bool wasInsideCone = false;
        double cooldownS = 0.0;
    };

    void pushTransientLocked(TransientKind kind, const double posEcef[3], double delayS,
                             double durationS, float baseGain, float intensity, double refDistM);
    float nextNoise() noexcept;
    void audioWorkerLoop();

    mutable std::mutex mutex_;
    double eyeEcef_[3] = {0.0, 0.0, 0.0};
    double rightEcef_[3] = {1.0, 0.0, 0.0};
    double eyeAltM_ = 0.0;
    float masterVolume_ = 0.70f;
    bool muted_ = false;
    bool rwrEnabled_ = true;
    bool paused_ = false;
    bool activeSession_ = false;
    bool rwrSttLock_ = false;
    bool mawsWarning_ = false;
    bool pilotGloc_ = false;
    bool pilotBlackout_ = false;
    float pilotBloodSupply01_ = 1.0f;
    float pilotStressSmoothed_ = 0.0f;
    float pilotMuffleL_ = 0.0f, pilotMuffleR_ = 0.0f;
    double pilotTinnitusPhase_ = 0.0;

    std::array<ContinuousVoice, kMaxContinuousVoices> voices_{};
    std::array<TransientEvent, kMaxPendingTransients> transients_{};
    std::vector<MachConeTrack> machTracks_;
    double lastSimTimeS_ = -1.0;

    // RWR / MAWS cockpit warning tone oscillators
    double rwrPhase_ = 0.0;
    double rwrGateTime_ = 0.0;
    double mawsPhase_ = 0.0;
    double mawsGateTime_ = 0.0;

    // Master DC-blocker / soft limiter state
    float masterPrevInL_ = 0.0f, masterPrevOutL_ = 0.0f;
    float masterPrevInR_ = 0.0f, masterPrevOutR_ = 0.0f;
    std::uint32_t noiseState_ = 0x12345678u;

    // Telemetry snapshot
    AcousticTelemetry telemetry_{};

    std::atomic<bool> running_{false};
    std::atomic<bool> deviceOpen_{false};
    std::thread worker_;
};

} // namespace fsim::audio
