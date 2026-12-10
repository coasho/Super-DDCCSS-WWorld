#include "visualization/ui/SoundEngine.h"

#include "foundation/core/Log.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#endif

namespace fsim::audio {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kInvSampleRate = 1.0 / static_cast<double>(kAudioSampleRate);

double dot3(const double a[3], const double b[3]) noexcept {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

float softClip(float x) noexcept {
    // Smooth saturation avoiding harsh digital clipping when multiple explosions overlap.
    return std::tanh(x);
}

} // namespace

double speedOfSoundMs(double altM) noexcept {
    const double h = std::clamp(std::isfinite(altM) ? altM : 0.0, 0.0, 20000.0);
    // ISA troposphere (lapse -6.5 K/km to 11 km) + lower stratosphere (216.65 K).
    const double tempK = (h <= 11000.0) ? (288.15 - 0.0065 * h) : 216.65;
    return std::sqrt(1.4 * 287.05287 * tempK);
}

double computeDopplerRatio(const double srcPosEcef[3], const double srcVelEcef[3],
                           const double eyePosEcef[3], const double eyeVelEcef[3],
                           double cSoundMs) noexcept {
    const double rx = srcPosEcef[0] - eyePosEcef[0];
    const double ry = srcPosEcef[1] - eyePosEcef[1];
    const double rz = srcPosEcef[2] - eyePosEcef[2];
    const double dist = std::sqrt(rx * rx + ry * ry + rz * rz);
    if (!(dist > 1e-3) || !std::isfinite(dist) || !(cSoundMs > 100.0)) return 1.0;

    // Unit vector from listener -> source.
    const double ux = rx / dist;
    const double uy = ry / dist;
    const double uz = rz / dist;
    // Radial velocity away from listener (positive = receding, negative = approaching).
    const double vSrcRecede = srcVelEcef[0] * ux + srcVelEcef[1] * uy + srcVelEcef[2] * uz;
    const double vEyeToward = eyeVelEcef[0] * ux + eyeVelEcef[1] * uy + eyeVelEcef[2] * uz;
    // Classical acoustic Doppler: f_obs / f_src = (c + v_obs_toward) / (c + v_src_recede).
    // Clamp sub-sonic denominator smoothly so supersonic flyby approaches hit a realistic peak without singularity.
    const double num = std::clamp(cSoundMs + vEyeToward, 0.25 * cSoundMs, 2.5 * cSoundMs);
    const double den = std::clamp(cSoundMs + vSrcRecede, 0.35 * cSoundMs, 3.0 * cSoundMs);
    return std::clamp(num / den, 0.45, 2.25);
}

void computeSpatialAttenuation(const double srcPosEcef[3], const double eyePosEcef[3],
                               const double rightEcef[3], double refDistM,
                               double& outDistM, float& outGain, float& outPan,
                               float& outAirLpfAlpha) noexcept {
    const double rx = srcPosEcef[0] - eyePosEcef[0];
    const double ry = srcPosEcef[1] - eyePosEcef[1];
    const double rz = srcPosEcef[2] - eyePosEcef[2];
    const double dist = std::sqrt(rx * rx + ry * ry + rz * rz);
    outDistM = std::isfinite(dist) ? dist : 1e9;
    const double dRef = std::max(refDistM, 5.0);
    // Smooth spherical-spreading law with close-range rolloff protection.
    const double atten = 1.0 / (1.0 + (outDistM / dRef) + 0.12 * (outDistM / dRef) * (outDistM / dRef));
    outGain = static_cast<float>(std::clamp(atten, 0.0, 1.0));
    if (outDistM > 1e-3) {
        const double ux = rx / outDistM;
        const double uy = ry / outDistM;
        const double uz = rz / outDistM;
        outPan = static_cast<float>(std::clamp(ux * rightEcef[0] + uy * rightEcef[1] + uz * rightEcef[2], -1.0, 1.0));
    } else {
        outPan = 0.0f;
    }
    // Atmospheric high-frequency absorption: cutoff descends from ~16 kHz up close to ~380 Hz at 5 km+.
    const double cutoffHz = std::clamp(16000.0 / (1.0 + outDistM / 320.0), 320.0, 16000.0);
    const double rc = 1.0 / (kTwoPi * cutoffHz);
    outAirLpfAlpha = static_cast<float>(std::clamp(kInvSampleRate / (rc + kInvSampleRate), 0.02, 1.0));
}

SoundEngine::SoundEngine() = default;

SoundEngine::~SoundEngine() {
    stop();
}

bool SoundEngine::start() {
    if (running_.load(std::memory_order_acquire)) return deviceOpen_.load(std::memory_order_relaxed);
#ifdef _WIN32
    // Probe whether any waveform output device exists before spawning a worker thread.
    if (waveOutGetNumDevs() == 0u) {
        LOG_INFO("audio") << "no Windows waveform audio device found; 3-D audio running muted";
        deviceOpen_.store(false, std::memory_order_relaxed);
        return false;
    }
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&SoundEngine::audioWorkerLoop, this);
    return true;
#else
    deviceOpen_.store(false, std::memory_order_relaxed);
    return false;
#endif
}

void SoundEngine::stop() {
    running_.store(false, std::memory_order_release);
    if (worker_.joinable()) {
        worker_.join();
    }
    deviceOpen_.store(false, std::memory_order_relaxed);
}

void SoundEngine::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& v : voices_) v.active = false;
    for (auto& t : transients_) t.active = false;
    machTracks_.clear();
    lastSimTimeS_ = -1.0;
    rwrSttLock_ = false;
    mawsWarning_ = false;
    rwrGateTime_ = 0.0;
    mawsGateTime_ = 0.0;
    telemetry_.activeVoices = 0;
    telemetry_.pendingDelayedEvents = 0;
    pilotGloc_ = false;
    pilotBlackout_ = false;
    pilotBloodSupply01_ = 1.0f;
    pilotStressSmoothed_ = 0.0f;
    pilotMuffleL_ = 0.0f;
    pilotMuffleR_ = 0.0f;
    pilotTinnitusPhase_ = 0.0;
    telemetry_.rwrToneActive = false;
    telemetry_.mawsToneActive = false;
    telemetry_.pilotMuffleActive = false;
}

void SoundEngine::pushTransientLocked(TransientKind kind, const double posEcef[3], double delayS,
                                      double durationS, float baseGain, float intensity, double refDistM) {
    double distM = 0.0;
    float distGain = 0.0f, pan = 0.0f, airAlpha = 1.0f;
    computeSpatialAttenuation(posEcef, eyeEcef_, rightEcef_, refDistM, distM, distGain, pan, airAlpha);
    const float finalGain = baseGain * distGain;
    if (finalGain < 0.004f || delayS > 32.0) return;

    // Find an inactive slot or overwrite the oldest active slot.
    std::size_t targetIdx = 0;
    double maxElapsed = -1.0;
    for (std::size_t i = 0; i < transients_.size(); ++i) {
        if (!transients_[i].active) {
            targetIdx = i;
            break;
        }
        if (transients_[i].elapsedS > maxElapsed) {
            maxElapsed = transients_[i].elapsedS;
            targetIdx = i;
        }
    }
    TransientEvent& ev = transients_[targetIdx];
    ev = TransientEvent{};
    ev.active = true;
    ev.kind = kind;
    ev.delayRemainingS = std::max(0.0, delayS);
    ev.elapsedS = 0.0;
    ev.durationS = std::max(0.04, durationS);
    ev.gain = std::clamp(finalGain, 0.0f, 1.5f);
    ev.pan = pan;
    ev.airLpfAlpha = airAlpha;
    ev.intensity = std::clamp(intensity, 0.2f, 3.0f);
    if (kind == TransientKind::Explosion) {
        telemetry_.lastExplosionDelayS = static_cast<float>(ev.delayRemainingS);
    }
}

void SoundEngine::triggerExplosion(const double posEcef[3], double tntKg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!activeSession_) return;
    const double cSound = speedOfSoundMs(eyeAltM_);
    const double dx = posEcef[0] - eyeEcef_[0];
    const double dy = posEcef[1] - eyeEcef_[1];
    const double dz = posEcef[2] - eyeEcef_[2];
    const double distM = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double delayS = (std::isfinite(distM) && cSound > 100.0) ? (distM / cSound) : 0.0;
    const double yieldScale = std::clamp(std::pow(std::max(tntKg, 1.0) / 10.0, 0.30), 0.65, 2.4);
    const double durS = std::clamp(0.95 * yieldScale + distM * 0.00018, 0.75, 3.8);
    pushTransientLocked(TransientKind::Explosion, posEcef, delayS, durS,
                        static_cast<float>(0.92 * yieldScale), static_cast<float>(yieldScale),
                        420.0 * yieldScale);
}

void SoundEngine::triggerMissileLaunch(const double posEcef[3], double thrustN) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!activeSession_) return;
    const double cSound = speedOfSoundMs(eyeAltM_);
    const double dx = posEcef[0] - eyeEcef_[0];
    const double dy = posEcef[1] - eyeEcef_[1];
    const double dz = posEcef[2] - eyeEcef_[2];
    const double distM = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double delayS = (std::isfinite(distM) && cSound > 100.0) ? (distM / cSound) : 0.0;
    const float intensity = static_cast<float>(std::clamp(std::sqrt(std::max(thrustN, 5000.0) / 25000.0), 0.6, 2.2));
    pushTransientLocked(TransientKind::MissileIgnition, posEcef, delayS, 0.85, 0.78f, intensity, 260.0);
}

void SoundEngine::triggerGunBurst(const double posEcef[3]) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!activeSession_) return;
    const double cSound = speedOfSoundMs(eyeAltM_);
    const double dx = posEcef[0] - eyeEcef_[0];
    const double dy = posEcef[1] - eyeEcef_[1];
    const double dz = posEcef[2] - eyeEcef_[2];
    const double distM = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double delayS = (std::isfinite(distM) && cSound > 100.0) ? (distM / cSound) : 0.0;
    pushTransientLocked(TransientKind::GunBurst, posEcef, delayS, 0.14, 0.58f, 1.0f, 180.0);
}

void SoundEngine::triggerCountermeasure(const double posEcef[3]) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!activeSession_) return;
    pushTransientLocked(TransientKind::CountermeasurePop, posEcef, 0.0, 0.11, 0.36f, 0.85f, 120.0);
}

void SoundEngine::triggerCatapult(const double posEcef[3]) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!activeSession_) return;
    pushTransientLocked(TransientKind::CatapultStroke, posEcef, 0.0, 1.65, 0.72f, 1.2f, 220.0);
}

void SoundEngine::triggerArrestingWire(const double posEcef[3]) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!activeSession_) return;
    pushTransientLocked(TransientKind::ArrestingSnap, posEcef, 0.0, 0.65, 0.76f, 1.15f, 180.0);
}

void SoundEngine::updateFrame(const AcousticFrameInput& input) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (int k = 0; k < 3; ++k) {
        eyeEcef_[k] = input.eyeEcef[k];
        rightEcef_[k] = input.rightEcef[k];
    }
    eyeAltM_ = input.eyeAltM;
    masterVolume_ = std::clamp(input.masterVolume, 0.0f, 1.0f);
    muted_ = input.muted;
    rwrEnabled_ = input.rwrEnabled;
    paused_ = input.paused;
    activeSession_ = input.activeSession;
    rwrSttLock_ = input.rwrSttLock;
    mawsWarning_ = input.mawsWarning;
    pilotGloc_ = input.pilotGloc;
    pilotBlackout_ = input.pilotBlackout;
    pilotBloodSupply01_ = std::clamp(std::isfinite(input.pilotBloodSupply01) ? input.pilotBloodSupply01 : 1.0f, 0.0f, 1.0f);

    const double dt = std::clamp(std::isfinite(input.realDtS) ? input.realDtS : 0.016, 0.0, 0.1);
    // Detect replay timeline scrubbing / discontinuity and flush stale delayed transients & Mach-cone memory.
    if (std::isfinite(input.simTimeS)) {
        if (lastSimTimeS_ >= 0.0 &&
            (input.simTimeS + 0.25 < lastSimTimeS_ || std::abs(input.simTimeS - lastSimTimeS_) > 2.0)) {
            for (auto& t : transients_) t.active = false;
            machTracks_.clear();
        }
        lastSimTimeS_ = input.simTimeS;
    }
    for (auto& mt : machTracks_) {
        mt.cooldownS = std::max(0.0, mt.cooldownS - dt);
    }
    // Prune Mach-cone tracks for dead/removed vehicle slots to prevent unbounded growth in long battles.
    if (!machTracks_.empty()) {
        machTracks_.erase(std::remove_if(machTracks_.begin(), machTracks_.end(), [&](const MachConeTrack& mt) {
            for (const auto& veh : input.vehicles) {
                if (veh.slot == mt.slot) return false;
            }
            return true;
        }), machTracks_.end());
    }

    if (!activeSession_ || input.vehicles.empty()) {
        for (auto& v : voices_) v.active = false;
        int pendingEv = 0;
        for (const auto& tr : transients_) {
            if (tr.active) ++pendingEv;
        }
        telemetry_.deviceOpen = deviceOpen_.load(std::memory_order_relaxed);
        telemetry_.activeVoices = 0;
        telemetry_.pendingDelayedEvents = pendingEv;
        telemetry_.rwrToneActive = false;
        telemetry_.mawsToneActive = false;
        telemetry_.pilotMuffleActive = false;
        return;
    }

    const double cSound = speedOfSoundMs(eyeAltM_);

    // Score vehicles by audibility (focused entity + nearest loudest sources), keep top kMaxContinuousVoices.
    struct Scored {
        const AcousticVehicleInput* v = nullptr;
        double distM = 1e9;
        float gain = 0.0f;
        float pan = 0.0f;
        float airLpf = 1.0f;
        float doppler = 1.0f;
        float priority = 0.0f;
    };
    std::vector<Scored> candidates;
    candidates.reserve(input.vehicles.size());

    for (const auto& veh : input.vehicles) {
        if (veh.kind == PropulsionAudioKind::Silent) continue;
        // Rocket motors go quiet to faint aero hiss once burnout occurs (thrustN < 50 N).
        const double refDist = (veh.kind == PropulsionAudioKind::Rocket)      ? 260.0
                             : (veh.kind == PropulsionAudioKind::Jet)         ? (veh.afterburner > 0.05 ? 240.0 : 160.0)
                             : (veh.kind == PropulsionAudioKind::Helicopter)  ? 150.0
                             : (veh.kind == PropulsionAudioKind::SurfaceShip) ? 200.0
                                                                              : 110.0;
        double distM = 0.0;
        float gain = 0.0f, pan = 0.0f, airLpf = 1.0f;
        computeSpatialAttenuation(veh.posEcef, input.eyeEcef, input.rightEcef, refDist, distM, gain, pan, airLpf);
        const float doppler = static_cast<float>(
            computeDopplerRatio(veh.posEcef, veh.velEcef, input.eyeEcef, input.eyeVelEcef, cSound));

        // Physical Mach cone sonic boom detection: trigger N-wave shock when supersonic source's
        // Mach cone sweeps past the listener (outside -> inside cone within 12 km).
        if (!paused_ && veh.mach > 1.03 && distM > 8.0 && distM < 12000.0) {
            const double vNorm = std::sqrt(dot3(veh.velEcef, veh.velEcef));
            if (vNorm > 100.0) {
                const double toEye[3] = {
                    (input.eyeEcef[0] - veh.posEcef[0]) / distM,
                    (input.eyeEcef[1] - veh.posEcef[1]) / distM,
                    (input.eyeEcef[2] - veh.posEcef[2]) / distM,
                };
                const double cosAhead = (veh.velEcef[0] * toEye[0] + veh.velEcef[1] * toEye[1] + veh.velEcef[2] * toEye[2]) / vNorm;
                const double coneCos = -std::sqrt(std::max(0.0, 1.0 - 1.0 / (veh.mach * veh.mach)));
                const bool insideCone = (cosAhead < coneCos);
                MachConeTrack* track = nullptr;
                for (auto& mt : machTracks_) {
                    if (mt.slot == veh.slot) {
                        track = &mt;
                        break;
                    }
                }
                if (!track) {
                    machTracks_.push_back(MachConeTrack{veh.slot, insideCone, 0.0});
                } else {
                    if (!track->wasInsideCone && insideCone && track->cooldownS <= 0.0) {
                        const float boomIntensity = static_cast<float>(std::clamp((veh.mach - 0.95) * 1.15, 0.5, 2.2));
                        pushTransientLocked(TransientKind::SonicBoom, veh.posEcef, 0.0, 0.34, 0.88f, boomIntensity, 600.0);
                        track->cooldownS = 3.0;
                    }
                    track->wasInsideCone = insideCone;
                }
            }
        }

        if (gain < 0.008f && !veh.isFocused) continue;
        float prio = gain * (veh.isFocused ? 2.5f : 1.0f);
        if (veh.kind == PropulsionAudioKind::Rocket && veh.totalThrustN > 100.0) prio *= 1.4f;
        candidates.push_back(Scored{&veh, distM, gain, pan, airLpf, doppler, prio});
    }

    std::sort(candidates.begin(), candidates.end(), [](const Scored& a, const Scored& b) {
        return a.priority > b.priority;
    });
    if (candidates.size() > kMaxContinuousVoices) {
        candidates.resize(kMaxContinuousVoices);
    }

    // Preserve oscillator phases for slots that remain active to prevent clicks/pops!
    std::array<ContinuousVoice, kMaxContinuousVoices> nextVoices{};
    int activeCount = 0;
    float focDoppler = 1.0f;
    float focDist = 0.0f;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const Scored& c = candidates[i];
        ContinuousVoice nv{};
        for (const auto& prev : voices_) {
            if (prev.active && prev.slot == c.v->slot) {
                nv.phase1 = prev.phase1;
                nv.phase2 = prev.phase2;
                nv.phase3 = prev.phase3;
                nv.lpfState = prev.lpfState;
                nv.rumbleState = prev.rumbleState;
                break;
            }
        }
        nv.active = true;
        nv.slot = c.v->slot;
        nv.kind = c.v->kind;
        nv.gain = c.gain;
        nv.pan = c.pan;
        nv.doppler = c.doppler;
        nv.airLpfAlpha = c.airLpf;
        nv.throttle = static_cast<float>(std::clamp(c.v->throttle, 0.0, 1.0));
        nv.afterburner = static_cast<float>(std::clamp(c.v->afterburner, 0.0, 1.0));
        nv.engineN2 = static_cast<float>(std::clamp(c.v->engineN2, 0.0, 120.0));
        nv.engineRpm = static_cast<float>(std::clamp(c.v->engineRpm, 0.0, 6000.0));
        nv.thrustNorm = static_cast<float>(std::clamp(c.v->totalThrustN / 60000.0, 0.0, 2.0));
        nv.mach = static_cast<float>(std::clamp(c.v->mach, 0.0, 6.0));
        nv.airspeedMs = static_cast<float>(std::clamp(c.v->airspeedMs, 0.0, 2000.0));
        nextVoices[i] = nv;
        ++activeCount;
        if (c.v->isFocused) {
            focDoppler = c.doppler;
            focDist = static_cast<float>(c.distM);
        }
    }
    voices_ = nextVoices;

    int pendingEv = 0;
    for (const auto& tr : transients_) {
        if (tr.active) ++pendingEv;
    }
    telemetry_.deviceOpen = deviceOpen_.load(std::memory_order_relaxed);
    telemetry_.activeVoices = activeCount;
    telemetry_.pendingDelayedEvents = pendingEv;
    telemetry_.focusedDopplerRatio = focDoppler;
    telemetry_.focusedDistanceM = focDist;
    telemetry_.rwrToneActive = activeSession_ && !paused_ && rwrEnabled_ && rwrSttLock_;
    telemetry_.mawsToneActive = activeSession_ && !paused_ && rwrEnabled_ && mawsWarning_;
    telemetry_.pilotMuffleActive = activeSession_ && !paused_ && (pilotGloc_ || pilotBlackout_ || pilotBloodSupply01_ < 0.70f);
}

float SoundEngine::nextNoise() noexcept {
    // Fast deterministic xorshift32 white noise in [-1, +1].
    std::uint32_t x = noiseState_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    noiseState_ = x;
    return static_cast<float>(static_cast<std::int32_t>(x)) * (1.0f / 2147483648.0f);
}

void SoundEngine::renderBlock(float* interleavedStereo, std::size_t frames) {
    if (!interleavedStereo || frames == 0u) return;
    std::fill_n(interleavedStereo, frames * 2u, 0.0f);

    std::lock_guard<std::mutex> lock(mutex_);
    if (muted_ || paused_ || !activeSession_ || masterVolume_ <= 0.001f) {
        return;
    }

    const float master = masterVolume_;

    for (std::size_t i = 0; i < frames; ++i) {
        float mixL = 0.0f;
        float mixR = 0.0f;

        // 1. Continuous 3-D propulsion & airflow voices (strictly driven by live telemetry)
        for (auto& v : voices_) {
            if (!v.active || v.gain <= 0.001f) continue;

            float sample = 0.0f;
            const float nWhite = nextNoise();
            const double dop = static_cast<double>(v.doppler);

            switch (v.kind) {
            case PropulsionAudioKind::Jet: {
                // Core N2 compressor whine + jet exhaust shear noise + afterburner crackle/rumble.
                const float n2Frac = std::clamp(v.engineN2 > 1.0f ? (v.engineN2 / 100.0f) : (0.45f + 0.55f * v.throttle), 0.15f, 1.10f);
                const double whineHz = (580.0 + 1350.0 * static_cast<double>(n2Frac)) * dop;
                v.phase1 += whineHz * kInvSampleRate;
                if (v.phase1 >= 1.0) v.phase1 -= 1.0;

                // Low-passed jet roar
                const float roarCut = std::clamp(0.03f + 0.09f * n2Frac + 0.08f * v.afterburner, 0.02f, 0.35f);
                v.rumbleState += roarCut * (nWhite - v.rumbleState);

                // Afterburner sub-bass flame instability pulse (~55..110 Hz)
                const double abHz = (68.0 + 38.0 * static_cast<double>(v.afterburner)) * dop;
                v.phase2 += abHz * kInvSampleRate;
                if (v.phase2 >= 1.0) v.phase2 -= 1.0;
                const float abMod = 0.65f + 0.35f * static_cast<float>(std::sin(kTwoPi * v.phase2));

                const float whine = static_cast<float>(std::sin(kTwoPi * v.phase1)) * (0.045f * n2Frac);
                const float exhaust = v.rumbleState * (0.28f * n2Frac + 0.36f * v.afterburner * abMod);
                const float aeroRush = nWhite * std::clamp(v.airspeedMs / 650.0f, 0.0f, 0.14f);
                sample = whine + exhaust + aeroRush;
                break;
            }
            case PropulsionAudioKind::Rocket: {
                // Solid rocket / ramjet roar strictly when motor is burning; faint supersonic air hiss on coast.
                const float burn = std::clamp(v.thrustNorm * 1.8f, 0.0f, 1.0f);
                const float aero = std::clamp(v.airspeedMs / 900.0f, 0.0f, 1.0f);
                v.rumbleState += 0.14f * (nWhite - v.rumbleState);
                const double crackleHz = 115.0 * dop;
                v.phase1 += crackleHz * kInvSampleRate;
                if (v.phase1 >= 1.0) v.phase1 -= 1.0;
                const float rocketRoar = (v.rumbleState * 0.72f + nWhite * 0.25f) *
                                         (0.75f + 0.25f * static_cast<float>(std::sin(kTwoPi * v.phase1))) * burn;
                const float coastHiss = nWhite * 0.09f * aero;
                sample = rocketRoar + coastHiss;
                break;
            }
            case PropulsionAudioKind::Helicopter: {
                // Blade-pass frequency (BPF ~ 16-24 Hz) chopping broadband rotor downwash noise + turbine hum.
                const double bpfHz = std::clamp((v.engineRpm > 50.0f ? (static_cast<double>(v.engineRpm) * 4.0 / 60.0) : 18.5), 10.0, 32.0) * dop;
                v.phase1 += bpfHz * kInvSampleRate;
                if (v.phase1 >= 1.0) v.phase1 -= 1.0;
                const float bladePulse = std::pow(0.5f + 0.5f * static_cast<float>(std::sin(kTwoPi * v.phase1)), 3.0f);
                v.rumbleState += 0.06f * (nWhite - v.rumbleState);
                const double turbHz = 740.0 * dop;
                v.phase2 += turbHz * kInvSampleRate;
                if (v.phase2 >= 1.0) v.phase2 -= 1.0;
                sample = v.rumbleState * (0.22f + 0.52f * bladePulse) +
                         static_cast<float>(std::sin(kTwoPi * v.phase2)) * 0.03f;
                break;
            }
            case PropulsionAudioKind::Propeller: {
                const double propHz = (68.0 + 75.0 * static_cast<double>(v.throttle)) * dop;
                v.phase1 += propHz * kInvSampleRate;
                if (v.phase1 >= 1.0) v.phase1 -= 1.0;
                const float saw = static_cast<float>(2.0 * v.phase1 - 1.0);
                v.rumbleState += 0.08f * (saw + 0.25f * nWhite - v.rumbleState);
                sample = v.rumbleState * (0.18f + 0.24f * v.throttle);
                break;
            }
            case PropulsionAudioKind::SurfaceShip: {
                // Deep gas-turbine / propeller shaft hum + bow wake rush when steaming.
                const float speedFrac = std::clamp(v.airspeedMs / 15.0f, 0.0f, 1.0f);
                const double humHz = (52.0 + 28.0 * static_cast<double>(speedFrac)) * dop;
                v.phase1 += humHz * kInvSampleRate;
                if (v.phase1 >= 1.0) v.phase1 -= 1.0;
                v.rumbleState += 0.025f * (nWhite - v.rumbleState);
                sample = (static_cast<float>(std::sin(kTwoPi * v.phase1)) * 0.10f + v.rumbleState * 0.22f) *
                         (0.25f + 0.75f * speedFrac);
                break;
            }
            case PropulsionAudioKind::Silent:
            default:
                break;
            }

            // Atmospheric distance low-pass filter
            v.lpfState += v.airLpfAlpha * (sample - v.lpfState);
            const float out = v.lpfState * v.gain * 0.55f;
            const float angle = (v.pan + 1.0f) * 0.78539816339f; // [0 .. pi/2]
            mixL += out * std::cos(angle);
            mixR += out * std::sin(angle);
        }

        // 2. Discrete physical transients (with exact speed-of-sound propagation delay!)
        for (auto& tr : transients_) {
            if (!tr.active) continue;
            if (tr.delayRemainingS > 0.0) {
                tr.delayRemainingS -= kInvSampleRate;
                continue;
            }
            tr.elapsedS += kInvSampleRate;
            if (tr.elapsedS >= tr.durationS) {
                tr.active = false;
                continue;
            }
            const double t = tr.elapsedS;
            const double frac = t / tr.durationS;
            const float nWhite = nextNoise();
            float sample = 0.0f;

            switch (tr.kind) {
            case TransientKind::Explosion: {
                // Physical shockwave crack + deep exponentially decaying sub-bass pressure wave + rumble tail.
                const float crack = (t < 0.028) ? (nWhite * static_cast<float>(1.0 - t / 0.028) * 1.15f) : 0.0f;
                const double boomFreq = 46.0 / std::sqrt(static_cast<double>(tr.intensity)) * (1.0 - 0.45 * frac);
                tr.phase += std::max(18.0, boomFreq) * kInvSampleRate;
                const float subBoom = static_cast<float>(std::sin(kTwoPi * tr.phase)) *
                                      static_cast<float>(std::exp(-t * (2.6 / static_cast<double>(tr.intensity))));
                const float tailEnv = static_cast<float>(std::exp(-t * (1.8 / static_cast<double>(tr.intensity))));
                tr.lpfState += std::min(tr.airLpfAlpha, 0.09f) * (nWhite - tr.lpfState);
                sample = (crack * tr.airLpfAlpha + subBoom * 0.65f + tr.lpfState * 1.15f * tailEnv);
                break;
            }
            case TransientKind::SonicBoom: {
                // Classic double N-wave sonic boom (bow shock + tail shock ~85 ms apart).
                auto nWave = [](double tau) -> float {
                    if (tau < 0.0 || tau > 0.065) return 0.0f;
                    const double u = tau / 0.065;
                    return static_cast<float>((1.0 - 2.0 * u) * std::exp(-3.5 * u));
                };
                const float n1 = nWave(t);
                const float n2 = 0.78f * nWave(t - 0.085);
                tr.lpfState += 0.14f * ((n1 + n2) * 0.85f + nWhite * 0.22f * static_cast<float>(1.0 - frac) - tr.lpfState);
                sample = tr.lpfState * 1.25f;
                break;
            }
            case TransientKind::MissileIgnition: {
                const float env = static_cast<float>(std::min(t / 0.03, 1.0) * std::exp(-t * 2.8));
                tr.lpfState += 0.18f * (nWhite - tr.lpfState);
                sample = (tr.lpfState * 0.85f + nWhite * 0.25f) * env;
                break;
            }
            case TransientKind::GunBurst: {
                // ~50 Hz rotary cannon pulse burst (3000-6000 rpm GAU-8 / M61)
                tr.phase += 58.0 * kInvSampleRate;
                const float pulse = (std::fmod(tr.phase, 1.0) < 0.35) ? 1.0f : 0.15f;
                const float env = static_cast<float>(1.0 - frac);
                tr.lpfState += 0.25f * (nWhite - tr.lpfState);
                sample = (tr.lpfState * 0.75f + static_cast<float>(std::sin(kTwoPi * tr.phase * 2.0)) * 0.25f) * pulse * env;
                break;
            }
            case TransientKind::CountermeasurePop: {
                const float env = static_cast<float>(std::exp(-t * 28.0));
                sample = nWhite * env * 0.75f;
                break;
            }
            case TransientKind::CatapultStroke: {
                // Rising steam/EMALS shuttle sweep + pneumatic hiss
                const double sweepHz = 110.0 + 340.0 * frac;
                tr.phase += sweepHz * kInvSampleRate;
                const float env = static_cast<float>(std::sin(3.14159265 * frac));
                tr.lpfState += 0.12f * (nWhite - tr.lpfState);
                sample = (tr.lpfState * 0.75f + static_cast<float>(std::sin(kTwoPi * tr.phase)) * 0.20f) * env;
                break;
            }
            case TransientKind::ArrestingSnap: {
                // High-tension metallic wire twang + deck thump
                const double twangHz = 260.0 * (1.0 - 0.55 * frac);
                tr.phase += twangHz * kInvSampleRate;
                const float env = static_cast<float>(std::exp(-t * 6.5));
                sample = (static_cast<float>(std::sin(kTwoPi * tr.phase)) * 0.55f +
                          static_cast<float>(std::sin(kTwoPi * tr.phase * 2.7)) * 0.22f +
                          nWhite * 0.25f * static_cast<float>(std::exp(-t * 25.0))) * env;
                break;
            }
            }

            const float out = sample * tr.gain * 0.70f;
            const float angle = (tr.pan + 1.0f) * 0.78539816339f;
            mixL += out * std::cos(angle);
            mixR += out * std::sin(angle);
        }

        // 3. Cockpit / Focused-Entity RWR Lock & MAWS Warning Audio (centered stereo, strictly wire-driven!)
        if (rwrEnabled_) {
            if (mawsWarning_) {
                mawsGateTime_ += kInvSampleRate;
                const bool highTone = (std::fmod(mawsGateTime_, 0.18) < 0.09);
                const double fHz = highTone ? 1280.0 : 880.0;
                mawsPhase_ += fHz * kInvSampleRate;
                if (mawsPhase_ >= 1.0) mawsPhase_ -= 1.0;
                const float tone = static_cast<float>(std::sin(kTwoPi * mawsPhase_)) * 0.14f;
                mixL += tone;
                mixR += tone;
            } else if (rwrSttLock_) {
                rwrGateTime_ += kInvSampleRate;
                const bool gateOn = (std::fmod(rwrGateTime_, 0.22) < 0.11);
                if (gateOn) {
                    rwrPhase_ += 940.0 * kInvSampleRate;
                    if (rwrPhase_ >= 1.0) rwrPhase_ -= 1.0;
                    const float tone = static_cast<float>(std::sin(kTwoPi * rwrPhase_)) * 0.11f;
                    mixL += tone;
                    mixR += tone;
                }
            }
        }

        // 4. Simulation-driven physiological auditory tunnel/muffle during severe G-induced hypoperfusion / G-LOC
        // Smooth per-sample envelope (tau ~ 20 ms, ~960 samples @ 48 kHz) eliminates clicks/pops across thresholds or camera focus switches.
        const float targetStress = pilotGloc_
            ? 1.0f
            : ((pilotBlackout_ || pilotBloodSupply01_ < 0.70f)
                   ? std::clamp((0.70f - pilotBloodSupply01_) / 0.55f, pilotBlackout_ ? 0.65f : 0.0f, 0.92f)
                   : 0.0f);
        constexpr float kStressAlpha = 0.00104f; // 1 - exp(-1 / (48000 * 0.02))
        pilotStressSmoothed_ += kStressAlpha * (targetStress - pilotStressSmoothed_);
        if (pilotStressSmoothed_ > 0.002f) {
            const float stress = pilotStressSmoothed_;
            const float muffleAlpha = std::clamp(1.0f - 0.94f * stress, 0.045f, 1.0f);
            pilotMuffleL_ += muffleAlpha * (mixL - pilotMuffleL_);
            pilotMuffleR_ += muffleAlpha * (mixR - pilotMuffleR_);
            const float atten = 1.0f - 0.55f * stress;
            mixL = pilotMuffleL_ * atten;
            mixR = pilotMuffleR_ * atten;
            if (stress > 0.45f) {
                pilotTinnitusPhase_ += 3420.0 * kInvSampleRate;
                if (pilotTinnitusPhase_ >= 1.0) pilotTinnitusPhase_ -= 1.0;
                const float ringEnv = std::clamp((stress - 0.45f) / 0.55f, 0.0f, 1.0f);
                const float ring = static_cast<float>(std::sin(kTwoPi * pilotTinnitusPhase_)) * 0.0055f * ringEnv;
                mixL += ring;
                mixR += ring;
            }
        } else {
            pilotMuffleL_ = mixL;
            pilotMuffleR_ = mixR;
        }

        // DC blocker + smooth soft clip + master gain
        const float inL = mixL * master;
        const float inR = mixR * master;
        const float dcL = inL - masterPrevInL_ + 0.995f * masterPrevOutL_;
        const float dcR = inR - masterPrevInR_ + 0.995f * masterPrevOutR_;
        masterPrevInL_ = inL;
        masterPrevOutL_ = dcL;
        masterPrevInR_ = inR;
        masterPrevOutR_ = dcR;

        interleavedStereo[2u * i] = softClip(dcL);
        interleavedStereo[2u * i + 1u] = softClip(dcR);
    }
}

AcousticTelemetry SoundEngine::telemetry() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    AcousticTelemetry out = telemetry_;
    out.deviceOpen = deviceOpen_.load(std::memory_order_relaxed);
    return out;
}

void SoundEngine::audioWorkerLoop() {
#ifdef _WIN32
    constexpr std::size_t kBlockFrames = 1024; // ~21.3 ms @ 48 kHz
    constexpr std::size_t kBufferCount = 4;

    WAVEFORMATEX wf{};
    wf.wFormatTag = WAVE_FORMAT_PCM;
    wf.nChannels = 2;
    wf.nSamplesPerSec = static_cast<DWORD>(kAudioSampleRate);
    wf.wBitsPerSample = 16;
    wf.nBlockAlign = static_cast<WORD>((wf.nChannels * wf.wBitsPerSample) / 8);
    wf.nAvgBytesPerSec = wf.nSamplesPerSec * wf.nBlockAlign;

    HANDLE doneEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (!doneEvent) {
        deviceOpen_.store(false, std::memory_order_relaxed);
        return;
    }

    HWAVEOUT hOut = nullptr;
    const MMRESULT mm = waveOutOpen(&hOut, WAVE_MAPPER, &wf,
                                    reinterpret_cast<DWORD_PTR>(doneEvent), 0, CALLBACK_EVENT);
    if (mm != MMSYSERR_NOERROR || !hOut) {
        LOG_WARN("audio") << "waveOutOpen failed (mmresult=" << mm << "); continuing silently";
        CloseHandle(doneEvent);
        deviceOpen_.store(false, std::memory_order_relaxed);
        return;
    }

    deviceOpen_.store(true, std::memory_order_relaxed);
    LOG_INFO("audio") << "native 3-D acoustic engine opened (48 kHz stereo PCM, 4x1024 blocks)";

    std::array<std::vector<std::int16_t>, kBufferCount> pcmBufs;
    std::array<WAVEHDR, kBufferCount> headers{};
    std::vector<float> floatBuf(kBlockFrames * 2u, 0.0f);

    for (std::size_t b = 0; b < kBufferCount; ++b) {
        pcmBufs[b].assign(kBlockFrames * 2u, 0);
        headers[b].lpData = reinterpret_cast<LPSTR>(pcmBufs[b].data());
        headers[b].dwBufferLength = static_cast<DWORD>(pcmBufs[b].size() * sizeof(std::int16_t));
        headers[b].dwFlags = 0;
        waveOutPrepareHeader(hOut, &headers[b], sizeof(WAVEHDR));
        waveOutWrite(hOut, &headers[b], sizeof(WAVEHDR));
    }

    while (running_.load(std::memory_order_acquire)) {
        WaitForSingleObject(doneEvent, 30);
        if (!running_.load(std::memory_order_acquire)) break;

        for (std::size_t b = 0; b < kBufferCount; ++b) {
            if ((headers[b].dwFlags & WHDR_DONE) == 0u) continue;
            renderBlock(floatBuf.data(), kBlockFrames);
            auto& dst = pcmBufs[b];
            for (std::size_t s = 0; s < dst.size(); ++s) {
                const float clamped = std::clamp(floatBuf[s], -1.0f, 1.0f);
                dst[s] = static_cast<std::int16_t>(std::lrintf(clamped * 32767.0f));
            }
            waveOutWrite(hOut, &headers[b], sizeof(WAVEHDR));
        }
    }

    waveOutReset(hOut);
    for (std::size_t b = 0; b < kBufferCount; ++b) {
        waveOutUnprepareHeader(hOut, &headers[b], sizeof(WAVEHDR));
    }
    waveOutClose(hOut);
    CloseHandle(doneEvent);
    deviceOpen_.store(false, std::memory_order_relaxed);
#endif
}

} // namespace fsim::audio
