#include "simulation/mission_systems/ea/Dircm.h"
#include "simulation/mission_systems/optical/OpticalSensor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace fsim::ms::ea {

namespace {

constexpr double kPi = geom::kPi;
constexpr double kDeg = kPi / 180.0;
constexpr std::size_t kMaxTurrets = 4u;

bool isDircmCard(const Card& card) noexcept {
    return card.value("is_dircm", 0.0) > 0.5;
}

class Dircm final : public Model {
public:
    Dircm(const Card& card, std::uint16_t count)
        : turrets_(std::clamp<std::uint16_t>(count, 1, static_cast<std::uint16_t>(kMaxTurrets))),
          laserPowerW_(card.value("laser_power_w", 8.0)),
          lowUm_(card.value("wavelength_low_um", 3.7)),
          highUm_(card.value("wavelength_high_um", 4.6)),
          halfDivRad_(0.5 * card.value("beam_divergence_mrad", 2.5) * 1e-3),
          modulationHz_(card.value("modulation_hz", 115.0)),
          slewRateRadS_(card.value("slew_rate_deg_s", 120.0) * kDeg),
          lockTimeS_(card.value("lock_time_s", 0.35)),
          maxRangeM_(card.value("max_range_m", 12000.0)),
          elMinRad_(card.value("for_el_min_deg", -85.0) * kDeg),
          elMaxRad_(card.value("for_el_max_deg", turrets_ >= 2 ? 75.0 : 35.0) * kDeg),
          fineTrackFovRad_(card.value("fine_track_fov_deg", 3.0) * kDeg) {}

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Jam) return Reason::InvalidParameter;
        if (std::isfinite(task.durationS) && !(task.durationS > 0.0)) return Reason::InvalidParameter;
        // Reject explicit RF frequency commands on an optical DIRCM turret.
        if (std::isfinite(task.frequencyHz)) return Reason::InvalidParameter;
        taskActive_ = true;
        finished_ = Reason::None;
        startS_ = now;
        lastS_ = now;
        durationS_ = std::isfinite(task.durationS) ? task.durationS : std::numeric_limits<double>::quiet_NaN();
        followContact_ = task.contact;
        contactAcquired_ = (task.contact == 0);
        if (task.contact == 0) {
            cmdAzRad_ = std::isfinite(task.azimuthCentreRad) ? std::remainder(task.azimuthCentreRad, 2.0 * kPi) : 0.0;
            cmdElRad_ = std::isfinite(task.elevationCentreRad) ? std::clamp(task.elevationCentreRad, elMinRad_, elMaxRad_) : 0.0;
        }
        return Reason::None;
    }

    void stop(double) override {
        taskActive_ = false;
        followContact_ = 0;
        contactAcquired_ = false;
        finished_ = Reason::None;
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (!taskActive_ || !std::isfinite(durationS_) || durationS_ <= 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return std::clamp(100.0 * (lastS_ - startS_) / durationS_, 0.0, 100.0);
    }

    std::uint64_t follows() const override { return taskActive_ ? followContact_ : 0; }

    void followed(const Contact* held) override {
        if (!taskActive_ || followContact_ == 0) return;
        if (!held) {
            taskActive_ = false;
            contactAcquired_ = false;
            finished_ = Reason::ContactLost;
            return;
        }
        if (held->kind != ContactKind::Infrared) {
            taskActive_ = false;
            contactAcquired_ = false;
            finished_ = Reason::InvalidParameter;
            return;
        }
        cmdAzRad_ = std::remainder(held->azimuthRad, 2.0 * kPi);
        cmdElRad_ = std::clamp(held->elevationRad, elMinRad_, elMaxRad_);
        cuedTarget_ = held->truth;
        contactAcquired_ = true;
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng&) override {
        if (own.crashed || own.diverged) {
            idle(now);
            return;
        }
        const double dt = (hasStepped_ && now > lastS_) ? std::min(now - lastS_, 1.0) : 0.0;
        hasStepped_ = true;
        lastS_ = now;
        lastOwn_ = own;
        haveOwn_ = true;

        if (taskActive_ && std::isfinite(durationS_) && now - startS_ + 1e-9 >= durationS_) {
            taskActive_ = false;
            finished_ = Reason::GoalReached;
        }

        const double cLat = std::cos(own.latitudeRad), sLat = std::sin(own.latitudeRad);
        const double cLon = std::cos(own.longitudeRad), sLon = std::sin(own.longitudeRad);
        const double sensorUp[3] = {cLat * cLon, cLat * sLon, sLat};
        anySolarBlinded_ = false;

        // Gather all closing or burning incoming missiles within field of regard and optical LOS,
        // sorted nearest-first so multi-turret LAIRCM fits (e.g. KC-46A/C-17A/E-7A) engage up to
        // `turrets_` distinct threats simultaneously.
        struct Threat {
            std::uint32_t id = 0;
            double rangeM = 0.0;
            double azRad = 0.0;
            double elRad = 0.0;
        };
        constexpr std::size_t kMaxThreats = 64u;
        std::array<Threat, kMaxThreats> threats{};
        std::size_t threatCount = 0;
        auto threatBefore = [](const Threat& a, const Threat& b) noexcept {
            return (a.rangeM != b.rangeM) ? (a.rangeM < b.rangeM) : (a.id < b.id);
        };
        {
            constexpr std::size_t kMax = 512;
            std::uint32_t ids[kMax];
            const sim::VehicleState* states[kMax];
            const std::size_t n = scene.targets(ids, states, kMax);
            double vOwn[3];
            geom::velocityEcef(own, vOwn);
            const std::uint32_t ownId = scene.ownEntity();
            for (std::size_t k = 0; k < n; ++k) {
                const std::uint32_t id = ids[k];
                if (id >= kDecoyIds || scene.role(id) != Role::Weapon) continue;
                if (ownId != 0u && scene.launcher(id) == ownId) continue; // Never auto-track or jam own-ship launched missiles
                const sim::VehicleState& t = *states[k];
                if (t.crashed || t.diverged) continue;
                double los[3];
                const double range = geom::lineOfSight(own, t.positionEcef, los);
                if (!(range > 20.0) || range > maxRangeM_) continue;
                double vTgt[3];
                geom::velocityEcef(t, vTgt);
                const double closingMs = -((vTgt[0] - vOwn[0]) * los[0] +
                                           (vTgt[1] - vOwn[1]) * los[1] +
                                           (vTgt[2] - vOwn[2]) * los[2]);
                const bool burning = scene.weaponBurning(id);
                // Match MAWS/EO-DAS missile-threat kinematics (OpticalSensor.cpp): ignore burning missiles
                // actively receding away from ownship (closingMs < -25 m/s) as well as non-burning non-closing
                // coasting weapons so turrets are never wasted on departing or third-party outbound shots.
                if (burning ? (closingMs < -25.0) : (closingMs < 35.0)) continue;
                if (scene.masked(id, range)) continue;
                // Opaque cloud deck / heavy rain blocks MWIR fine-track camera acquisition and laser handover
                const double weatherTau = optical::weatherOpticalTransmittance(
                    range, own.altitudeMslM, t.altitudeMslM, scene.environment(), lowUm_, highUm_);
                if (weatherTau < 0.05) continue;
                // MWIR fine-track camera solar exclusion blinding (AAQ-24 LAIRCM / CIRCM ~6-7 deg solar cone):
                // exact 0-ULP no-op when epochUtcSeconds <= 0, night, or overcast cloud blocks the Sun.
                const double solarGlare = optical::solarGlareNoiseFactor(
                    los, sensorUp, own.altitudeMslM, lowUm_, highUm_, scene.environment(), now);
                if (solarGlare > 20.0) {
                    anySolarBlinded_ = true;
                    continue;
                }
                double body[3];
                geom::toBody(own, los, body);
                double az = 0.0, el = 0.0;
                geom::angles(body, az, el);
                if (el < elMinRad_ || el > elMaxRad_) continue;
                const Threat cand{id, range, az, el};
                if (threatCount < kMaxThreats) {
                    threats[threatCount++] = cand;
                } else {
                    auto worst = std::max_element(threats.begin(), threats.end(), threatBefore);
                    if (threatBefore(cand, *worst)) *worst = cand;
                }
            }
            std::sort(threats.begin(), threats.begin() + static_cast<std::ptrdiff_t>(threatCount), threatBefore);
        }

        // Assign distinct goals to each turret head (preserve existing turret-to-threat stickiness to avoid thrashing).
        std::array<bool, kMaxTurrets> hasGoal{};
        std::array<double, kMaxTurrets> goalAz{};
        std::array<double, kMaxTurrets> goalEl{};
        std::array<std::uint32_t, kMaxTurrets> goalTarget{};
        std::array<bool, kMaxTurrets> reservedTurret{};
        std::array<std::uint32_t, kMaxTurrets> claimedTargets{};
        std::size_t claimedCount = 0;
        auto isClaimed = [&](std::uint32_t id) noexcept {
            for (std::size_t i = 0; i < claimedCount; ++i)
                if (claimedTargets[i] == id) return true;
            return false;
        };

        // Turret 0 serves any explicit cued or sector task first.
        if (taskActive_ && contactAcquired_) {
            hasGoal[0] = true;
            goalAz[0] = cmdAzRad_;
            goalEl[0] = cmdElRad_;
            goalTarget[0] = cuedTarget_;
            reservedTurret[0] = true;
            if (cuedTarget_ != 0 && claimedCount < kMaxTurrets) claimedTargets[claimedCount++] = cuedTarget_;
        }

        // Multi-turret fits preserve existing turret-to-threat stickiness to avoid thrashing between simultaneous threats;
        // single-turret fits always track the nearest valid threat so closer pop-up missiles take immediate priority.
        if (turrets_ > 1u) {
            for (std::size_t ti = 0; ti < turrets_; ++ti) {
                if (reservedTurret[ti] || heads_[ti].trackedTarget == 0) continue;
                const Threat* found = nullptr;
                for (std::size_t k = 0; k < threatCount; ++k) {
                    if (threats[k].id == heads_[ti].trackedTarget) {
                        found = &threats[k];
                        break;
                    }
                }
                if (found && !isClaimed(found->id)) {
                    hasGoal[ti] = true;
                    goalAz[ti] = found->azRad;
                    goalEl[ti] = found->elRad;
                    goalTarget[ti] = found->id;
                    reservedTurret[ti] = true;
                    if (claimedCount < kMaxTurrets) claimedTargets[claimedCount++] = found->id;
                }
            }
        }

        // Assign remaining nearest unclaimed threats to any free turrets.
        for (std::size_t k = 0; k < threatCount; ++k) {
            const Threat& th = threats[k];
            if (isClaimed(th.id)) continue;
            for (std::size_t ti = 0; ti < turrets_; ++ti) {
                if (reservedTurret[ti]) continue;
                hasGoal[ti] = true;
                goalAz[ti] = th.azRad;
                goalEl[ti] = th.elRad;
                goalTarget[ti] = th.id;
                reservedTurret[ti] = true;
                if (claimedCount < kMaxTurrets) claimedTargets[claimedCount++] = th.id;
                break;
            }
        }

        // Step finite-rate spherical great-circle servo slew (SLERP on S^2), exact spherical fine-track
        // FOV gating (avoiding nadir/zenith cos(el) azimuth distortion), acquisition lock latency,
        // MWIR solar exclusion check on cued lines of sight, and QCL/DPSS laser thermal duty-cycle.
        const double ambK = optical::isaTemperatureK(own.altitudeMslM, scene.environment().temperatureSeaLevelK);
        const double airspeedMs = std::max(0.0, std::isfinite(own.airspeedTrueMs) ? own.airspeedTrueMs : 0.0);
        const double rhoRatio = std::clamp(std::exp(-std::max(own.altitudeMslM, 0.0) / 8500.0), 0.05, 1.2);
        const double pNom = std::max(laserPowerW_, 1.0);
        // QCL/DPSS MWIR head thermal node: ~14% wall-plug efficiency (~6x waste heat), Hilpert forced-convection
        // cooling scaled by (rho*V)^0.6, derating from 100% to 60% over 345..360 K and thermal lockout at 360 K (recovery at 338 K).
        constexpr double kDerateK = 345.0;
        constexpr double kLockoutK = 360.0;
        constexpr double kRecoverK = 338.0;
        const double cThJK = 3.2 * pNom;
        const double hCoolWK = (0.015 + 0.028 * std::pow(rhoRatio * std::clamp(airspeedMs / 150.0, 0.05, 3.0), 0.6)) * pNom;

        auto azElToDir = [](double az, double el, double out[3]) noexcept {
            const double ce = std::cos(el);
            out[0] = ce * std::cos(az);
            out[1] = ce * std::sin(az);
            out[2] = -std::sin(el);
        };
        for (std::size_t ti = 0; ti < turrets_; ++ti) {
            TurretHead& h = heads_[ti];
            if (!h.tempInitialized) {
                h.laserTempK = ambK;
                h.tempInitialized = true;
            }
            h.solarBlinded = false;

            // Advance head thermal dissipation from previous lasing state before evaluating lockout/derate.
            if (dt > 0.0) {
                const double wasteW = h.lasing ? (6.0 * h.instantaneousPowerW) : 0.0;
                const double coolW = hCoolWK * (h.laserTempK - ambK);
                h.laserTempK = std::clamp(h.laserTempK + ((wasteW - coolW) / cThJK) * dt, 180.0, 420.0);
            }
            if (!h.thermalLockout && h.laserTempK >= kLockoutK) {
                h.thermalLockout = true;
            } else if (h.thermalLockout && h.laserTempK <= kRecoverK) {
                h.thermalLockout = false;
            }
            const double thermalPowerScale =
                h.thermalLockout ? 0.0
                                 : ((h.laserTempK <= kDerateK)
                                        ? 1.0
                                        : std::clamp(1.0 - 0.40 * (h.laserTempK - kDerateK) / (kLockoutK - kDerateK), 0.60, 1.0));
            h.thermalThrottled = h.thermalLockout || (thermalPowerScale < 0.999);

            if (!hasGoal[ti]) {
                h.lasing = false;
                h.trackedTarget = 0;
                h.lockAccumS = 0.0;
                h.instantaneousPowerW = 0.0;
                continue;
            }
            if (goalTarget[ti] != h.trackedTarget && goalTarget[ti] != 0) {
                // New threat handover requires fresh fine-track acquisition lock.
                h.lockAccumS = 0.0;
                h.trackedTarget = goalTarget[ti];
            } else if (goalTarget[ti] == 0) {
                h.trackedTarget = 0;
            }

            const double maxStep = (dt > 0.0) ? (slewRateRadS_ * dt) : 0.0;
            const double clampedGoalEl = std::clamp(goalEl[ti], elMinRad_, elMaxRad_);
            double curDir[3], goalDir[3];
            azElToDir(h.azRad, h.elRad, curDir);
            azElToDir(goalAz[ti], clampedGoalEl, goalDir);
            const double err = std::acos(std::clamp(geom::dot3(curDir, goalDir), -1.0, 1.0));
            if (err <= maxStep || err <= 1e-9) {
                h.azRad = std::remainder(goalAz[ti], 2.0 * kPi);
                h.elRad = clampedGoalEl;
            } else if (maxStep > 0.0) {
                const double sinErr = std::sin(err);
                double nextDir[3];
                if (sinErr > 1e-6) {
                    const double frac = maxStep / err;
                    const double w0 = std::sin((1.0 - frac) * err) / sinErr;
                    const double w1 = std::sin(frac * err) / sinErr;
                    for (int c = 0; c < 3; ++c) nextDir[c] = w0 * curDir[c] + w1 * goalDir[c];
                } else {
                    // Antipodal (~180 deg) target: rotate along an orthogonal tangent vector toward goal elevation.
                    const double midAz = std::remainder(h.azRad + 0.5 * kPi, 2.0 * kPi);
                    double refDir[3];
                    azElToDir(midAz, std::clamp(0.5 * (h.elRad + clampedGoalEl), elMinRad_, elMaxRad_), refDir);
                    const double d = geom::dot3(curDir, refDir);
                    double ortho[3] = {refDir[0] - d * curDir[0], refDir[1] - d * curDir[1], refDir[2] - d * curDir[2]};
                    const double on = geom::norm3(ortho);
                    if (on > 1e-9) {
                        const double w0 = std::cos(maxStep), w1 = std::sin(maxStep) / on;
                        for (int c = 0; c < 3; ++c) nextDir[c] = w0 * curDir[c] + w1 * ortho[c];
                    } else {
                        for (int c = 0; c < 3; ++c) nextDir[c] = curDir[c];
                    }
                }
                double nextAz = h.azRad, nextEl = h.elRad;
                geom::angles(nextDir, nextAz, nextEl);
                h.azRad = std::remainder(nextAz, 2.0 * kPi);
                h.elRad = std::clamp(nextEl, elMinRad_, elMaxRad_);
            }

            double postDir[3];
            azElToDir(h.azRad, h.elRad, postDir);
            const double postErr = std::acos(std::clamp(geom::dot3(postDir, goalDir), -1.0, 1.0));
            // Check solar blinding along the live turret aim direction (protects cued/sector tasks too).
            double aimEcef[3];
            geom::toEcef(own, postDir, aimEcef);
            const double aimN = geom::norm3(aimEcef);
            if (aimN > 1e-9) {
                for (double& c : aimEcef) c /= aimN;
                const double aimSolar = optical::solarGlareNoiseFactor(
                    aimEcef, sensorUp, own.altitudeMslM, lowUm_, highUm_, scene.environment(), now);
                if (aimSolar > 20.0) {
                    h.solarBlinded = true;
                    anySolarBlinded_ = true;
                }
            }
            if (!h.solarBlinded && !h.thermalLockout && postErr <= fineTrackFovRad_) {
                h.lockAccumS = std::min(lockTimeS_ + 1.0, h.lockAccumS + dt);
                h.lasing = (h.lockAccumS + 1e-9 >= lockTimeS_);
            } else {
                h.lockAccumS = 0.0;
                h.lasing = false;
            }

            // Modulated MWIR jam-code waveform (average power = laserPowerW_ * thermalPowerScale, phase-offset per turret).
            const double mod = 0.25 + 0.75 * (1.0 + std::sin(2.0 * kPi * modulationHz_ * now + static_cast<double>(ti) * 1.1));
            h.instantaneousPowerW = h.lasing ? (laserPowerW_ * thermalPowerScale * mod) : 0.0;
        }
    }

    void idle(double now) override {
        stop(now);
        for (TurretHead& h : heads_) {
            h.lasing = false;
            h.trackedTarget = 0;
            h.lockAccumS = 0.0;
            h.instantaneousPowerW = 0.0;
            h.tempInitialized = false;
            h.thermalLockout = false;
            h.thermalThrottled = false;
            h.solarBlinded = false;
        }
        anySolarBlinded_ = false;
        haveOwn_ = false;
    }

    bool dircmBeam(DircmBeam& out) const override {
        for (std::size_t ti = 0; ti < turrets_; ++ti) {
            if (fillBeam(heads_[ti], out)) return true;
        }
        return false;
    }

    void dircmBeams(std::vector<DircmBeam>& out) const override {
        for (std::size_t ti = 0; ti < turrets_; ++ti) {
            DircmBeam b;
            if (fillBeam(heads_[ti], b)) out.push_back(b);
        }
    }

    void report(std::vector<PayloadValue>& out) const override {
        std::size_t primary = 0;
        int activeTurrets = 0;
        double totalPowerW = 0.0;
        double maxTempK = 0.0;
        bool anyThrottled = false;
        bool anyLockout = false;
        for (std::size_t ti = 0; ti < turrets_; ++ti) {
            maxTempK = std::max(maxTempK, heads_[ti].laserTempK);
            anyThrottled = anyThrottled || heads_[ti].thermalThrottled;
            anyLockout = anyLockout || heads_[ti].thermalLockout;
            if (heads_[ti].lasing) {
                if (activeTurrets == 0) primary = ti;
                ++activeTurrets;
                totalPowerW += heads_[ti].instantaneousPowerW;
            }
        }
        const TurretHead& h = heads_[primary];
        out.push_back({"active", haveOwn_ ? 1.0 : 0.0, ""});
        out.push_back({"lasing", activeTurrets > 0 ? 1.0 : 0.0, ""});
        out.push_back({"active_turrets", static_cast<double>(activeTurrets), ""});
        out.push_back({"turrets", static_cast<double>(turrets_), ""});
        out.push_back({"power", totalPowerW, "W"});
        out.push_back({"wavelength_low", lowUm_, "um"});
        out.push_back({"wavelength_high", highUm_, "um"});
        out.push_back({"beam_divergence", 2.0 * halfDivRad_ * 1e3, "mrad"});
        out.push_back({"azimuth", h.azRad / kDeg, "deg"});
        out.push_back({"elevation", h.elRad / kDeg, "deg"});
        out.push_back({"tracked_threat", static_cast<double>(h.trackedTarget), ""});
        out.push_back({"laser_temp_k", maxTempK, "K"});
        out.push_back({"thermal_throttled", anyThrottled ? 1.0 : 0.0, ""});
        out.push_back({"thermal_lockout", anyLockout ? 1.0 : 0.0, ""});
        out.push_back({"solar_blinded", anySolarBlinded_ ? 1.0 : 0.0, ""});
    }

private:
    struct TurretHead {
        bool lasing = false;
        std::uint32_t trackedTarget = 0;
        double azRad = 0.0;
        double elRad = 0.0;
        double lockAccumS = 0.0;
        double instantaneousPowerW = 0.0;
        double laserTempK = 288.15;
        bool tempInitialized = false;
        bool thermalThrottled = false;
        bool thermalLockout = false;
        bool solarBlinded = false;
    };

    bool fillBeam(const TurretHead& h, DircmBeam& out) const noexcept {
        if (!h.lasing || !haveOwn_ || !(h.instantaneousPowerW > 0.0)) return false;
        std::copy_n(lastOwn_.positionEcef, 3, out.originEcef);
        geom::velocityEcef(lastOwn_, out.velocityEcef);
        const double cb = std::cos(h.elRad);
        const double bodyDir[3] = {cb * std::cos(h.azRad), cb * std::sin(h.azRad), -std::sin(h.elRad)};
        geom::toEcef(lastOwn_, bodyDir, out.aimDirEcef);
        const double n = geom::norm3(out.aimDirEcef);
        if (!(n > 1e-9)) return false;
        for (double& c : out.aimDirEcef) c /= n;
        out.powerW = h.instantaneousPowerW;
        out.halfDivergenceRad = halfDivRad_;
        out.lowUm = lowUm_;
        out.highUm = highUm_;
        out.maxRangeM = maxRangeM_;
        out.target = h.trackedTarget;
        return true;
    }

    std::uint16_t turrets_ = 1;
    double laserPowerW_ = 8.0;
    double lowUm_ = 3.7;
    double highUm_ = 4.6;
    double halfDivRad_ = 0.00125;
    double modulationHz_ = 115.0;
    double slewRateRadS_ = 120.0 * kDeg;
    double lockTimeS_ = 0.35;
    double maxRangeM_ = 12000.0;
    double elMinRad_ = -85.0 * kDeg;
    double elMaxRad_ = 35.0 * kDeg;
    double fineTrackFovRad_ = 3.0 * kDeg;

    bool taskActive_ = false;
    bool contactAcquired_ = false;
    bool hasStepped_ = false;
    bool haveOwn_ = false;
    bool anySolarBlinded_ = false;
    Reason finished_ = Reason::None;
    double startS_ = 0.0;
    double lastS_ = 0.0;
    double durationS_ = std::numeric_limits<double>::quiet_NaN();
    std::uint64_t followContact_ = 0;
    std::uint32_t cuedTarget_ = 0;
    double cmdAzRad_ = 0.0;
    double cmdElRad_ = 0.0;
    std::array<TurretHead, kMaxTurrets> heads_{};
    sim::VehicleState lastOwn_{};
};

} // namespace

std::unique_ptr<Model> makeDircm(const Card& card, std::uint16_t count) {
    if (!isDircmCard(card)) return nullptr;
    return std::make_unique<Dircm>(card, count);
}

} // namespace fsim::ms::ea
