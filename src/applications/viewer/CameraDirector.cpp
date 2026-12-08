#include "applications/viewer/CameraDirector.h"

#include "foundation/core/Log.h"
#include "foundation/transport/WorldMirror.h"
#include "visualization/scene/WeaponFollowPolicy.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace fsim::app {

CameraDirector::CameraDirector(CameraDirectorConfig config)
    : config_(config),
      followPending_(config.initialFollowSlot > 0),
      autoFollowSeenVehicleId_(std::max<std::size_t>(1, config.capacity), 0u),
      lastLivePosEcef_(std::max<std::size_t>(1, config.capacity), vsg::dvec3(0.0, 0.0, 0.0)),
      hasLastLivePos_(std::max<std::size_t>(1, config.capacity), 0u) {}

void CameraDirector::recordDetonation(const ipc::EngagementEvent& event) {
    if (event.kind != static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) || !(event.amountKg > 0.0)) {
        return;
    }
    if (!isValidEcefPosition(event.positionEcef)) return;
    recentDetonations_.push_back(RecentDetonation{
        event.slot,
        event.simTime,
        vsg::dvec3(event.positionEcef[0], event.positionEcef[1], event.positionEcef[2]),
        event.amountKg,
    });
    if (recentDetonations_.size() > 16u) {
        recentDetonations_.erase(recentDetonations_.begin());
    }
}

void CameraDirector::reset(SessionResetReason reason) {
    hadFollowedVehicle_ = false;
    cameraHeldAfterDeath_ = false;
    deathGlideActive_ = false;
    deathGlideSawDebris_ = false;
    lastFollowedWasRocket_ = false;
    closeInPending_ = false;
    prevCameraTargetSlot_ = -1;
    prevCameraTargetId_ = 0;
    lastSelectedSlot_ = -1;
    lastFollowedVehicleId_ = 0;
    strikeSelected_ = -1;
    focusDeferFrames_ = 0;
    if (reason == SessionResetReason::Initial) {
        suppressInitialFocus_ = false;
    }
    autoFollowPrimed_ = false;
    autoFollowDeferFrames_ = 0;
    lastLiveVelEcef_ = vsg::dvec3(0.0, 0.0, 0.0);
    deathClockS_ = 0.0;
    lastGlideClockS_ = 0.0;
    std::fill(autoFollowSeenVehicleId_.begin(), autoFollowSeenVehicleId_.end(), 0u);
    std::fill(hasLastLivePos_.begin(), hasLastLivePos_.end(), 0u);
    std::fill(lastLivePosEcef_.begin(), lastLivePosEcef_.end(), vsg::dvec3(0.0, 0.0, 0.0));
    recentDetonations_.clear();
    if (reason == SessionResetReason::Initial || reason == SessionResetReason::WorldAttach) {
        followPending_ = (config_.initialFollowSlot > 0);
    }
}

const CameraDirector::RecentDetonation* CameraDirector::findRecentDetonation(
    int slot, double clockS, const vsg::dvec3* refPos) const noexcept {
    for (auto it = recentDetonations_.rbegin(); it != recentDetonations_.rend(); ++it) {
        if (slot >= 0 && it->slot == static_cast<std::uint32_t>(slot) && std::abs(it->simTime - clockS) <= 2.5) {
            return &(*it);
        }
    }
    if (refPos) {
        const RecentDetonation* best = nullptr;
        double bestD2 = 800.0 * 800.0;
        for (auto it = recentDetonations_.rbegin(); it != recentDetonations_.rend(); ++it) {
            if (std::abs(it->simTime - clockS) > 2.5) continue;
            const double d2 = vsg::length2(it->posEcef - *refPos);
            if (d2 <= bestD2) {
                bestD2 = d2;
                best = &(*it);
            }
        }
        return best;
    }
    return nullptr;
}

void CameraDirector::updateKnownPositions(const SessionFrame& frame) {
    if (!frame.alive) return;
    const auto& alive = *frame.alive;
    const std::size_t nSlots = std::min(config_.capacity, alive.size());
    auto ingest = [&](Span<const sim::VehicleState> states) {
        for (std::size_t i = 0; i < nSlots && i < states.size(); ++i) {
            if (!alive[i]) continue;
            const double* p = states[i].positionEcef;
            if (isValidEcefPosition(p)) {
                lastLivePosEcef_[i] = vsg::dvec3(p[0], p[1], p[2]);
                hasLastLivePos_[i] = 1u;
            }
        }
    };
    if (frame.rawBatch) ingest(Span<const sim::VehicleState>(frame.rawBatch->states));
    if (!frame.drawnStates.empty()) ingest(frame.drawnStates);
}

bool CameraDirector::isWeaponSlot(const SessionFrame& frame,
                                  std::size_t idx,
                                  const std::function<bool(std::size_t)>& isRocketVisual,
                                  bool includeBombs) const {
    if (isRocketVisual && isRocketVisual(idx)) return true;
    if (frame.vehicleMeta && idx < frame.vehicleMeta->size()) {
        const auto& m = (*frame.vehicleMeta)[idx];
        const auto g = ui::MonitorGui::classifyVehicleGlyph(m.type, m.name);
        if (g == ui::MonitorGui::LabelGlyph::Missile) return true;
        if (includeBombs && g == ui::MonitorGui::LabelGlyph::BombStore) return true;
    }
    return false;
}

CameraFramePlan CameraDirector::evaluateFrame(const CameraFrameContext& ctx) {
    CameraFramePlan plan;
    const SessionFrame& frame = ctx.frame;
    const std::size_t slots = config_.capacity;

    static const std::vector<unsigned char> kEmptyAlive;
    static const std::vector<VehicleSlotDescriptor> kEmptySlots;
    const auto& alive = frame.alive ? *frame.alive : kEmptyAlive;
    const auto& slotDescs = frame.slots ? *frame.slots : kEmptySlots;
    const std::size_t nSlots = std::min(slots, alive.size());

    updateKnownPositions(frame);

    auto buildFocusRows = [&]() {
        std::vector<world::FocusVehicleInfo> rows(nSlots);
        for (std::size_t i = 0; i < nSlots; ++i) {
            rows[i].alive = (alive[i] != 0u);
            rows[i].isWeapon = isWeaponSlot(frame, i, ctx.isRocketVisual, true);
            if (frame.vehicleMeta && i < frame.vehicleMeta->size()) {
                rows[i].name = (*frame.vehicleMeta)[i].name;
            } else if (i < slotDescs.size()) {
                rows[i].name = slotDescs[i].name;
            }
            if (i < hasLastLivePos_.size() && hasLastLivePos_[i]) {
                rows[i].posEcef = lastLivePosEcef_[i];
                rows[i].hasPos = true;
            }
        }
        return rows;
    };

    const bool anyAlive = std::any_of(alive.begin(), alive.begin() + static_cast<std::ptrdiff_t>(nSlots),
                                      [](unsigned char a) { return a != 0u; });

    // --- 1. Unified Focus & Weapon-Launch Auto-Follow (LiveMirror and Replay share one policy!) ---
    if (!config_.isDemo && frame.hasBatch) {
        const bool followWeaponOn = ctx.controls.followLaunchedWeapon.load(std::memory_order_relaxed);
        const bool isFreeCam = (ctx.cameraMode == world::CameraController::Mode::Free) ||
                               (ctx.controls.cameraMode.load(std::memory_order_relaxed) ==
                                static_cast<int>(world::CameraController::Mode::Free));
        if (suppressInitialFocus_ && frame.simTime > 2.0) {
            suppressInitialFocus_ = false;
        }
        std::vector<world::FocusVehicleInfo> focusRows;
        auto ensureFocusRows = [&]() -> const std::vector<world::FocusVehicleInfo>& {
            if (focusRows.empty()) focusRows = buildFocusRows();
            return focusRows;
        };

        // Path A: Publisher-initiated focus request (e.g. live World::focusViewer).
        if (frame.pendingFocus) {
            const auto& req = *frame.pendingFocus;
            int requestedSlot = -1;
            for (std::size_t i = 0; i < nSlots && i < slotDescs.size(); ++i) {
                if (alive[i] && slotDescs[i].id == req.vehicleId) {
                    requestedSlot = static_cast<int>(i);
                    break;
                }
            }
            if (requestedSlot >= 0) {
                const auto& rows = ensureFocusRows();
                const bool reqIsWeapon = rows[static_cast<std::size_t>(requestedSlot)].isWeapon;
                if (suppressInitialFocus_ && !reqIsWeapon) {
                    // Restart with preserved user view: acknowledge and ignore scenario's initial setup() focus_camera.
                    focusDeferFrames_ = 0;
                    plan.acknowledgeFocusSeq = req.sequence;
                    if (static_cast<std::size_t>(requestedSlot) < autoFollowSeenVehicleId_.size()) {
                        autoFollowSeenVehicleId_[static_cast<std::size_t>(requestedSlot)] = req.vehicleId;
                    }
                } else {
                    const int curSel = ctx.controls.selectedVehicle.load(std::memory_order_relaxed);
                    const auto decision = world::decideWeaponFocusSwitch(
                        rows, static_cast<std::size_t>(requestedSlot), curSel, hadFollowedVehicle_,
                        followWeaponOn, 200.0, isFreeCam);
                    if (decision == world::WeaponFocusDecision::Defer && focusDeferFrames_ < 20) {
                        ++focusDeferFrames_;
                    } else {
                        focusDeferFrames_ = 0;
                        plan.acknowledgeFocusSeq = req.sequence;
                        if (decision == world::WeaponFocusDecision::Switch) {
                            ctx.controls.selectedVehicle.store(requestedSlot, std::memory_order_relaxed);
                            if (!reqIsWeapon && ctx.controls.cameraMode.load(std::memory_order_relaxed) == 3) {
                                ctx.controls.cameraMode.store(0, std::memory_order_relaxed);
                            }
                            // Non-weapon focus from regional globe view pulls in; aircraft -> missile preserves framing.
                            closeInPending_ = !reqIsWeapon &&
                                              std::max(ctx.cameraDistanceM, ctx.cameraTargetDistanceM) >
                                                  20.0 * config_.defaultChaseDistanceM;
                        }
                        // Mark seen so Path B never double-evaluates the exact same weapon spawn.
                        if (static_cast<std::size_t>(requestedSlot) < autoFollowSeenVehicleId_.size()) {
                            autoFollowSeenVehicleId_[static_cast<std::size_t>(requestedSlot)] = req.vehicleId;
                        }
                    }
                }
            }
        } else {
            focusDeferFrames_ = 0;
        }

        // Path B: Automatic carrier-weapon spawn detection (identical across Replay & LiveMirror).
        if (!autoFollowPrimed_) {
            if (anyAlive) {
                for (std::size_t i = 0; i < nSlots && i < slotDescs.size(); ++i) {
                    autoFollowSeenVehicleId_[i] = alive[i] ? slotDescs[i].id : 0u;
                }
                autoFollowPrimed_ = true;
                autoFollowDeferFrames_ = 0;
            }
        } else {
            const int curSel = ctx.controls.selectedVehicle.load(std::memory_order_relaxed);
            bool anyDeferred = false;
            for (std::size_t i = 0; i < nSlots && i < slotDescs.size(); ++i) {
                if (!alive[i]) {
                    autoFollowSeenVehicleId_[i] = 0u;
                    continue;
                }
                const std::uint32_t vid = slotDescs[i].id;
                if (vid == 0u || vid == autoFollowSeenVehicleId_[i]) continue;

                const bool isNewWeapon = isWeaponSlot(frame, i, ctx.isRocketVisual, false);
                // Never lock/switch Free Camera onto a newly launched missile!
                if (isNewWeapon && !isFreeCam && followWeaponOn && hadFollowedVehicle_ && !followPending_) {
                    const auto& rows = ensureFocusRows();
                    const auto decision = world::decideWeaponFocusSwitch(
                        rows, i, curSel, hadFollowedVehicle_, followWeaponOn, 200.0, isFreeCam);
                    if (decision == world::WeaponFocusDecision::Defer && autoFollowDeferFrames_ < 20) {
                        ++autoFollowDeferFrames_;
                        anyDeferred = true;
                        continue;
                    }
                    if (decision == world::WeaponFocusDecision::Switch) {
                        ctx.controls.selectedVehicle.store(static_cast<int>(i), std::memory_order_relaxed);
                    }
                }
                autoFollowSeenVehicleId_[i] = vid;
            }
            if (!anyDeferred) autoFollowDeferFrames_ = 0;
        }
    }

    // --- 2. Resolve Active Selected Slot (--follow, Tab stepping, dead-target freeze, StrikeCapture) ---
    int selected = ctx.controls.selectedVehicle.load(std::memory_order_relaxed);
    if (followPending_ && static_cast<std::size_t>(config_.initialFollowSlot) < nSlots &&
        alive[static_cast<std::size_t>(config_.initialFollowSlot)]) {
        selected = config_.initialFollowSlot;
        followPending_ = false;
    }
    if (const int step = ctx.controls.selectStep.exchange(0); step != 0 && nSlots > 0) {
        followPending_ = false;
        const int n = static_cast<int>(nSlots);
        for (int k = 1; k <= n; ++k) {
            const int candidate = ((selected + step * k) % n + n) % n;
            if (alive[static_cast<std::size_t>(candidate)]) {
                selected = candidate;
                break;
            }
        }
    }
    if (selected < 0 || static_cast<std::size_t>(selected) >= nSlots || !alive[static_cast<std::size_t>(selected)]) {
        if (!hadFollowedVehicle_) {
            selected = -1;
            for (std::size_t i = 0; i < nSlots; ++i) {
                if (alive[i]) {
                    selected = static_cast<int>(i);
                    break;
                }
            }
        } else {
            // Keep camera at destroyed vehicle's final 3-D point until user selects another or session resets.
            selected = -1;
        }
    }
    if (selected >= 0 && static_cast<std::size_t>(selected) < nSlots && alive[static_cast<std::size_t>(selected)]) {
        hadFollowedVehicle_ = true;
        lastSelectedSlot_ = selected;
        if (static_cast<std::size_t>(selected) < slotDescs.size() &&
            slotDescs[static_cast<std::size_t>(selected)].id != 0u) {
            lastFollowedVehicleId_ = slotDescs[static_cast<std::size_t>(selected)].id;
        }
    }

    if (ctx.strikeCapture && frame.rawBatch && ctx.liveMirror && ctx.liveMirror->valid() && anyAlive) {
        followPending_ = false;
        selected = static_cast<int>(ctx.strikeCapture->selectedSlot(frame.rawBatch->simTime));
        const auto& table = ctx.liveMirror->vehicles();
        const auto& sPlan = ctx.strikeCapture->plan();
        const std::uint32_t expected = selected == static_cast<int>(sPlan.carrierSlot) ? sPlan.carrierId
            : selected == static_cast<int>(sPlan.weaponSlot) ? sPlan.weaponId : sPlan.targetId;
        if (selected < 0 || static_cast<std::size_t>(selected) >= slots ||
            static_cast<std::size_t>(selected) >= table.size() ||
            !table[static_cast<std::size_t>(selected)].alive ||
            table[static_cast<std::size_t>(selected)].id != expected) {
            LOG_ERROR("strike") << "native camera subject is missing or differs from preflight evidence at "
                                << frame.rawBatch->simTime;
            plan.strikeFailed = true;
        }
        ctx.controls.cameraMode.store(0, std::memory_order_relaxed);
        if (selected != strikeSelected_) {
            std::printf("strike camera time=%.9f slot=%d entity=%u\n", frame.rawBatch->simTime, selected, expected);
            std::fflush(stdout);
            strikeSelected_ = selected;
            plan.resetView = true;
        }
    }

    ctx.controls.selectedVehicle.store(selected, std::memory_order_relaxed);
    plan.selectedSlot = selected;

    // --- 3. Resolve Target Pose, Smooth Transitions, Detonation Freeze, & Airframe Debris Glide ---
    const sim::VehicleState* target =
        (frame.hasBatch && anyAlive && selected >= 0 && static_cast<std::size_t>(selected) < frame.drawnStates.size())
            ? &frame.drawnStates[static_cast<std::size_t>(selected)]
            : nullptr;
    bool targetPosePending = false;
    if (target && !isValidEcefPosition(target->positionEcef)) {
        target = nullptr;
        targetPosePending = true;
    }

    if (ctx.controls.selectedCarrierId.load(std::memory_order_relaxed) == 0u &&
        ctx.controls.focusJumpRequested.exchange(false, std::memory_order_relaxed) && target &&
        ctx.cameraMode == world::CameraController::Mode::Free) {
        const vsg::dvec3 dstPos(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
        plan.holdAtFocus = true;
        plan.jumpFreeFocus = true;
        plan.holdAtEcef = dstPos;
        const double radM = (selected >= 0 && ctx.targetReachM) ? ctx.targetReachM(static_cast<std::size_t>(selected)) : 0.0;
        const bool isWpn = (selected >= 0 && ctx.isRocketVisual) ? ctx.isRocketVisual(static_cast<std::size_t>(selected)) : false;
        plan.jumpMaxDistanceM = isWpn ? 55.0 : std::clamp(radM > 1.0 ? radM * 5.5 : 120.0, 75.0, 260.0);
        if (vsg::length(dstPos - ctx.cameraCenterEcef) < 60000.0) {
            plan.beginVehicleTransition = true;
            plan.transitionDurationS = 0.45;
            plan.transitionCarryVelEcef = lastLiveVelEcef_;
        }
    }
    if (ctx.controls.focusJumpPointRequested.exchange(false, std::memory_order_relaxed) &&
        ctx.cameraMode == world::CameraController::Mode::Free) {
        const vsg::dvec3 dstPt(
            ctx.controls.focusJumpPointEcefX.load(std::memory_order_relaxed),
            ctx.controls.focusJumpPointEcefY.load(std::memory_order_relaxed),
            ctx.controls.focusJumpPointEcefZ.load(std::memory_order_relaxed));
        if (std::isfinite(dstPt.x) && std::isfinite(dstPt.y) && std::isfinite(dstPt.z) && vsg::length2(dstPt) > 1e10) {
            plan.holdAtFocus = true;
            plan.jumpFreeFocus = true;
            plan.holdAtEcef = dstPt;
            plan.jumpMaxDistanceM = 350.0;
            if (vsg::length(dstPt - ctx.cameraCenterEcef) < 60000.0) {
                plan.beginVehicleTransition = true;
                plan.transitionDurationS = 0.45;
                plan.transitionCarryVelEcef = vsg::dvec3(0.0, 0.0, 0.0);
            }
        }
    }

    const double clockS = frame.renderTime;
    if (target) {
        const std::size_t selIdx = static_cast<std::size_t>(selected);
        const std::uint32_t curId = selIdx < slotDescs.size() ? slotDescs[selIdx].id : 0u;
        const bool switchedVehicle = prevCameraTargetSlot_ >= 0 &&
            (selected != prevCameraTargetSlot_ || (curId != 0u && prevCameraTargetId_ != 0u && curId != prevCameraTargetId_));
        if (switchedVehicle && ctx.cameraHasTarget && !ctx.strikeCapture &&
            (ctx.cameraMode == world::CameraController::Mode::Chase ||
             ctx.cameraMode == world::CameraController::Mode::Orbit)) {
            const vsg::dvec3 dstPos(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
            if (vsg::length(dstPos - ctx.cameraCenterEcef) < 60000.0) {
                plan.beginVehicleTransition = true;
                plan.transitionDurationS = 0.55;
                plan.transitionCarryVelEcef = lastLiveVelEcef_;
            }
        }
        prevCameraTargetSlot_ = selected;
        prevCameraTargetId_ = curId;

        cameraHeldAfterDeath_ = false;
        deathGlideActive_ = false;
        deathGlideSawDebris_ = false;
        lastFollowedWasRocket_ = ctx.isRocketVisual ? ctx.isRocketVisual(selIdx) : false;

        const vsg::dvec3 tp(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
        if (std::isfinite(tp.x) && std::isfinite(tp.y) && std::isfinite(tp.z)) {
            lastLivePosEcef_[selIdx] = tp;
            hasLastLivePos_[selIdx] = 1u;
        }
        const double* R = target->rotationBodyToEcef;
        const double* vb = target->velocityBodyMs;
        lastLiveVelEcef_ = vsg::dvec3(
            R[0] * vb[0] + R[1] * vb[1] + R[2] * vb[2],
            R[3] * vb[0] + R[4] * vb[1] + R[5] * vb[2],
            R[6] * vb[0] + R[7] * vb[1] + R[8] * vb[2]);
    } else if (targetPosePending) {
        deathGlideActive_ = false;
    } else if (ctx.cameraMode == world::CameraController::Mode::Free) {
        // Detached Free / --view camera stays strictly where the user positioned it.
        deathGlideActive_ = false;
        cameraHeldAfterDeath_ = true;
    } else if (ctx.cameraHasTarget) {
        cameraHeldAfterDeath_ = true;
        deathGlideSawDebris_ = false;
        deathClockS_ = clockS;
        lastGlideClockS_ = clockS;
        const vsg::dvec3* refPos =
            (lastSelectedSlot_ >= 0 && static_cast<std::size_t>(lastSelectedSlot_) < slots &&
             hasLastLivePos_[static_cast<std::size_t>(lastSelectedSlot_)])
                ? &lastLivePosEcef_[static_cast<std::size_t>(lastSelectedSlot_)]
                : nullptr;
        const RecentDetonation* det = findRecentDetonation(lastSelectedSlot_, clockS, refPos);
        if (lastFollowedWasRocket_ ||
            (det != nullptr && lastSelectedSlot_ >= 0 && det->slot == static_cast<std::uint32_t>(lastSelectedSlot_))) {
            // Missile/ordnance detonation: freeze strictly in place at the exact impact frame.
            deathGlideActive_ = false;
        } else {
            deathGlideActive_ = (lastFollowedVehicleId_ != 0u);
        }
    } else if (!cameraHeldAfterDeath_) {
        int holdSlot = (lastSelectedSlot_ >= 0 && static_cast<std::size_t>(lastSelectedSlot_) < slots &&
                        hasLastLivePos_[static_cast<std::size_t>(lastSelectedSlot_)])
                           ? lastSelectedSlot_
                           : -1;
        if (holdSlot < 0) {
            for (std::size_t i = 0; i < slots; ++i) {
                if (hasLastLivePos_[i]) {
                    holdSlot = static_cast<int>(i);
                    break;
                }
            }
        }
        if (holdSlot >= 0) {
            plan.holdAtFocus = true;
            plan.holdAtEcef = lastLivePosEcef_[static_cast<std::size_t>(holdSlot)];
            cameraHeldAfterDeath_ = true;
        }
    }

    // Airframe breakup debris glide: follow major hull/wing sections while cohesive, then ease smoothly to rest.
    if (!target && !targetPosePending && deathGlideActive_ && frame.debrisFrame && lastFollowedVehicleId_ != 0u) {
        const double dtSim = clockS - lastGlideClockS_;
        lastGlideClockS_ = clockS;
        if (dtSim > 0.0 && dtSim < 0.25) {
            vsg::dvec3 posSum(0.0, 0.0, 0.0);
            vsg::dvec3 velSum(0.0, 0.0, 0.0);
            double wSum = 0.0;
            bool hasMajor = false;
            for (const auto& b : frame.debrisFrame->bodies) {
                if (b.ownerVehicleId != lastFollowedVehicleId_) continue;
                const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
                if (arch == ipc::DebrisArchetypeV1::AirframeHull || arch == ipc::DebrisArchetypeV1::WingFragment) {
                    hasMajor = true;
                    break;
                }
            }
            for (const auto& b : frame.debrisFrame->bodies) {
                if (b.ownerVehicleId != lastFollowedVehicleId_) continue;
                const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
                if (arch == ipc::DebrisArchetypeV1::SparkEmber || arch == ipc::DebrisArchetypeV1::SplashPlume ||
                    arch == ipc::DebrisArchetypeV1::EjectionCanopy || arch == ipc::DebrisArchetypeV1::EjectionSeat ||
                    arch == ipc::DebrisArchetypeV1::EjectionParachute)
                    continue;
                if (hasMajor && arch != ipc::DebrisArchetypeV1::AirframeHull && arch != ipc::DebrisArchetypeV1::WingFragment) continue;
                const double w = (arch == ipc::DebrisArchetypeV1::AirframeHull) ? 2.0 : 1.0;
                posSum += vsg::dvec3(b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]) * w;
                velSum += vsg::dvec3(b.velocityEcef[0], b.velocityEcef[1], b.velocityEcef[2]) * w;
                wSum += w;
            }
            if (wSum > 0.0) {
                if (!deathGlideSawDebris_) {
                    deathGlideSawDebris_ = true;
                    deathClockS_ = clockS;
                }
                const vsg::dvec3 cPos = posSum / wSum;
                const vsg::dvec3 cVel = velSum / wSum;
                double varSum = 0.0;
                for (const auto& b : frame.debrisFrame->bodies) {
                    if (b.ownerVehicleId != lastFollowedVehicleId_) continue;
                    const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
                    if (arch == ipc::DebrisArchetypeV1::SparkEmber || arch == ipc::DebrisArchetypeV1::SplashPlume ||
                        arch == ipc::DebrisArchetypeV1::EjectionCanopy || arch == ipc::DebrisArchetypeV1::EjectionSeat ||
                        arch == ipc::DebrisArchetypeV1::EjectionParachute)
                        continue;
                    if (hasMajor && arch != ipc::DebrisArchetypeV1::AirframeHull && arch != ipc::DebrisArchetypeV1::WingFragment) continue;
                    const double w = (arch == ipc::DebrisArchetypeV1::AirframeHull) ? 2.0 : 1.0;
                    const vsg::dvec3 d = vsg::dvec3(b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]) - cPos;
                    varSum += vsg::length2(d) * w;
                }
                const double spreadM = std::sqrt(varSum / wSum);
                const double deadAge = std::max(0.0, clockS - deathClockS_);
                const auto smooth01 = [](double e0, double e1, double x) {
                    const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
                    return t * t * (3.0 - 2.0 * t);
                };
                const double bySpread = 1.0 - smooth01(28.0, 95.0, spreadM);
                const double byAge = 1.0 - smooth01(1.35, 3.25, deadAge);
                const double followW = bySpread * byAge;
                if (followW > 1e-4) {
                    vsg::dvec3 stepDelta = cVel * (followW * dtSim);
                    if (ctx.ellipsoid) {
                        const vsg::dvec3 curFocus = ctx.cameraFocusEcef;
                        const vsg::dvec3 upHat = vsg::length(curFocus) > 1.0 ? vsg::normalize(curFocus) : vsg::dvec3(0.0, 0.0, 1.0);
                        const vsg::dvec3 focusLla = ctx.ellipsoid->convertECEFToLatLongAltitude(curFocus);
                        double floorAlt = 3.0;
                        if (ctx.groundHeightM) {
                            if (const auto h = ctx.groundHeightM(vsg::radians(focusLla.x), vsg::radians(focusLla.y))) {
                                floorAlt = *h + 3.0;
                            }
                        }
                        const double radialStep = vsg::dot(stepDelta, upHat);
                        if (focusLla.z + radialStep < floorAlt) {
                            stepDelta += upHat * (floorAlt - (focusLla.z + radialStep));
                        }
                    }
                    plan.driftFocus = true;
                    plan.driftDeltaEcef = stepDelta;
                } else {
                    deathGlideActive_ = false;
                }
            } else if (!deathGlideSawDebris_ && (clockS - deathClockS_) < 0.45) {
                plan.driftFocus = true;
                plan.driftDeltaEcef = lastLiveVelEcef_ * dtSim;
            } else {
                deathGlideActive_ = false;
            }
        }
    }

    if (closeInPending_ && target) {
        plan.resetView = true;
        closeInPending_ = false;
    }

    plan.target = target;
    plan.targetPosePending = targetPosePending;
    plan.targetRadiusM = (target && selected >= 0 && ctx.targetReachM)
        ? ctx.targetReachM(static_cast<std::size_t>(selected))
        : 0.0;
    return plan;
}

void CameraDirector::applyPlan(const CameraFramePlan& plan, world::CameraController& camera, double frameSeconds) {
    if (plan.beginVehicleTransition) {
        camera.beginVehicleTransition(plan.transitionDurationS, plan.transitionCarryVelEcef);
    }
    if (plan.jumpFreeFocus) {
        camera.jumpFreeFocusTo(plan.holdAtEcef, plan.jumpMaxDistanceM);
    } else if (plan.holdAtFocus) {
        camera.holdAt(plan.holdAtEcef);
    }
    if (!plan.targetPosePending) {
        camera.setTargetRadius(plan.targetRadiusM);
        camera.update(plan.target, frameSeconds);
    }
    if (plan.driftFocus) {
        camera.driftFocus(plan.driftDeltaEcef);
        camera.update(nullptr, 0.0);
    }
    if (plan.resetView) {
        camera.resetView();
    }
}

} // namespace fsim::app
