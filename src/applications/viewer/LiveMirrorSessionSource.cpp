#include "applications/viewer/LiveMirrorSessionSource.h"

#include "foundation/core/Log.h"
#include "foundation/transport/WeaponDiagnosticsV1.h"
#include "foundation/transport/WorldRegistry.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/WeaponDiagnosticsGui.h"

#include <algorithm>
#include <cmath>

namespace fsim::app {

LiveMirrorSessionSource::LiveMirrorSessionSource(std::size_t capacity,
                                                 std::string desiredWorldName,
                                                 std::string defaultMonitorLabel)
    : slots_(std::max<std::size_t>(1, capacity)),
      desiredWorldName_(std::move(desiredWorldName)),
      monitorLabel_(std::move(defaultMonitorLabel)),
      interpolator_(slots_),
      storeScratch_(std::make_unique<ipc::MissionRecord>()) {
    interpolator_.setAutoPace(true);
    rawBatch_.states.assign(slots_, sim::VehicleState{});
    interpBatch_.states.assign(slots_, sim::VehicleState{});
    alive_.assign(slots_, 0u);
    slotDescriptors_.assign(slots_, VehicleSlotDescriptor{});
    meta_.assign(slots_, ui::MonitorGui::VehicleMeta{});
    for (auto& m : meta_) m.alive = false;
    fuelFlows_.assign(slots_, {});
    for (auto& ff : fuelFlows_) ff.fill(0.0);
    visualVehicleSeen_.assign(slots_, 0u);
    generationSeen_.assign(slots_, ~0ull);
    storeRevision_.assign(slots_, ~0ull);
}

std::string LiveMirrorSessionSource::windowTitle() const {
    return "flightsim - waiting for a training application";
}

void LiveMirrorSessionSource::detachWorld(SessionResetReason reason, SessionFrame& out) {
    if (mirror_.valid()) mirror_.close();
    interpolator_.reset();
    interpolator_.setAutoPace(true);
    debrisInterpolator_.clear();
    refuelHistory_.clear();
    hasBatch_ = false;
    rawBatch_.states.assign(slots_, sim::VehicleState{});
    interpBatch_.states.assign(slots_, sim::VehicleState{});
    std::fill(alive_.begin(), alive_.end(), 0u);
    slotDescriptors_.assign(slots_, VehicleSlotDescriptor{});
    meta_.clear();
    for (auto& ff : fuelFlows_) ff.fill(0.0);
    std::fill(visualVehicleSeen_.begin(), visualVehicleSeen_.end(), 0u);
    generationSeen_.assign(slots_, ~0ull);
    storeRevision_.assign(slots_, ~0ull);
    focusSeen_ = 0;
    weaponDiagFollowId_ = 0;
    weaponDiagFollowGeneration_ = 0;
    out.tableChanged = true;
    out.detachCameraPreview = true;
    out.resetReason = reason;
}

void LiveMirrorSessionSource::onWorldAttached(const std::string& name, double wallSeconds, SessionFrame& out) {
    if (mirror_.capacity() != slots_) {
        LOG_WARN("app") << "world capacity " << mirror_.capacity() << " differs from --capacity " << slots_
                        << "; only the first " << std::min<std::size_t>(slots_, mirror_.capacity()) << " slots are shown";
    }
    LOG_INFO("app") << "attached to world '" << name << "'";
    interpolator_.reset();
    interpolator_.setAutoPace(true);
    debrisInterpolator_.clear();
    refuelHistory_.clear();
    hasBatch_ = false;
    rawBatch_.states.assign(slots_, sim::VehicleState{});
    interpBatch_.states.assign(slots_, sim::VehicleState{});
    std::fill(alive_.begin(), alive_.end(), 0u);
    slotDescriptors_.assign(slots_, VehicleSlotDescriptor{});
    meta_.assign(slots_, ui::MonitorGui::VehicleMeta{});
    for (auto& m : meta_) m.alive = false;
    for (auto& ff : fuelFlows_) ff.fill(0.0);
    std::fill(visualVehicleSeen_.begin(), visualVehicleSeen_.end(), 0u);
    generationSeen_.assign(slots_, ~0ull);
    storeRevision_.assign(slots_, ~0ull);
    focusSeen_ = 0;
    weaponDiagFollowId_ = 0;
    weaponDiagFollowGeneration_ = 0;
    lastVehicleSteps_ = mirror_.vehicleSteps();
    lastStepsWall_ = wallSeconds;
    publishedSps_ = 0.0;
    out.attachCameraPreviewWorld = name;
    if (out.resetReason == SessionResetReason::None) {
        out.resetReason = SessionResetReason::WorldAttach;
    }
}

void LiveMirrorSessionSource::advance(const SessionAdvanceInput& input, SessionFrame& out) {
    out.clearPerFrameDeltas();

    // 1. User requested attaching to a different published world from the GUI dropdown.
    if (input.attachWorldIndex >= 0 &&
        static_cast<std::size_t>(input.attachWorldIndex) < availableWorlds_.size() &&
        availableWorlds_[static_cast<std::size_t>(input.attachWorldIndex)] != mirror_.name()) {
        desiredWorldName_ = availableWorlds_[static_cast<std::size_t>(input.attachWorldIndex)];
        if (mirror_.valid()) {
            LOG_INFO("app") << "leaving world '" << mirror_.name() << "' for '" << desiredWorldName_ << "'";
            detachWorld(SessionResetReason::WorldDetach, out);
        }
        lastDiscovery_ = -1.0;
    }

    // 2. Detect replacement or publisher timeout BEFORE polling stale incarnation data.
    if (mirror_.valid()) {
        const bool replaced = mirror_.replaced();
        if (replaced || (!mirror_.publisherAlive() && mirror_.ageSeconds() > 5.0)) {
            if (replaced) {
                LOG_INFO("app") << "world '" << mirror_.name() << "' was replaced; attaching to the new one";
                lastDiscovery_ = -10.0;
                detachWorld(SessionResetReason::WorldReplace, out);
            } else {
                LOG_INFO("app") << "world '" << mirror_.name() << "' has gone; waiting for another";
                detachWorld(SessionResetReason::WorldDetach, out);
            }
        }
    }

    // 3. Registry discovery: keep available list fresh while attached (2 s), re-attach quickly while detached (0.5 s).
    if (mirror_.valid() && input.wallSeconds - lastDiscovery_ > 2.0) {
        lastDiscovery_ = input.wallSeconds;
        availableWorlds_.clear();
        for (const auto& w : ipc::WorldRegistry::list()) availableWorlds_.push_back(w.name);
    }
    if (!mirror_.valid() && input.wallSeconds - lastDiscovery_ > 0.15) {
        lastDiscovery_ = input.wallSeconds;
        const auto worlds = ipc::WorldRegistry::list();
        availableWorlds_.clear();
        for (const auto& w : worlds) availableWorlds_.push_back(w.name);
        std::string pick;
        if (!desiredWorldName_.empty()) {
            for (const auto& w : worlds) {
                if (w.name == desiredWorldName_) {
                    pick = w.name;
                    break;
                }
            }
        } else if (!worlds.empty()) {
            pick = worlds.front().name;
        }
        if (!pick.empty() && mirror_.open(pick)) {
            onWorldAttached(pick, input.wallSeconds, out);
        }
    }

    // 4. Poll active world table, stores, snapshots, events, focus, throughput, and environment.
    if (mirror_.valid()) {
        if (mirror_.pollTable()) {
            out.tableChanged = true;
            meta_.assign(slots_, ui::MonitorGui::VehicleMeta{});
            for (auto& m : meta_) m.alive = false;
            const auto& table = mirror_.vehicles();
            for (std::size_t i = 0; i < slots_ && i < table.size(); ++i) {
                const auto& v = table[i];
                alive_[i] = v.alive ? 1u : 0u;
                auto& desc = slotDescriptors_[i];
                desc.id = v.id;
                desc.generation = v.generation;
                desc.alive = v.alive;
                desc.controlLevel = v.controlLevel;
                desc.name = v.name;
                desc.type = v.type;
                desc.model = v.model;

                meta_[i].name = v.name;
                meta_[i].type = v.type;
                meta_[i].alive = v.alive;
                meta_[i].level = ipc::controlLevelName(v.controlLevel);

                if (v.alive && visualVehicleSeen_[i] != v.id) {
                    visualVehicleSeen_[i] = v.id;
                    out.newEntitySlots.push_back(i);
                }
                if (generationSeen_[i] != v.generation) {
                    generationSeen_[i] = v.generation;
                    out.resetGenerationSlots.push_back(i);
                }
                storeRevision_[i] = ~0ull;
            }
        }

        // Poll changed mission store/bay-door records for live slots.
        for (std::size_t i = 0; i < slots_; ++i) {
            if (!alive_[i] || !mirror_.mission(static_cast<std::uint32_t>(i), *storeScratch_, storeRevision_[i])) {
                continue;
            }
            storeRevision_[i] = storeScratch_->revision;
            const std::size_t count = std::min<std::size_t>(storeScratch_->storeCount, ipc::kMissionStores);
            out.storeUpdates.push_back(StoreSlotUpdate{
                i,
                carriedStoresOf(storeScratch_->stores, count),
                bayDoorsOf(storeScratch_->stores, count),
            });
        }

        if (mirror_.pollSnapshot(rawBatch_)) {
            if (rawBatch_.states.size() != slots_) rawBatch_.states.resize(slots_);
            const auto& statuses = mirror_.status();
            for (std::size_t i = 0; i < slots_; ++i) {
                if (!alive_[i]) {
                    // Invariant: guarantee dead/unpopulated slots are zeroed before entering Interpolator.
                    rawBatch_.states[i] = sim::VehicleState{};
                    fuelFlows_[i].fill(0.0);
                    continue;
                }
                if (i < statuses.size()) {
                    rawBatch_.states[i] = drawnStateFromCg(rawBatch_.states[i], statuses[i].derived);
                    for (std::size_t k = 0; k < fuelFlows_[i].size(); ++k) {
                        fuelFlows_[i][k] = statuses[i].derived[ipc::kDerivedFuelFlowKgS + k];
                    }
                } else {
                    fuelFlows_[i].fill(0.0);
                }
            }

            mirror_.pollEvents(out.events);
            hasBatch_ = true;
            out.newBatch = true;

            interpBatch_ = rawBatch_;
            if (!std::isfinite(interpBatch_.simTime)) {
                interpBatch_.simTime = static_cast<double>(rawBatch_.wallNs) * 1e-9;
            }
            out.hasWeaponControlsUpdate = true;
            out.weaponControlsSimTime = interpBatch_.simTime;
            out.weaponControls = mirror_.weaponControls();

            interpolator_.push(interpBatch_);

            ipc::DebrisFrameV1 liveDebris = mirror_.debris();
            if (!std::isfinite(liveDebris.simTime) || liveDebris.simTime <= 0.0 ||
                std::abs(liveDebris.simTime - interpBatch_.simTime) > 0.25) {
                liveDebris.simTime = interpBatch_.simTime;
            }
            debrisInterpolator_.push(std::move(liveDebris));

            const auto& liveTact = mirror_.tactical();
            if (!liveTact.refuels.empty()) {
                double rTime = (std::isfinite(liveTact.simTime) && liveTact.simTime > 0.0 &&
                                std::abs(liveTact.simTime - interpBatch_.simTime) <= 0.25)
                                   ? liveTact.simTime
                                   : interpBatch_.simTime;
                if (!refuelHistory_.empty() && rTime < refuelHistory_.back().simTime - 1.0) {
                    refuelHistory_.clear();
                }
                if (refuelHistory_.empty() || rTime >= refuelHistory_.back().simTime) {
                    if (!refuelHistory_.empty() && std::abs(rTime - refuelHistory_.back().simTime) < 1e-6) {
                        refuelHistory_.back().refuels = liveTact.refuels;
                    } else {
                        refuelHistory_.push_back(RefuelInterpSample{rTime, liveTact.refuels});
                        while (refuelHistory_.size() > 8u) refuelHistory_.pop_front();
                    }
                }
            } else if (!refuelHistory_.empty()) {
                refuelHistory_.clear();
            }
        }

        // Expose unconsumed publisher focus request for CameraDirector evaluation.
        if (const std::uint32_t seq = mirror_.focusSequence(); seq != focusSeen_) {
            out.pendingFocus = FocusRequest{seq, mirror_.focusVehicle()};
        }

        if (input.wallSeconds - lastStepsWall_ >= 1.0) {
            const std::uint64_t steps = mirror_.vehicleSteps();
            publishedSps_ = static_cast<double>(steps - lastVehicleSteps_) / (input.wallSeconds - lastStepsWall_);
            lastVehicleSteps_ = steps;
            lastStepsWall_ = input.wallSeconds;
        }

        out.environment = mirror_.environment();
    }

    // 5. Advance interpolator and sample companion streams when attached with at least one batch.
    if (mirror_.valid() && hasBatch_) {
        interpolator_.update(input.frameSeconds, input.timeFactor, false);

        out.hasBatch = true;
        out.simTime = rawBatch_.simTime;
        out.displaySimTime = rawBatch_.simTime;
        out.sequence = rawBatch_.sequence;
        out.rawBatch = &rawBatch_;
        out.drawnStates = input.interpolate
            ? Span<const sim::VehicleState>(interpolator_.states())
            : Span<const sim::VehicleState>(rawBatch_.states);
        out.renderTime = (input.interpolate && std::isfinite(interpolator_.renderSimTime()))
            ? interpolator_.renderSimTime()
            : rawBatch_.simTime;

        if (!debrisInterpolator_.empty() &&
            debrisInterpolator_.atTime(out.renderTime, activeDebrisFrame_, input.interpolate)) {
            out.debrisFrame = &activeDebrisFrame_;
        } else {
            out.debrisFrame = &mirror_.debris();
        }
        out.combatVfxFrame = &mirror_.combatVfx();
        const auto& liveTact = mirror_.tactical();
        if (input.interpolate && !liveTact.refuels.empty() && refuelHistory_.size() >= 2u) {
            // Strictly time-synchronize refuel rig pose (boomLengthM/boomAzRad/boomElRad/hose modes)
            // to `out.renderTime` (matching 160 Hz interpolated `drawnStates` with zero fake snapping!).
            const double tTarget = out.renderTime;
            std::size_t i1 = refuelHistory_.size() - 1u;
            while (i1 > 1u && refuelHistory_[i1 - 1u].simTime > tTarget) --i1;
            const auto& s0 = refuelHistory_[i1 - 1u];
            const auto& s1 = refuelHistory_[i1];
            const double span = s1.simTime - s0.simTime;
            const double alpha = (span > 1e-6) ? std::clamp((tTarget - s0.simTime) / span, 0.0, 1.0) : 1.0;

            activeTacticalFrame_ = liveTact;
            activeTacticalFrame_.simTime = tTarget;
            activeTacticalFrame_.refuels.clear();
            activeTacticalFrame_.refuels.reserve(s1.refuels.size());
            auto lerpI8 = [](std::int8_t a, std::int8_t b, double u) noexcept -> std::int8_t {
                return static_cast<std::int8_t>(std::clamp(
                    std::lround(static_cast<double>(a) + (static_cast<double>(b) - static_cast<double>(a)) * u),
                    -127L, 127L));
            };
            for (const auto& r1 : s1.refuels) {
                const ipc::TacticalRefuelWireV1* match0 = nullptr;
                for (const auto& r0 : s0.refuels) {
                    if (r0.tankerVehicleId == r1.tankerVehicleId && r0.method == r1.method) {
                        match0 = &r0;
                        break;
                    }
                }
                if (!match0) {
                    if (alpha >= 0.5) activeTacticalFrame_.refuels.push_back(r1);
                    continue;
                }
                if (match0->state != r1.state) {
                    // Never blend across discrete state transitions (Ready <-> Contact <-> Breakaway)
                    activeTacticalFrame_.refuels.push_back(alpha < 0.5 ? *match0 : r1);
                    continue;
                }
                ipc::TacticalRefuelWireV1 ri = (alpha < 0.5) ? *match0 : r1;
                ri.boomLengthM = static_cast<float>(match0->boomLengthM + (r1.boomLengthM - match0->boomLengthM) * alpha);
                ri.boomAzRad   = static_cast<float>(match0->boomAzRad   + (r1.boomAzRad   - match0->boomAzRad)   * alpha);
                ri.boomElRad   = static_cast<float>(match0->boomElRad   + (r1.boomElRad   - match0->boomElRad)   * alpha);
                ri.deployProgress01 = static_cast<float>(match0->deployProgress01 + (r1.deployProgress01 - match0->deployProgress01) * alpha);
                for (int k = 0; k < 3; ++k) {
                    ri.pivotEcef[k] = match0->pivotEcef[k] + (r1.pivotEcef[k] - match0->pivotEcef[k]) * alpha;
                    ri.tipEcef[k]   = match0->tipEcef[k]   + (r1.tipEcef[k]   - match0->tipEcef[k])   * alpha;
                }
                if ((match0->flags & ipc::kTactRefuelFlagHasExt) && (r1.flags & ipc::kTactRefuelFlagHasExt)) {
                    ri.mode1Vert25mm   = lerpI8(match0->mode1Vert25mm,   r1.mode1Vert25mm,   alpha);
                    ri.mode1Lat20mm    = lerpI8(match0->mode1Lat20mm,    r1.mode1Lat20mm,    alpha);
                    ri.mode2VertOrElev = lerpI8(match0->mode2VertOrElev, r1.mode2VertOrElev, alpha);
                    ri.mode2LatOrRud   = lerpI8(match0->mode2LatOrRud,   r1.mode2LatOrRud,   alpha);
                    if (ri.method == ipc::kTactRefuelMethodDrogue) {
                        ri.basketPitchOrPdl = lerpI8(match0->basketPitchOrPdl, r1.basketPitchOrPdl, alpha);
                        ri.basketYaw        = lerpI8(match0->basketYaw,        r1.basketYaw,        alpha);
                    }
                }
                activeTacticalFrame_.refuels.push_back(ri);
            }
            out.tacticalFrame = &activeTacticalFrame_;
        } else {
            out.tacticalFrame = &liveTact;
        }
        out.avionicsFrame = &mirror_.avionics();
    }

    out.alive = &alive_;
    out.slots = &slotDescriptors_;
    out.vehicleMeta = &meta_;
    out.flightStatus = mirror_.valid() ? &mirror_.status() : nullptr;
    out.fuelFlows = &fuelFlows_;
    out.throughput = publishedSps_;

    out.hasSourceStatus = true;
    out.sourceStatus.mirror = true;
    out.sourceStatus.attached = mirror_.valid();
    out.sourceStatus.world = mirror_.name();
    out.sourceStatus.ageSeconds = mirror_.ageSeconds();
    out.sourceStatus.publisherAlive = mirror_.publisherAlive();
    out.sourceStatus.simTime = out.hasBatch ? out.simTime : 0.0;
    out.sourceStatus.vehicleStepsPerSecond = publishedSps_;
    out.sourceStatus.available = availableWorlds_;
    if (mirror_.valid()) {
        out.sourceStatus.environment = describeEnvironment(mirror_.environment(), out.sourceStatus.simTime);
    }

    out.interpMetrics = InterpolatorMetrics{
        interpolator_.renderSimTime(),
        interpolator_.oldestSimTime(),
        interpolator_.newestSimTime(),
        interpolator_.newestWallNs(),
        interpolator_.pace(),
        interpolator_.ringSize(),
    };
}

void LiveMirrorSessionSource::syncMissionGui(ui::MissionGui& gui,
                                             int selectedSlot,
                                             const std::string& followName,
                                             const std::string& followType,
                                             const sim::VehicleState* target,
                                             const ipc::TacticalOverlayFrameV1* tactical,
                                             double simTime,
                                             const ipc::AvionicsShowcaseFrameV1* avionics) {
    if (mirror_.valid()) {
        gui.update(&mirror_, selectedSlot, followName, simTime, tactical, target, followType, avionics);
    } else {
        gui.updateReplay(tactical, target, selectedSlot, followName, followType, simTime, avionics);
    }
}

void LiveMirrorSessionSource::syncWeaponDiagnostics(ui::WeaponDiagnosticsGui& gui,
                                                    int selectedSlot,
                                                    bool paused) {
    ui::WeaponDiagnosticsGui::Source source;
    // Read publisher identity directly from the already-mapped WorldMirror header rather than
    // opening/mapping/closing the world shared-memory segment via Win32 syscalls every frame.
    const std::uint64_t diagnosticPid = mirror_.publisherPid();
    const std::uint32_t diagnosticIncarnation = mirror_.incarnation();
    const std::uint64_t completedFrame = mirror_.publishSequence();
    const bool publisherAlive = mirror_.valid() && !mirror_.replaced() && mirror_.publisherAlive();
    if (publisherAlive &&
        diagnosticPid != 0u &&
        diagnosticIncarnation != 0u &&
        completedFrame >= rawBatch_.sequence) {
        source.world = mirror_.name();
        source.publisherPid = diagnosticPid;
        source.publisherIncarnation = diagnosticIncarnation;
        source.worldFrame = rawBatch_.sequence;
        source.simTimeS = rawBatch_.simTime;
        source.publisherAlive = true;
        source.publisherAgeS = mirror_.ageSeconds();
        source.paused = paused;
    } else {
        weaponDiagFollowId_ = 0;
        weaponDiagFollowGeneration_ = 0;
    }

    gui.setSource(std::move(source));
    gui.update();

    const auto diagnosticFrame = gui.snapshot();
    const auto at = static_cast<std::size_t>(std::max(selectedSlot, 0));
    if (mirror_.valid() && selectedSlot >= 0 && at < mirror_.vehicles().size() && diagnosticFrame) {
        const auto& followed = mirror_.vehicles()[at];
        if (followed.alive &&
            (followed.id != weaponDiagFollowId_ || followed.generation != weaponDiagFollowGeneration_)) {
            for (std::uint32_t row = 0; row < diagnosticFrame->rosterCount; ++row) {
                const auto& weapon = diagnosticFrame->roster[row];
                if (weapon.entity == followed.id && weapon.generation == followed.generation) {
                    if (gui.selectWeapon(followed.id, followed.generation)) {
                        weaponDiagFollowId_ = followed.id;
                        weaponDiagFollowGeneration_ = followed.generation;
                    }
                    break;
                }
            }
        }
    }
}

} // namespace fsim::app
