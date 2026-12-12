#include "applications/viewer/ReplaySessionSource.h"

#include "foundation/core/Log.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/WeaponDiagnosticsGui.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>

namespace fsim::app {

std::unique_ptr<ReplaySessionSource> ReplaySessionSource::load(const std::string& replayPath,
                                                               const std::string& weaponDiagnosticsReplayPath,
                                                               std::string& error) {
    error.clear();
    auto wdiag = std::make_unique<ipc::BoundWeaponDiagnosticsReplayV1>();
    bool wdiagLoaded = false;
    std::error_code companionError;
    const std::string companion = weaponDiagnosticsReplayPath.empty()
        ? (replayPath + ".wdiag")
        : weaponDiagnosticsReplayPath;
    if (std::filesystem::is_regular_file(companion, companionError)) {
        wdiagLoaded = wdiag->open(replayPath, companion, error);
    }

    // Bind companion before loading flight bytes so a concurrent file replacement
    // can never join flight A with diagnostic capture B.
    ipc::Recording recording;
    if (!recording.load(replayPath, &error)) {
        return nullptr;
    }

    std::unique_ptr<ipc::WeaponDiagnosticFrameV1> wdiagScratch;
    if (std::filesystem::is_regular_file(companion, companionError)) {
        if (wdiagLoaded && !wdiag->rewind()) {
            wdiagLoaded = false;
            error = wdiag->errorV1();
        }
        if (wdiagLoaded) {
            wdiagScratch = std::make_unique<ipc::WeaponDiagnosticFrameV1>();
            LOG_INFO("app") << "weapon diagnostic companion '" << companion << "', exact native-time join";
        } else {
            LOG_WARN("app") << "unbound weapon diagnostic companion '" << companion
                            << "'; diagnostics unavailable: " << error;
        }
    } else {
        wdiagLoaded = false;
    }

    if (!weaponDiagnosticsReplayPath.empty() && !wdiagLoaded) {
        error = "the explicitly requested weapon diagnostic companion could not be validated";
        return nullptr;
    }

    auto src = std::make_unique<ReplaySessionSource>(std::move(recording), replayPath);
    if (wdiagLoaded) {
        src->weaponDiagnosticsReplay_ = std::move(wdiag);
        src->weaponDiagnosticsLoaded_ = true;
        src->weaponDiagnosticsScratch_ = std::move(wdiagScratch);
    }

    const std::string debrisCompanion = replayPath + ".debris";
    if (std::filesystem::is_regular_file(debrisCompanion, companionError)) {
        std::string debrisError;
        if (src->debrisReplay_.load(debrisCompanion, &debrisError)) {
            LOG_INFO("app") << "debris companion '" << debrisCompanion << "' (" << src->debrisReplay_.frameCount() << " frames)";
        } else {
            LOG_WARN("app") << "could not load debris companion '" << debrisCompanion << "': " << debrisError;
        }
    }

    const std::string vfxCompanion = replayPath + ".vfx";
    if (std::filesystem::is_regular_file(vfxCompanion, companionError)) {
        std::string vfxError;
        if (src->combatVfxReplay_.load(vfxCompanion, &vfxError)) {
            LOG_INFO("app") << "combat VFX companion '" << vfxCompanion << "' (" << src->combatVfxReplay_.frameCount() << " frames)";
        } else {
            LOG_WARN("app") << "could not load combat VFX companion '" << vfxCompanion << "': " << vfxError;
        }
    }

    const std::string tactCompanion = replayPath + ".tact";
    if (std::filesystem::is_regular_file(tactCompanion, companionError)) {
        std::string tactError;
        if (src->tacticalReplay_.load(tactCompanion, &tactError)) {
            LOG_INFO("app") << "tactical overlay companion '" << tactCompanion << "' (" << src->tacticalReplay_.frameCount() << " frames)";
        } else {
            LOG_WARN("app") << "could not load tactical overlay companion '" << tactCompanion << "': " << tactError;
        }
    }

    const std::string m15Companion = replayPath + ".m15";
    if (std::filesystem::is_regular_file(m15Companion, companionError)) {
        std::string m15Error;
        if (src->avionicsReplay_.load(m15Companion, &m15Error)) {
            LOG_INFO("app") << "avionics showcase companion '" << m15Companion << "' (" << src->avionicsReplay_.frameCount() << " frames)";
        } else {
            LOG_WARN("app") << "could not load avionics showcase companion '" << m15Companion << "': " << m15Error;
        }
    }

    src->rebuildDebriefTimeline();
    return src;
}

ReplaySessionSource::ReplaySessionSource(ipc::Recording recording, std::string displayPath)
    : replayPath_(std::move(displayPath)),
      recording_(std::move(recording)),
      slots_(std::max<std::size_t>(1, recording_.header().capacity)),
      interpolator_(slots_) {
    initBuffers();
    rebuildDebriefTimeline();
}

void ReplaySessionSource::rebuildDebriefTimeline() {
    debriefEvents_ = ui::extractDebriefEvents(
        recording_,
        tacticalReplay_.empty() ? nullptr : &tacticalReplay_,
        combatVfxReplay_.empty() ? nullptr : &combatVfxReplay_,
        avionicsReplay_.empty() ? nullptr : &avionicsReplay_);
}

ReplaySessionSource::~ReplaySessionSource() = default;

void ReplaySessionSource::initBuffers() {
    replayFrame_ = kNoFrame;
    replayTime_ = recording_.frames().empty() ? 0.0 : recording_.frames().front().simTime;
    hasBatch_ = false;
    rawBatch_.states.assign(slots_, sim::VehicleState{});
    aheadBatch_.states.assign(slots_, sim::VehicleState{});
    alive_.assign(slots_, 0u);
    slotDescriptors_.assign(slots_, VehicleSlotDescriptor{});
    meta_.assign(slots_, ui::MonitorGui::VehicleMeta{});
    for (auto& m : meta_) m.alive = false;
    flightStatus_.assign(slots_, ipc::FlightStatus{});
    fuelFlows_.assign(slots_, {});
    for (auto& ff : fuelFlows_) ff.fill(0.0);
    visualVehicleSeen_.assign(slots_, 0u);
    finGenerationSeen_.assign(slots_, 0u);
    replayEnvironment_.reset();
    lastWeaponDiagnosticsTime_.reset();
}

std::string ReplaySessionSource::windowTitle() const {
    return "flightsim - replay " + replayPath_;
}

std::string ReplaySessionSource::monitorLabel() const {
    return "回放: " + std::filesystem::path(replayPath_).filename().string();
}

void ReplaySessionSource::resetPlayback(double toTime, SessionResetReason reason, SessionFrame& out) {
    replayTime_ = toTime;
    replayFrame_ = kNoFrame;
    hasBatch_ = false;
    interpolator_.reset();
    rawBatch_.states.assign(slots_, sim::VehicleState{});
    aheadBatch_.states.assign(slots_, sim::VehicleState{});
    std::fill(alive_.begin(), alive_.end(), 0u);
    slotDescriptors_.assign(slots_, VehicleSlotDescriptor{});
    meta_.assign(slots_, ui::MonitorGui::VehicleMeta{});
    for (auto& m : meta_) m.alive = false;
    for (auto& st : flightStatus_) st = ipc::FlightStatus{};
    for (auto& ff : fuelFlows_) ff.fill(0.0);
    std::fill(visualVehicleSeen_.begin(), visualVehicleSeen_.end(), 0u);
    std::fill(finGenerationSeen_.begin(), finGenerationSeen_.end(), 0u);
    replayEnvironment_.reset();
    lastWeaponDiagnosticsTime_.reset();
    out.resetReason = reason;
}

std::vector<ms::WeaponControlSnapshotV1> ReplaySessionSource::filterRecordedWeaponControls(
    const ipc::Recording::Frame& frame) const {
    std::vector<ms::WeaponControlSnapshotV1> accepted;
    accepted.reserve(frame.weaponControls.size());
    for (const auto& control : frame.weaponControls) {
        if (control.slot < slots_ &&
            alive_[control.slot] &&
            visualVehicleSeen_[control.slot] == control.entity &&
            finGenerationSeen_[control.slot] == control.generation &&
            control.sampleTimeS == frame.simTime) {
            accepted.push_back(control);
        }
    }
    return accepted;
}

void ReplaySessionSource::advance(const SessionAdvanceInput& input, SessionFrame& out) {
    out.clearPerFrameDeltas();
    const auto& frames = recording_.frames();
    if (frames.empty()) return;

    const double startTime = frames.front().simTime;
    const double endTime = frames.back().simTime;

    if (!input.paused) {
        const double advanced = replayTime_ + input.frameSeconds * input.timeFactor;
        replayTime_ = (input.shotsOnReplay && input.nextShotReplayTime >= 0.0 &&
                       replayTime_ < input.nextShotReplayTime && advanced > input.nextShotReplayTime)
                          ? input.nextShotReplayTime
                          : advanced;
    }
    if (input.singleStep && replayFrame_ != kNoFrame && replayFrame_ + 1 < frames.size()) {
        replayTime_ = frames[replayFrame_ + 1].simTime;
    }

    if (input.seekTo >= 0.0) {
        const double clamped = std::clamp(input.seekTo, startTime, endTime);
        resetPlayback(clamped, SessionResetReason::ReplaySeek, out);
    } else if (replayTime_ > endTime) {
        resetPlayback(startTime, SessionResetReason::ReplayLoop, out);
    }

    // O(log N) binary search for target frame (especially fast on multi-thousand-frame timeline seeks).
    std::size_t target = recording_.findFrameIndex(replayTime_);
    if (target == ipc::Recording::kNoFrame) target = 0;
    if (replayFrame_ != kNoFrame && target < replayFrame_) target = replayFrame_;

    if (target != replayFrame_) {
        const std::size_t from = (replayFrame_ == kNoFrame) ? 0 : replayFrame_ + 1;
        if (from == 0) out.tableChanged = true;

        for (std::size_t f = from; f <= target; ++f) {
            if (!frames[f].tableChanges.empty()) out.tableChanged = true;
            for (const auto& [slot, row] : frames[f].tableChanges) {
                if (slot >= slots_) continue;
                alive_[slot] = row.alive;
                auto& desc = slotDescriptors_[slot];
                desc.id = row.id;
                desc.generation = row.generation;
                desc.alive = row.alive != 0;
                desc.controlLevel = row.controlLevel;
                desc.name.assign(row.name, ::strnlen(row.name, ipc::kNameLength));
                desc.type.assign(row.type, ::strnlen(row.type, ipc::kTypeLength));
                desc.model.assign(row.model, ::strnlen(row.model, ipc::kPathLength));

                meta_[slot].alive = desc.alive;
                meta_[slot].name = desc.name;
                meta_[slot].type = desc.type;
                meta_[slot].level = ipc::controlLevelName(row.controlLevel);

                if (finGenerationSeen_[slot] != row.generation) {
                    finGenerationSeen_[slot] = row.generation;
                    out.resetGenerationSlots.push_back(slot);
                }
                if (desc.alive && visualVehicleSeen_[slot] != row.id) {
                    visualVehicleSeen_[slot] = row.id;
                    out.newEntitySlots.push_back(slot);
                }
            }

            for (const auto& [slot, stores] : frames[f].storeChanges) {
                if (slot >= slots_) continue;
                out.storeUpdates.push_back(StoreSlotUpdate{
                    slot,
                    carriedStoresOf(stores.data(), stores.size()),
                    bayDoorsOf(stores.data(), stores.size()),
                });
            }

            // On a seek/loop rebuild from frame 0 (replayFrame_ == kNoFrame), only emit live instantaneous
            // engagement events on the target frame itself so seeking to t=60 s never detonates all historical
            // t=0..59 s explosions and shockwaves simultaneously!
            if (f == target || replayFrame_ != kNoFrame) {
                for (const auto& e : frames[f].events) {
                    out.events.push_back(e);
                }
            }

            if (frames[f].environment) {
                replayEnvironment_ = frames[f].environment;
            }
        }

        replayFrame_ = target;
        const auto& frame = frames[target];

        out.hasWeaponControlsUpdate = true;
        out.weaponControlsSimTime = frame.simTime;
        out.weaponControls = filterRecordedWeaponControls(frame);

        // Invariant: always zero every unpopulated or dead slot before populating active samples
        // so newly spawned or loop-reset entities can never interpolate from stale coordinates.
        rawBatch_.states.assign(slots_, sim::VehicleState{});
        for (auto& st : flightStatus_) st = ipc::FlightStatus{};
        for (auto& ff : fuelFlows_) ff.fill(0.0);

        for (const auto& [slot, sample] : frame.samples) {
            if (slot >= slots_ || !alive_[slot]) continue;
            rawBatch_.states[slot] = drawnStateFromCg(sample.state, sample.derived);
            for (std::size_t k = 0; k < fuelFlows_[slot].size(); ++k) {
                fuelFlows_[slot][k] = sample.derived[ipc::kDerivedFuelFlowKgS + k];
            }
            std::copy(sample.derived, sample.derived + ipc::kDerivedCount, flightStatus_[slot].derived);
        }

        rawBatch_.simTime = frame.simTime;
        rawBatch_.wallNs = 0;
        ++rawBatch_.sequence;
        hasBatch_ = true;
        out.newBatch = true;
        interpolator_.push(rawBatch_);

        if (input.shotsOnReplay && target + 1 < frames.size()) {
            aheadBatch_ = rawBatch_;
            aheadBatch_.states.assign(slots_, sim::VehicleState{});
            for (const auto& [slot, sample] : frames[target + 1].samples) {
                if (slot < slots_) {
                    aheadBatch_.states[slot] = drawnStateFromCg(sample.state, sample.derived);
                }
            }
            aheadBatch_.simTime = frames[target + 1].simTime;
            out.hasWeaponControlsAhead = true;
            out.weaponControlsAheadSimTime = aheadBatch_.simTime;
            out.weaponControlsAhead = filterRecordedWeaponControls(frames[target + 1]);
            interpolator_.push(aheadBatch_);
        }
    }

    if (hasBatch_) {
        if (input.shotsOnReplay) {
            interpolator_.updateAt(replayTime_);
        } else {
            interpolator_.update(input.frameSeconds, input.timeFactor, input.paused);
        }

        out.hasBatch = true;
        out.simTime = rawBatch_.simTime;
        out.sequence = rawBatch_.sequence;
        out.rawBatch = &rawBatch_;
        out.drawnStates = input.interpolate
            ? Span<const sim::VehicleState>(interpolator_.states())
            : Span<const sim::VehicleState>(rawBatch_.states);
        out.renderTime = input.shotsOnReplay
            ? replayTime_
            : (input.interpolate && std::isfinite(interpolator_.renderSimTime())
                   ? interpolator_.renderSimTime()
                   : rawBatch_.simTime);

        if (!debrisReplay_.empty() && debrisReplay_.atTime(out.renderTime, activeDebrisFrame_, input.interpolate)) {
            out.debrisFrame = &activeDebrisFrame_;
        }
        if (!combatVfxReplay_.empty() && combatVfxReplay_.atTime(out.renderTime, activeCombatVfxFrame_, input.interpolate)) {
            out.combatVfxFrame = &activeCombatVfxFrame_;
        }
        if (!tacticalReplay_.empty() && tacticalReplay_.atTime(out.renderTime, activeTacticalFrame_, input.interpolate)) {
            out.tacticalFrame = &activeTacticalFrame_;
        }
        if (!avionicsReplay_.empty() && avionicsReplay_.atTime(out.renderTime, activeAvionicsFrame_)) {
            out.avionicsFrame = &activeAvionicsFrame_;
        }
    }

    out.displaySimTime = replayTime_;
    out.alive = &alive_;
    out.slots = &slotDescriptors_;
    out.vehicleMeta = &meta_;
    out.flightStatus = &flightStatus_;
    out.fuelFlows = &fuelFlows_;
    out.environment = replayEnvironment_;
    out.hasReplayRange = true;
    out.replayStart = startTime;
    out.replayEnd = endTime;
    out.throughput = 0.0;
    out.interpMetrics = InterpolatorMetrics{
        interpolator_.renderSimTime(),
        interpolator_.oldestSimTime(),
        interpolator_.newestSimTime(),
        interpolator_.newestWallNs(),
        interpolator_.pace(),
        interpolator_.ringSize(),
    };
}

void ReplaySessionSource::syncMissionGui(ui::MissionGui& gui,
                                         int selectedSlot,
                                         const std::string& followName,
                                         const std::string& followType,
                                         const sim::VehicleState* target,
                                         const ipc::TacticalOverlayFrameV1* tactical,
                                         double simTime,
                                         const ipc::AvionicsShowcaseFrameV1* avionics) {
    gui.updateReplay(tactical, target, selectedSlot, followName, followType, simTime, avionics);
}

void ReplaySessionSource::syncWeaponDiagnostics(ui::WeaponDiagnosticsGui& gui,
                                                int /*selectedSlot*/,
                                                bool /*paused*/) {
    const auto& frames = recording_.frames();
    if (replayFrame_ < frames.size()) {
        const double nativeTime = frames[replayFrame_].simTime;
        // Re-check even while paused at the same native frame so capture invalidation clears retained GUI state.
        if (!lastWeaponDiagnosticsTime_ || *lastWeaponDiagnosticsTime_ != nativeTime || weaponDiagnosticsLoaded_) {
            if (weaponDiagnosticsLoaded_ && weaponDiagnosticsReplay_ && weaponDiagnosticsScratch_ &&
                weaponDiagnosticsReplay_->atTime(nativeTime, *weaponDiagnosticsScratch_)) {
                gui.setReplayFrame(*weaponDiagnosticsScratch_, weaponDiagnosticsScratch_->worldFrame, nativeTime);
            } else {
                gui.setReplayUnavailable(0, nativeTime);
            }
            lastWeaponDiagnosticsTime_ = nativeTime;
        }
    } else {
        gui.setReplayUnavailable(0, replayTime_);
    }
}

} // namespace fsim::app
