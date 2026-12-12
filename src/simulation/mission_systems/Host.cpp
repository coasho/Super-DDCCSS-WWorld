#include "simulation/mission_systems/Host.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsim::ms {

namespace {

constexpr std::size_t kEndedKept = 64;
// A card without them (its family's model not built yet) still warms up and tests: these, until its card says
constexpr double kDefaultWarmUpS = 0.0, kDefaultBitS = 0.0;

} // namespace

namespace {

/// A payload's radar stream from the host's seed.
std::uint64_t radarSeed(std::uint64_t seed, std::uint16_t payload) noexcept {
    std::uint64_t z = seed + 0x9E3779B97F4A7C15ull * (payload + 1ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

Reason unavailableFor(PayloadState state) noexcept {
    switch (state) {
    case PayloadState::Off: return Reason::PayloadOff;
    case PayloadState::Starting: return Reason::PayloadStarting;
    case PayloadState::Standby: return Reason::PayloadStandby;
    case PayloadState::Bit: return Reason::BitInProgress;
    case PayloadState::Failed: return Reason::PayloadFailed;
    default: return Reason::None;
    }
}

constexpr double kPi = 3.14159265358979323846;
constexpr std::uint64_t kModelStream = 0x6D6F64656C73ull; // (the models' streams apart from the radars')

} // namespace

void Host::bind(std::uint32_t vehicle, std::shared_ptr<const Fit> fit, std::uint64_t seed) {
    vehicle_ = vehicle;
    fit_ = std::move(fit);
    payloads_.clear(), state_.clear(), cards_.clear(), capabilities_.clear(), ids_.clear(), control_.clear(), statusCapability_.clear();
    radars_.clear(), amtiCapability_.clear(), eaCapability_.clear(), poCapability_.clear(), taskCapability_.clear(), models_.clear(), modelRng_.clear();
    salvos_.clear(), dispenseRequests_.clear();
    live_.clear(), ended_.clear();
    strikeCapability_.clear(), storeCapability_.clear(), stores_.clear(), storeInfo_.clear(), strikes_.clear(), endedStrikes_.clear(),
        releases_.clear(), carriage_.clear(), lostStations_.clear();
    gunShedKg_ = 0.0;
    gunMassRevision_ = 0;
    mainBusPowered_ = true;
    ++storeRevision_;
    if (!fit_) return;
    for (const auto& entry : fit_->payloads) {
        const auto it = fit_->cards.find(entry.card);
        if (it == fit_->cards.end()) continue;
        const Card& card = *it->second;
        PayloadInfo p;
        p.index = static_cast<std::uint16_t>(payloads_.size());
        p.name = entry.name.c_str();
        p.card = card.id.c_str();
        p.designation = card.designation.c_str();
        p.summary = card.summary.c_str();
        p.family = card.family;
        p.count = entry.count;
        const auto source = fit_->sources.find(entry.source);
        p.source = source == fit_->sources.end() ? "" : source->second.title.c_str();
        payloads_.push_back(p);
        state_.emplace_back();
        cards_.push_back(&card);
        const radar::Spec spec = radar::specOf(card);
        radars_.push_back(spec.ok ? std::make_unique<radar::Radar>(spec, radarSeed(seed, p.index)) : nullptr);
        models_.push_back(spec.ok ? nullptr : makeModel(card, static_cast<std::uint16_t>(p.count)));
        modelRng_.emplace_back(radarSeed(seed ^ kModelStream, p.index));
        amtiCapability_.push_back(-1);
        eaCapability_.push_back(-1);
        poCapability_.push_back(-1);
        taskCapability_.push_back(-1);
        strikeCapability_.push_back(-1), storeCapability_.push_back(-1);
    }
    // the instance ids first, so their strings do not move as the list grows
    for (const auto& p : payloads_)
        for (const CapabilityType type : capabilitiesOf(p.family)) ids_.push_back(std::string(capabilityTypeId(type)) + ":" + p.name);
    std::size_t k = 0;
    for (const auto& p : payloads_) {
        for (const CapabilityType type : capabilitiesOf(p.family)) {
            CapabilityInfo c;
            c.index = static_cast<std::uint16_t>(capabilities_.size());
            c.payload = p.index;
            c.type = type;
            c.id = ids_[k++].c_str();
            c.support = capabilitySupport(type, c.stage);
            if (type == CapabilityType::Amti && radars_[p.index]) { // (a radar its card describes: modelled)
                c.support = control::Support::Supported, c.stage = 0;
                amtiCapability_[p.index] = static_cast<int>(capabilities_.size());
            }
            // a warning receiver (MS-9a): its emitter contacts modelled
            if (type == CapabilityType::Esm && models_[p.index]) c.support = control::Support::Supported, c.stage = 0;
            // electronic attack RF jammers and programmed countermeasures salvos (MS-9b / SIM-M05)
            if (type == CapabilityType::ElectronicAttack &&
                ((p.family == Family::ElectronicAttack && models_[p.index]) || p.family == Family::Countermeasures)) {
                c.support = control::Support::Supported, c.stage = 0;
                eaCapability_[p.index] = static_cast<int>(capabilities_.size());
            }
            // passive & active optical/IR sensors (MS-10 / SIM-M06)
            if (type == CapabilityType::PassiveOptical && p.family == Family::PassiveOptical && models_[p.index]) {
                c.support = control::Support::Supported, c.stage = 0;
                poCapability_[p.index] = static_cast<int>(capabilities_.size());
            }
            // MS-11 remaining families: weather radar, SAR, SMTI, PNT, comm terminal (SIM-M07)
            if (models_[p.index] &&
                ((type == CapabilityType::WeatherRadar && p.family == Family::WeatherRadar) ||
                 (type == CapabilityType::Sar && p.family == Family::Sar) ||
                 (type == CapabilityType::Smti && p.family == Family::Smti) ||
                 (type == CapabilityType::Pnt && p.family == Family::Pnt) ||
                 (type == CapabilityType::CommTerminal && p.family == Family::CommTerminal))) {
                c.support = control::Support::Supported, c.stage = 0;
                if (type == CapabilityType::WeatherRadar || type == CapabilityType::Sar || type == CapabilityType::Smti) {
                    taskCapability_[p.index] = static_cast<int>(capabilities_.size());
                }
            }
            // Aircraft guns (MS-9c / SIM-M10): Strike capability backed by GunModel
            if (models_[p.index] && type == CapabilityType::Strike && p.family == Family::Gun) {
                c.support = control::Support::Supported, c.stage = 0;
                taskCapability_[p.index] = static_cast<int>(capabilities_.size());
            }
            // Special-mission operational capabilities: aerial refueling, airborne comm relay, cargo airdrop
            if (models_[p.index] &&
                ((type == CapabilityType::Refuel && p.family == Family::Refuel) ||
                 (type == CapabilityType::CommRelay && p.family == Family::CommRelay) ||
                 (type == CapabilityType::CargoDelivery && p.family == Family::CargoDelivery))) {
                c.support = control::Support::Supported, c.stage = 0;
                taskCapability_[p.index] = static_cast<int>(capabilities_.size());
            }
            // Native store lifecycle, engagements and advisory launch zones exist. The original calibrated
            // weapon and launch-zone acceptance remains partial (MS-7/MS-8).
            if (p.family == Family::StoreStation && !cards_[p.index]->stations.empty() &&
                (type == CapabilityType::Strike || type == CapabilityType::StoreManagement)) {
                c.support = control::Support::Partial, c.stage = 7;
                c.missing = type == CapabilityType::Strike ? "calibrated weapon performance and seeker/fuze fidelity (MS-7)"
                                                          : "validated launch-zone envelopes (MS-8)";
                (type == CapabilityType::Strike ? strikeCapability_ : storeCapability_)[p.index] = static_cast<int>(capabilities_.size());
            }
            if (type == CapabilityType::Status) statusCapability_.push_back(capabilities_.size());
            capabilities_.push_back(c);
        }
    }
    control_.resize(capabilities_.size());
    rebuildStoreInfo(); // (its stations empty: a scenario loads them - loadLoadout, load - before or during flight)
}

Reason Host::unavailableReason(PayloadState state) noexcept { return unavailableFor(state); }

void Host::reseed(std::uint64_t seed) {
    for (std::uint16_t i = 0; i < radars_.size(); ++i)
        if (radars_[i]) radars_[i]->reseed(radarSeed(seed, i));
    for (std::uint16_t i = 0; i < modelRng_.size(); ++i) modelRng_[i] = Rng(radarSeed(seed ^ kModelStream, i));
}

const Card* Host::card(std::uint16_t payload) const noexcept { return payload < cards_.size() ? cards_[payload] : nullptr; }

int Host::find(std::string_view id) const noexcept {
    for (std::size_t i = 0; i < capabilities_.size(); ++i)
        if (id == capabilities_[i].id) return static_cast<int>(i);
    return -1;
}

Reason Host::refusal(std::string_view id) noexcept {
    const std::string_view type = id.substr(0, id.find(':'));
    for (std::size_t i = 0; i < static_cast<std::size_t>(CapabilityType::Count); ++i)
        if (type == capabilityTypeId(static_cast<CapabilityType>(i))) return Reason::NotSupported;
    return Reason::UnknownCapability;
}

CapabilityStatus Host::status(std::size_t capability) const noexcept {
    CapabilityStatus out;
    if (capability >= capabilities_.size()) {
        out.availability = control::Availability::Unavailable;
        out.reason = Reason::UnknownCapability;
        return out;
    }
    const CapabilityInfo& c = capabilities_[capability];
    if (c.support == control::Support::NotImplemented || c.support == control::Support::NotSupported) {
        out.availability = control::Availability::Unavailable;
        out.reason = c.support == control::Support::NotImplemented ? Reason::NotImplemented : Reason::NotSupported;
        return out;
    }
    if (control_[capability].restricted != control::Availability::Available) {
        out.availability = control_[capability].restricted;
        out.reason = Reason::Restricted;
        return out;
    }
    const Payload& p = state_[c.payload];
    if (p.state == PayloadState::Failed) {
        out.availability = control::Availability::Faulted;
        out.reason = Reason::PayloadFailed;
        return out;
    }
    if (c.type == CapabilityType::Status) return out; // (it commands the payload's state: always, unless failed)
    if (!mainBusPowered_ && requiresMainBus(payloads_[c.payload].family)) {
        out.availability = control::Availability::TemporarilyUnavailable;
        out.reason = Reason::Restricted;
        return out;
    }
    switch (p.state) {
    case PayloadState::Operate: break;
    case PayloadState::Off: out.availability = control::Availability::TemporarilyUnavailable, out.reason = Reason::PayloadOff; break;
    case PayloadState::Starting:
        out.availability = control::Availability::TemporarilyUnavailable, out.reason = Reason::PayloadStarting, out.nextAvailableS = p.until;
        break;
    case PayloadState::Standby: out.availability = control::Availability::TemporarilyUnavailable, out.reason = Reason::PayloadStandby; break;
    case PayloadState::Bit:
        out.availability = control::Availability::TemporarilyUnavailable, out.reason = Reason::BitInProgress, out.nextAvailableS = p.until;
        break;
    default: break;
    }
    return out;
}

Reason Host::admit(std::size_t capability, const CommandOptions& options) const noexcept {
    const CapabilityStatus s = status(capability);
    if (s.availability != control::Availability::Available) return s.reason;
    if (options.source == control::Source::Policy && mode_ == control::ControlMode::Granted) {
        const Control& c = control_[capability];
        if (!c.granted) return Reason::NotGranted;
        if (c.holder != options.controller) return Reason::AuthorityHeld;
    }
    return Reason::None;
}

ActivityRecord* Host::live(ActivityId id) noexcept {
    for (auto& a : live_)
        if (a.id == id) return &a;
    return nullptr;
}

ActivityRecord& Host::start(std::size_t capability, std::uint16_t payload, const CommandOptions& options, double simTime) {
    ActivityRecord a;
    a.id = (static_cast<ActivityId>(vehicle_) << 32) | (kActivityBit | ++serial_);
    a.capability = static_cast<std::uint16_t>(capability);
    a.payload = payload;
    a.source = options.source;
    a.controller = options.controller;
    a.commandId = options.commandId;
    a.state = control::ActivityState::Active;
    a.startTime = simTime;
    a.percent = 0.0;
    live_.push_back(a);
    return live_.back();
}

void Host::end(ActivityId id, control::ActivityState state, Reason reason, double simTime) {
    for (auto it = live_.begin(); it != live_.end(); ++it)
        if (it->id == id) {
            ActivityRecord a = *it;
            a.state = state;
            a.reason = reason;
            a.endTime = simTime;
            if (state == control::ActivityState::Completed) a.percent = 100.0;
            live_.erase(it);
            ended_.push_front(a);
            if (ended_.size() > kEndedKept) ended_.pop_back();
            for (std::size_t i = 0; i < state_.size(); ++i) {
                Payload& p = state_[i];
                if (p.activity == id) p.activity = 0;
                if (p.amti == id) { // (its radar stops searching)
                    p.amti = 0;
                    if (radars_[i]) radars_[i]->stop();
                }
                if (p.task == id) { // (its EA jammer or countermeasure salvo stops)
                    p.task = 0;
                    if (models_[i]) models_[i]->stop(simTime);
                }
            }
            salvos_.erase(std::remove_if(salvos_.begin(), salvos_.end(),
                                         [id](const Salvo& s) { return s.id == id; }),
                          salvos_.end());
            endStrike(id);
            return;
        }
}

void Host::setState(std::uint16_t payload, PayloadState state) {
    state_[payload].state = state;
    payloads_[payload].state = state;
    // a radar switched off, or failed, loses its track files
    if ((state == PayloadState::Off || state == PayloadState::Failed) && payload < radars_.size() && radars_[payload]) radars_[payload]->clearTracks();
    // a search ends as its payload stops operating (a failure fails it)
    if (state != PayloadState::Operate && state_[payload].amti)
        end(state_[payload].amti, state == PayloadState::Failed ? control::ActivityState::Failed : control::ActivityState::Canceled,
            unavailableFor(state), now_);
    // a payload task (EA jammer or countermeasures salvo) ends as its payload stops operating
    if (state != PayloadState::Operate && state_[payload].task)
        end(state_[payload].task, state == PayloadState::Failed ? control::ActivityState::Failed : control::ActivityState::Canceled,
            unavailableFor(state), now_);
    // a model's payload no longer operating: what it held is gone
    if (state != PayloadState::Operate && payload < models_.size() && models_[payload]) models_[payload]->idle(now_);
    stationStateChanged(payload, state);
}

CommandResult Host::submit(const StateCommand& command, const CommandOptions& options, double simTime) {
    now_ = simTime;
    CommandResult r;
    r.commandId = options.commandId;
    if (command.payload >= payloads_.size()) return r.reason = Reason::UnknownPayload, r;
    if (command.state != PayloadState::Off && command.state != PayloadState::Standby && command.state != PayloadState::Operate)
        return r.reason = Reason::InvalidParameter, r;
    if (command.state != PayloadState::Off && !mainBusPowered_ && requiresMainBus(payloads_[command.payload].family))
        return r.reason = Reason::Restricted, r;
    const std::size_t capability = statusCapability_[command.payload];
    if ((r.reason = admit(capability, options)) != Reason::None) return r;
    Payload& p = state_[command.payload];
    const PayloadState now = p.state == PayloadState::Starting ? p.target : p.state == PayloadState::Bit ? p.beforeBit : p.state;
    if (now == command.state && p.state != PayloadState::Bit) return r.reason = Reason::AlreadyInState, r;
    if (p.activity) end(p.activity, control::ActivityState::Canceled, Reason::Superseded, simTime); // (a newer state command, or a BIT, gives way)
    ActivityRecord& a = start(capability, command.payload, options, simTime);
    r.status = control::CommandStatus::Accepted;
    r.activity = a.id;
    if (command.state == PayloadState::Off) {
        setState(command.payload, PayloadState::Off);
        end(a.id, control::ActivityState::Completed, Reason::GoalReached, simTime);
        return r;
    }
    if (p.state == PayloadState::Off) { // powered up: it warms up first
        const double warmUp = cards_[command.payload]->value("warm_up_s", kDefaultWarmUpS);
        p.since = simTime, p.until = simTime + warmUp, p.target = command.state;
        setState(command.payload, PayloadState::Starting);
        p.activity = a.id;
        if (warmUp <= 0.0) step(simTime);
        return r;
    }
    if (p.state == PayloadState::Starting) { // already warming up: only where it goes changes
        p.target = command.state;
        p.activity = a.id;
        return r;
    }
    setState(command.payload, command.state); // between standby and operate: at once (a BIT under way is abandoned)
    end(a.id, control::ActivityState::Completed, Reason::GoalReached, simTime);
    return r;
}

CommandResult Host::submit(const BitCommand& command, const CommandOptions& options, double simTime) {
    now_ = simTime;
    CommandResult r;
    r.commandId = options.commandId;
    if (command.payload >= payloads_.size()) return r.reason = Reason::UnknownPayload, r;
    const std::size_t capability = statusCapability_[command.payload];
    if ((r.reason = admit(capability, options)) != Reason::None) return r;
    Payload& p = state_[command.payload];
    if (p.state == PayloadState::Off) return r.reason = Reason::PayloadOff, r;
    if (p.state == PayloadState::Starting) return r.reason = Reason::PayloadStarting, r;
    if (p.state == PayloadState::Bit) return r.reason = Reason::BitInProgress, r;
    if (p.activity) end(p.activity, control::ActivityState::Canceled, Reason::Superseded, simTime);
    ActivityRecord& a = start(capability, command.payload, options, simTime);
    r.status = control::CommandStatus::Accepted;
    r.activity = a.id;
    p.beforeBit = p.state;
    p.since = simTime, p.until = simTime + cards_[command.payload]->value("bit_s", kDefaultBitS);
    p.activity = a.id;
    setState(command.payload, PayloadState::Bit);
    if (p.until <= simTime) step(simTime);
    return r;
}

CommandResult Host::submit(const AmtiCommand& command, const CommandOptions& options, double simTime) {
    now_ = simTime;
    CommandResult r;
    r.commandId = options.commandId;
    if (command.payload >= payloads_.size()) return r.reason = Reason::UnknownPayload, r;
    const int capability = amtiCapability_[command.payload];
    if (capability < 0) return r.reason = Reason::NotSupported, r;
    if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
    radar::Radar& radar = *radars_[command.payload];
    const bool rotodome = radar.spec().rotationRpm > 0.0;
    const bool finite = std::isfinite(command.azimuthCentreRad) && std::isfinite(command.azimuthHalfWidthRad) &&
                        std::isfinite(command.elevationCentreRad) && std::isfinite(command.rangeScaleM);
    const bool tall = std::isfinite(command.elevationHalfWidthRad); // (the volume's height given: its bars from it)
    bool valid = finite && command.azimuthHalfWidthRad > 0.0 && command.rangeScaleM > 0.0 &&
                 (tall ? command.elevationHalfWidthRad > 0.0 : command.bars >= 1 && command.bars <= 8) &&
                 static_cast<unsigned>(command.mode) <= static_cast<unsigned>(AmtiMode::SingleTargetTrack) &&
                 static_cast<unsigned>(command.task) <= static_cast<unsigned>(AmtiTask::Track);
    const bool scans = command.mode == AmtiMode::RangeWhileSearch || command.mode == AmtiMode::TrackWhileScan; // (medium PRF: it tracks)
    if (valid) switch (command.task) {
        case AmtiTask::Volume:
            valid = command.mode != AmtiMode::SingleTargetTrack && rotodome == (command.mode == AmtiMode::Surveillance) &&
                    command.track == 0 && !command.illuminate;
            break;
        case AmtiTask::Cued: // (a fighter's radar; or electronic AEW&C MESA sector stare in Surveillance mode)
            valid = (!rotodome && scans) ||
                    (rotodome && radar.spec().aperture.electronic && radar.spec().sectorStareBoostDb > 0.0 &&
                     command.mode == AmtiMode::Surveillance && command.track == 0 && !command.illuminate);
            break;
        case AmtiTask::Track: // (a fighter's radar; its scan kept on the track, or every dwell on it - and then it may light it)
            valid = !rotodome && (command.mode == AmtiMode::TrackWhileScan || command.mode == AmtiMode::SingleTargetTrack) &&
                    command.track != 0 && (!command.illuminate || command.mode == AmtiMode::SingleTargetTrack);
            break;
        }
    if (!valid) return r.reason = Reason::InvalidParameter, r;
    if (command.track != 0 && !radar.hasTrack(command.track)) return r.reason = Reason::UnknownTrack, r;
    Payload& p = state_[command.payload];
    if (p.amti) end(p.amti, control::ActivityState::Canceled, Reason::Superseded, simTime);
    ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
    a.percent = std::numeric_limits<double>::quiet_NaN(); // (a search has no end to measure against)
    p.amti = a.id;
    radar::Search s;
    s.mode = command.mode;
    s.azimuthCentreRad = command.azimuthCentreRad;
    s.azimuthHalfWidthRad = command.azimuthHalfWidthRad;
    s.elevationCentreRad = command.elevationCentreRad;
    s.bars = command.bars;
    s.rangeScaleM = command.rangeScaleM;
    s.signalLevel = command.signalLevel;
    s.task = command.task;
    s.track = command.track;
    s.elevationHalfWidthRad = command.elevationHalfWidthRad;
    s.illuminate = command.illuminate;
    s.sectorStare = (rotodome && command.task == AmtiTask::Cued && command.mode == AmtiMode::Surveillance &&
                     radar.spec().aperture.electronic && radar.spec().sectorStareBoostDb > 0.0);
    radar.search(s, simTime);
    r.status = control::CommandStatus::Accepted;
    r.activity = a.id;
    return r;
}

CommandResult Host::submit(const PayloadTask& command, const CommandOptions& options, double simTime) {
    now_ = simTime;
    CommandResult r;
    r.commandId = options.commandId;
    if (command.payload >= payloads_.size()) return r.reason = Reason::UnknownPayload, r;
    const PayloadInfo& info = payloads_[command.payload];
    if (command.kind == TaskKind::Jam) {
        if (info.family != Family::ElectronicAttack) return r.reason = Reason::NotSupported, r;
        const int capability = eaCapability_[command.payload];
        if (capability < 0 || !models_[command.payload]) return r.reason = Reason::NotImplemented, r;
        if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
        std::optional<Contact> heldContact;
        if (command.contact != 0) {
            const std::uint16_t srcPayload = static_cast<std::uint16_t>(command.contact >> 48);
            const auto srcContacts = contacts(srcPayload);
            for (const Contact& c : srcContacts) {
                if (c.id == command.contact) {
                    heldContact = c;
                    break;
                }
            }
            if (!heldContact) return r.reason = Reason::UnknownContact, r;
        }
        Payload& p = state_[command.payload];
        const Reason br = models_[command.payload]->begin(command, simTime);
        if (br != Reason::None) return r.reason = br, r;
        if (heldContact) {
            models_[command.payload]->followed(&*heldContact);
            if (models_[command.payload]->finished() != Reason::None) {
                models_[command.payload]->stop(simTime);
                return r.reason = Reason::InvalidParameter, r;
            }
        }
        if (p.task) {
            const ActivityId prev = p.task;
            p.task = 0; // avoid stopping the newly started model inside end()
            end(prev, control::ActivityState::Canceled, Reason::Superseded, simTime);
        }
        ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
        a.percent = models_[command.payload]->percent();
        p.task = a.id;
        r.status = control::CommandStatus::Accepted;
        r.activity = a.id;
        return r;
    }
    if (command.kind == TaskKind::Dispense) {
        if (info.family != Family::Countermeasures) return r.reason = Reason::NotSupported, r;
        const int capability = eaCapability_[command.payload];
        if (capability < 0) return r.reason = Reason::NotImplemented, r;
        if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
        if (command.chaff < 0 || command.flares < 0 || (command.chaff == 0 && command.flares == 0) ||
            command.salvos < 1 || !std::isfinite(command.intervalS) || command.intervalS < 0.0 ||
            (std::isfinite(command.durationS) && !(command.durationS > 0.0))) {
            return r.reason = Reason::InvalidParameter, r;
        }
        Payload& p = state_[command.payload];
        if (p.task) end(p.task, control::ActivityState::Canceled, Reason::Superseded, simTime);
        ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
        a.percent = 0.0;
        p.task = a.id;
        Salvo s;
        s.id = a.id;
        s.payload = command.payload;
        s.chaffPerSalvo = command.chaff;
        s.flaresPerSalvo = command.flares;
        s.totalSalvos = command.salvos;
        s.intervalS = command.intervalS;
        s.nextSalvoAt = simTime;
        s.endAt = std::isfinite(command.durationS) ? (simTime + command.durationS) : std::numeric_limits<double>::infinity();
        salvos_.push_back(s);
        r.status = control::CommandStatus::Accepted;
        r.activity = a.id;
        return r;
    }
    if (command.kind == TaskKind::Search || command.kind == TaskKind::Track) {
        const bool isOptical = (info.family == Family::PassiveOptical);
        const bool isAuxSearch = (command.kind == TaskKind::Search) &&
                                 (info.family == Family::WeatherRadar || info.family == Family::Smti);
        if (!isOptical && !isAuxSearch) return r.reason = Reason::NotSupported, r;
        const int capability = isOptical ? poCapability_[command.payload] : taskCapability_[command.payload];
        if (capability < 0 || !models_[command.payload]) return r.reason = Reason::NotImplemented, r;
        if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
        std::optional<Contact> heldContact;
        if (command.kind == TaskKind::Track) {
            if (command.contact == 0) return r.reason = Reason::InvalidParameter, r;
            const std::uint16_t srcPayload = static_cast<std::uint16_t>(command.contact >> 48);
            const auto srcContacts = contacts(srcPayload);
            for (const Contact& c : srcContacts) {
                if (c.id == command.contact) {
                    heldContact = c;
                    break;
                }
            }
            if (!heldContact) return r.reason = Reason::UnknownContact, r;
        }
        Payload& p = state_[command.payload];
        const Reason br = models_[command.payload]->begin(command, simTime);
        if (br != Reason::None) return r.reason = br, r;
        if (heldContact) {
            models_[command.payload]->followed(&*heldContact);
            if (models_[command.payload]->finished() != Reason::None) {
                models_[command.payload]->stop(simTime);
                return r.reason = Reason::InvalidParameter, r;
            }
        }
        if (p.task) {
            const ActivityId prev = p.task;
            p.task = 0; // avoid stopping the newly started model inside end()
            end(prev, control::ActivityState::Canceled, Reason::Superseded, simTime);
        }
        ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
        a.percent = models_[command.payload]->percent();
        p.task = a.id;
        r.status = control::CommandStatus::Accepted;
        r.activity = a.id;
        return r;
    }
    if (command.kind == TaskKind::Image) {
        if (info.family != Family::Sar) return r.reason = Reason::NotSupported, r;
        const int capability = taskCapability_[command.payload];
        if (capability < 0 || !models_[command.payload]) return r.reason = Reason::NotImplemented, r;
        if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
        Payload& p = state_[command.payload];
        const Reason br = models_[command.payload]->begin(command, simTime);
        if (br != Reason::None) return r.reason = br, r;
        if (p.task) {
            const ActivityId prev = p.task;
            p.task = 0;
            end(prev, control::ActivityState::Canceled, Reason::Superseded, simTime);
        }
        ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
        a.percent = models_[command.payload]->percent();
        p.task = a.id;
        r.status = control::CommandStatus::Accepted;
        r.activity = a.id;
        return r;
    }
    if (command.kind == TaskKind::Fire) {
        if (info.family != Family::Gun) return r.reason = Reason::NotSupported, r;
        const int capability = taskCapability_[command.payload];
        if (capability < 0 || !models_[command.payload]) return r.reason = Reason::NotImplemented, r;
        if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
        Payload& p = state_[command.payload];
        const Reason br = models_[command.payload]->begin(command, simTime);
        if (br != Reason::None) return r.reason = br, r;
        if (p.task) {
            const ActivityId prev = p.task;
            p.task = 0;
            end(prev, control::ActivityState::Canceled, Reason::Superseded, simTime);
        }
        ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
        a.percent = models_[command.payload]->percent();
        p.task = a.id;
        r.status = control::CommandStatus::Accepted;
        r.activity = a.id;
        return r;
    }
    if (command.kind == TaskKind::Refuel || command.kind == TaskKind::Relay || command.kind == TaskKind::CargoDrop) {
        const bool match = (command.kind == TaskKind::Refuel && info.family == Family::Refuel) ||
                           (command.kind == TaskKind::Relay && info.family == Family::CommRelay) ||
                           (command.kind == TaskKind::CargoDrop && info.family == Family::CargoDelivery);
        if (!match) return r.reason = Reason::NotSupported, r;
        const int capability = taskCapability_[command.payload];
        if (capability < 0 || !models_[command.payload]) return r.reason = Reason::NotImplemented, r;
        if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
        Payload& p = state_[command.payload];
        const Reason br = models_[command.payload]->begin(command, simTime);
        if (br != Reason::None) return r.reason = br, r;
        if (p.task) {
            const ActivityId prev = p.task;
            p.task = 0;
            end(prev, control::ActivityState::Canceled, Reason::Superseded, simTime);
        }
        ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
        a.percent = models_[command.payload]->percent();
        p.task = a.id;
        r.status = control::CommandStatus::Accepted;
        r.activity = a.id;
        const Reason fin = models_[command.payload]->finished();
        if (fin != Reason::None) {
            const control::ActivityState st = (fin == Reason::GoalReached) ? control::ActivityState::Completed : control::ActivityState::Failed;
            end(a.id, st, fin, simTime);
        }
        return r;
    }
    if (static_cast<unsigned>(command.kind) >= static_cast<unsigned>(TaskKind::Count)) {
        return r.reason = Reason::InvalidParameter, r;
    }
    return r.reason = Reason::NotImplemented, r;
}

CommandResult Host::submit(const EaDeceptionCommandV1& command, const CommandOptions& options, double simTime) {
    now_ = simTime;
    CommandResult r;
    r.commandId = options.commandId;
    if (command.payload >= payloads_.size()) return r.reason = Reason::UnknownPayload, r;
    const PayloadInfo& info = payloads_[command.payload];
    if (info.family != Family::ElectronicAttack) return r.reason = Reason::NotSupported, r;
    const int capability = eaCapability_[command.payload];
    if (capability < 0 || !models_[command.payload]) return r.reason = Reason::NotImplemented, r;
    if ((r.reason = admit(static_cast<std::size_t>(capability), options)) != Reason::None) return r;
    std::optional<Contact> heldContact;
    if (command.contact != 0) {
        const std::uint16_t srcPayload = static_cast<std::uint16_t>(command.contact >> 48);
        const auto srcContacts = contacts(srcPayload);
        for (const Contact& c : srcContacts) {
            if (c.id == command.contact) {
                heldContact = c;
                break;
            }
        }
        if (!heldContact) return r.reason = Reason::UnknownContact, r;
    }
    Payload& p = state_[command.payload];
    const Reason br = models_[command.payload]->beginDeception(command, simTime);
    if (br != Reason::None) return r.reason = br, r;
    if (heldContact) {
        models_[command.payload]->followed(&*heldContact);
        if (models_[command.payload]->finished() != Reason::None) {
            models_[command.payload]->stop(simTime);
            return r.reason = Reason::InvalidParameter, r;
        }
    }
    if (p.task) {
        const ActivityId prev = p.task;
        p.task = 0;
        end(prev, control::ActivityState::Canceled, Reason::Superseded, simTime);
    }
    ActivityRecord& a = start(static_cast<std::size_t>(capability), command.payload, options, simTime);
    a.percent = models_[command.payload]->percent();
    p.task = a.id;
    r.status = control::CommandStatus::Accepted;
    r.activity = a.id;
    return r;
}

void Host::advanceSalvos(double simTime) {
    for (std::size_t i = salvos_.size(); i-- > 0;) {
        Salvo& s = salvos_[i];
        if (simTime > s.endAt + 1e-9) {
            const ActivityId id = s.id;
            end(id, control::ActivityState::Completed, Reason::GoalReached, simTime);
            continue;
        }
        if (s.chaffLeftInSalvo == 0 && s.flaresLeftInSalvo == 0 && s.salvosStarted < s.totalSalvos &&
            simTime + 1e-9 >= s.nextSalvoAt) {
            s.chaffLeftInSalvo = s.chaffExpended ? 0 : s.chaffPerSalvo;
            s.flaresLeftInSalvo = s.flareExpended ? 0 : s.flaresPerSalvo;
            ++s.salvosStarted;
            s.nextSalvoAt = simTime + s.intervalS;
        }
        if (s.chaffLeftInSalvo > 0 || s.flaresLeftInSalvo > 0) {
            bool flare = false;
            if (s.chaffLeftInSalvo > 0 && s.flaresLeftInSalvo > 0) {
                flare = s.preferFlareNext;
                s.preferFlareNext = !s.preferFlareNext;
            } else {
                flare = (s.flaresLeftInSalvo > 0);
            }
            dispenseRequests_.push_back({s.payload, s.id, flare});
        }
    }
}

std::vector<Host::DispenseRequest> Host::takeDispenseRequests() {
    std::vector<DispenseRequest> out;
    out.swap(dispenseRequests_);
    return out;
}

void Host::takeDispenseRequests(std::vector<DispenseRequest>& out) {
    out.clear();
    if (!dispenseRequests_.empty()) {
        out.swap(dispenseRequests_);
    }
}

void Host::dispenseResult(ActivityId activity, bool flare, Reason reason, double simTime) {
    for (auto& s : salvos_) {
        if (s.id != activity) continue;
        if (reason == Reason::None) {
            if (flare && s.flaresLeftInSalvo > 0) --s.flaresLeftInSalvo;
            else if (!flare && s.chaffLeftInSalvo > 0) --s.chaffLeftInSalvo;
            ++s.dispensedCount;
            const int totalWanted = (s.chaffPerSalvo + s.flaresPerSalvo) * s.totalSalvos;
            if (ActivityRecord* a = live(activity); a && totalWanted > 0) {
                a->percent = std::clamp(100.0 * static_cast<double>(s.dispensedCount) / static_cast<double>(totalWanted), 0.0, 100.0);
            }
        } else if (reason == Reason::Expended) {
            if (flare) s.flareExpended = true, s.flaresLeftInSalvo = 0;
            else s.chaffExpended = true, s.chaffLeftInSalvo = 0;
            const bool anyChaffLeft = s.chaffPerSalvo > 0 && !s.chaffExpended;
            const bool anyFlareLeft = s.flaresPerSalvo > 0 && !s.flareExpended;
            if (!anyChaffLeft && !anyFlareLeft) {
                end(activity, control::ActivityState::Failed, Reason::Expended, simTime);
            }
        } else if (reason != Reason::StoreBusy) {
            end(activity, control::ActivityState::Failed, reason, simTime);
        }
        return;
    }
}

void Host::finalizeSalvos(double simTime) {
    for (std::size_t i = salvos_.size(); i-- > 0;) {
        const Salvo& s = salvos_[i];
        if (s.salvosStarted >= s.totalSalvos && s.chaffLeftInSalvo == 0 && s.flaresLeftInSalvo == 0) {
            const ActivityId id = s.id;
            end(id, control::ActivityState::Completed, Reason::GoalReached, simTime);
        }
    }
}

void Host::takeBursts(std::vector<GunBurst>& out) {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i]) continue;
        GunBurst burst;
        if (models_[i]->takeBurst(burst) && burst.rounds > 0) {
            burst.payload = static_cast<std::uint16_t>(i);
            out.push_back(burst);
        }
    }
}

void Host::collectShedMass() {
    double shed = 0.0;
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i]) continue;
        const double kg = models_[i]->takeShedKg();
        if (kg > 0.0 && std::isfinite(kg)) shed += kg;
    }
    if (shed > 0.0) {
        gunShedKg_ += shed;
        ++gunMassRevision_;
    }
}

CommandResult Host::cancel(control::Caller caller, ActivityId id, double simTime) {
    now_ = simTime;
    CommandResult r;
    r.activity = id;
    ActivityRecord* a = live(id);
    if (!a) {
        r.reason = activity(id) ? Reason::ActivityEnded : Reason::UnknownActivity;
        return r;
    }
    r.commandId = a->commandId;
    if (static_cast<unsigned>(caller.source) < static_cast<unsigned>(a->source)) return r.reason = Reason::AuthorityHeld, r;
    if (caller.source == control::Source::Policy && mode_ == control::ControlMode::Granted && a->controller != caller.controller)
        return r.reason = Reason::AuthorityHeld, r;
    Payload& p = state_[a->payload];
    if (p.state == PayloadState::Starting) setState(a->payload, PayloadState::Off);     // a warm-up given up: off again
    else if (p.state == PayloadState::Bit) setState(a->payload, p.beforeBit);           // a BIT given up: as it was
    end(id, control::ActivityState::Canceled, Reason::Requested, simTime);
    r.status = control::CommandStatus::Canceled;
    return r;
}

Reason Host::setFailed(std::uint16_t payload, bool failed, double simTime) {
    now_ = simTime;
    if (payload >= payloads_.size()) return Reason::UnknownPayload;
    Payload& p = state_[payload];
    if (failed) {
        if (p.activity) end(p.activity, control::ActivityState::Failed, Reason::PayloadFailed, simTime);
        setState(payload, PayloadState::Failed);
    } else if (p.state == PayloadState::Failed) {
        setState(payload, PayloadState::Off);
    }
    return Reason::None;
}

bool Host::requiresMainBus(Family family) noexcept {
    switch (family) {
    case Family::AirRadar:
    case Family::Sar:
    case Family::Smti:
    case Family::WeatherRadar:
    case Family::GroundMapRadar:
    case Family::ElectronicAttack:
        return true;
    default:
        return false;
    }
}

void Host::setMainBusPower(bool powered, double simTime) {
    if (powered == mainBusPowered_) return;
    now_ = simTime;
    mainBusPowered_ = powered;
    if (powered) return;
    for (std::uint16_t i = 0; i < payloads_.size(); ++i) {
        if (!requiresMainBus(payloads_[i].family)) continue;
        Payload& p = state_[i];
        if (p.state == PayloadState::Off || p.state == PayloadState::Failed) continue;
        if (p.activity != 0) end(p.activity, control::ActivityState::Canceled, Reason::Restricted, simTime);
        setState(i, PayloadState::Off);
    }
}

const ActivityRecord* Host::activity(ActivityId id) const noexcept {
    for (const auto& a : live_)
        if (a.id == id) return &a;
    for (const auto& a : ended_)
        if (a.id == id) return &a;
    return nullptr;
}

std::vector<ActivityRecord> Host::activities() const {
    std::vector<ActivityRecord> out(live_.rbegin(), live_.rend());
    out.insert(out.end(), ended_.begin(), ended_.end());
    return out;
}

Reason Host::requestControl(std::size_t capability, control::ControllerId controller) {
    if (capability >= capabilities_.size()) return Reason::UnknownCapability;
    Control& c = control_[capability];
    if (!c.allowed) return Reason::NotAllowed;
    const CapabilityStatus s = status(capability);
    if (s.reason == Reason::NotImplemented || s.reason == Reason::NotSupported || s.reason == Reason::Restricted) return s.reason;
    if (c.granted && c.holder != controller) return Reason::AuthorityHeld;
    c.granted = true, c.holder = controller;
    return Reason::None;
}

Reason Host::releaseControl(std::size_t capability, control::ControllerId controller, double simTime) {
    if (capability >= capabilities_.size()) return Reason::UnknownCapability;
    Control& c = control_[capability];
    if (!c.granted || c.holder != controller) return Reason::NotGranted;
    c.granted = false;
    for (std::size_t i = live_.size(); i-- > 0;)
        if (live_[i].capability == capability && live_[i].source == control::Source::Policy && live_[i].controller == controller)
            end(live_[i].id, control::ActivityState::Canceled, Reason::Released, simTime);
    return Reason::None;
}

Reason Host::revokeControl(std::size_t capability, double simTime) {
    if (capability >= capabilities_.size()) return Reason::UnknownCapability;
    Control& c = control_[capability];
    c.granted = false;
    for (std::size_t i = live_.size(); i-- > 0;)
        if (live_[i].capability == capability && live_[i].source == control::Source::Policy)
            end(live_[i].id, control::ActivityState::Canceled, Reason::Revoked, simTime);
    return Reason::None;
}

Reason Host::setAllowed(std::size_t capability, bool allowed, double simTime) {
    if (capability >= capabilities_.size()) return Reason::UnknownCapability;
    control_[capability].allowed = allowed;
    if (!allowed && control_[capability].granted) revokeControl(capability, simTime);
    return Reason::None;
}

control::ControlStatus Host::controlStatus(std::size_t capability) const noexcept {
    control::ControlStatus out;
    if (capability >= capabilities_.size()) return out;
    out.allowed = control_[capability].allowed;
    out.granted = control_[capability].granted;
    out.holder = control_[capability].holder;
    return out;
}

Reason Host::setAvailability(std::size_t capability, control::Availability availability) {
    if (capability >= capabilities_.size()) return Reason::UnknownCapability;
    control_[capability].restricted = availability;
    return Reason::None;
}

void Host::step(double simTime) {
    now_ = simTime;
    advanceStrikes(simTime);
    advanceSalvos(simTime);
    for (std::uint16_t i = 0; i < state_.size(); ++i) {
        Payload& p = state_[i];
        if (p.state != PayloadState::Starting && p.state != PayloadState::Bit) continue;
        ActivityRecord* a = p.activity ? live(p.activity) : nullptr;
        const double span = p.until - p.since;
        if (a) a->percent = span > 0.0 ? std::clamp(100.0 * (simTime - p.since) / span, 0.0, 100.0) : 100.0;
        if (simTime + 1e-9 < p.until) continue;
        if (p.state == PayloadState::Starting) {
            setState(i, p.target);
            if (a) end(a->id, control::ActivityState::Completed, Reason::GoalReached, simTime);
        } else {
            setState(i, p.beforeBit); // (a BIT finds a fault only where one is injected: setFailed)
            if (a) end(a->id, control::ActivityState::Completed, Reason::GoalReached, simTime);
        }
    }
}

const radar::Radar* Host::radar(std::uint16_t payload) const noexcept {
    return payload < radars_.size() ? radars_[payload].get() : nullptr;
}

RadarStatus Host::radarStatus(std::uint16_t payload) const noexcept {
    RadarStatus out;
    const radar::Radar* r = radar(payload);
    if (!r) return out;
    const radar::Spec& spec = r->spec();
    const radar::Search& s = r->searching();
    out.searching = r->active();
    out.activity = state_[payload].amti;
    out.mode = s.mode;
    out.beamAzimuthRad = r->beamAzimuthRad();
    out.beamElevationRad = r->beamElevationRad();
    out.framePeriodS = r->framePeriodS();
    out.rotodome = spec.rotationRpm > 0.0;
    out.electronic = spec.aperture.electronic;
    out.azimuthLimitRad = out.rotodome ? kPi : spec.azimuthLimitDeg * kPi / 180.0;
    out.elevationLimitRad = spec.elevationLimitDeg * kPi / 180.0;
    out.azimuthCentreRad = out.rotodome ? 0.0 : std::clamp(s.azimuthCentreRad, -out.azimuthLimitRad, out.azimuthLimitRad);
    out.azimuthHalfWidthRad = out.rotodome ? kPi : s.azimuthHalfWidthRad;
    out.elevationCentreRad = s.elevationCentreRad;
    out.bars = r->bars();
    out.rangeScaleM = s.rangeScaleM;
    out.task = r->active() ? r->task() : AmtiTask::Volume;
    out.designatedTrack = r->active() ? r->designated() : 0;
    out.acquiring = r->active() && r->acquiring();
    out.illuminating = r->illuminating();
    out.trackMemoryS = spec.trackMemoryS;
    if (r->active() && (s.mode == AmtiMode::SingleTargetTrack || out.acquiring)) {
        // every dwell on one place: its volume is its beam, its frame a dwell
        out.azimuthCentreRad = out.beamAzimuthRad, out.elevationCentreRad = out.beamElevationRad;
        out.azimuthHalfWidthRad = 0.5 * r->pattern().beamwidthRad(false);
        out.bars = 1;
        out.framePeriodS = r->nominalDwellS();
    }
    out.instrumentedRangeM = spec.instrumentedRangeM;
    out.frequencyHz = spec.frequencyHz;
    out.beamwidthAzimuthRad = r->pattern().beamwidthRad(false);
    out.beamwidthElevationRad = r->pattern().beamwidthRad(true);
    out.dwells = r->dwells();
    out.detections = r->detectionCount();
    out.falseAlarms = r->falseAlarmCount();
    out.tracks = static_cast<std::uint32_t>(r->tracks().size());
    out.tentativeTracks = static_cast<std::uint32_t>(r->tentativeTracks());
    out.signalLevel = s.signalLevel;
    return out;
}

std::vector<AmtiTrack> Host::amtiTracks(std::uint16_t payload, double now, const sim::VehicleState& own) const {
    std::vector<AmtiTrack> out;
    const radar::Radar* r = radar(payload);
    if (!r) return out;
    out.reserve(r->tracks().size());
    for (const auto& t : r->tracks()) {
        out.push_back(r->report(t, now, own));
        out.back().payload = payload;
    }
    return out;
}

bool Host::sensing() const noexcept {
    for (const auto& r : radars_)
        if (r && r->active()) return true;
    for (std::size_t i = 0; i < models_.size(); ++i)
        if (models_[i] && state_[i].state == PayloadState::Operate) return true;
    return false;
}

void Host::sense(double simTime, const sim::VehicleState& own, const Scene& scene) {
    sense(simTime, own, static_cast<const radar::Scene&>(scene));
    // Step passive/non-following sensor models (e.g. ESM) first so contact-following models
    // (e.g. reactive RF jammers) see fresh own-platform contacts in the same tick.
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        if (models_[i]->follows() != 0) continue;
        models_[i]->step(simTime, own, scene, modelRng_[i]);
    }
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        const std::uint64_t followId = models_[i]->follows();
        if (followId != 0) {
            const std::uint16_t srcPayload = static_cast<std::uint16_t>(followId >> 48);
            const auto srcContacts = contacts(srcPayload);
            const Contact* found = nullptr;
            for (const Contact& c : srcContacts) {
                if (c.id == followId) {
                    found = &c;
                    break;
                }
            }
            models_[i]->followed(found);
            models_[i]->step(simTime, own, scene, modelRng_[i]);
        }
        if (state_[i].task != 0) {
            if (ActivityRecord* a = live(state_[i].task)) a->percent = models_[i]->percent();
            const Reason fin = models_[i]->finished();
            if (fin != Reason::None) {
                const control::ActivityState st = (fin == Reason::GoalReached) ? control::ActivityState::Completed : control::ActivityState::Failed;
                end(state_[i].task, st, fin, simTime);
            }
        }
    }
}

void Host::emissions(const sim::VehicleState& own, double now, std::vector<Emission>& out) const {
    for (std::size_t i = 0; i < radars_.size(); ++i) {
        const radar::Radar* r = radars_[i].get();
        if (!r || !r->active()) continue;
        const radar::Spec& spec = r->spec();
        const radar::Search& s = r->searching();
        const double beamAz = r->pattern().beamwidthRad(false), beamEl = r->pattern().beamwidthRad(true);
        const bool staring = s.mode == AmtiMode::SingleTargetTrack || r->acquiring();
        Emission e;
        e.entity = vehicle_;
        e.payload = static_cast<std::uint16_t>(i);
        e.mode = r->illuminating() ? EmitterMode::Illumination
                 : r->task() == AmtiTask::Track && s.mode == AmtiMode::SingleTargetTrack ? EmitterMode::Lock : EmitterMode::Search;
        e.frequencyHz = spec.frequencyHz;
        e.powerW = spec.averagePowerW;
        e.peakPowerW = spec.averagePowerW / radar::Radar::kDuty;
        e.peakGainDbi = r->pattern().peakGainDbi();
        e.sidelobeDbi = spec.aperture.floorDbi;
        e.allRound = spec.rotationRpm > 0.0;
        if (staring) { // every dwell on one place: its volume is its beam
            e.azimuthCentreRad = r->beamAzimuthRad(), e.elevationCentreRad = r->beamElevationRad();
            e.azimuthHalfWidthRad = 0.5 * beamAz, e.elevationHalfWidthRad = 0.5 * beamEl;
            e.allRound = false;
        } else { // its scan's volume, half a beam beyond its edges
            const double limit = spec.azimuthLimitDeg * kPi / 180.0;
            e.azimuthCentreRad = std::clamp(s.azimuthCentreRad, -limit, limit);
            e.azimuthHalfWidthRad = s.azimuthHalfWidthRad + 0.5 * beamAz;
            e.elevationCentreRad = s.elevationCentreRad;
            e.elevationHalfWidthRad = std::isnan(s.elevationHalfWidthRad) ? 0.5 * r->bars() * beamEl : s.elevationHalfWidthRad + 0.5 * beamEl;
        }
        if (r->designated())
            for (const auto& t : r->tracks())
                if (t.id == r->designated()) e.target = r->report(t, now, own).truth;
        e.state = &own;
        out.push_back(e);
    }
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        Emission e;
        if (models_[i]->emission(e)) {
            e.entity = vehicle_;
            e.payload = static_cast<std::uint16_t>(i);
            e.state = &own;
            out.push_back(e);
        }
    }
}

void Host::dircmBeams(std::vector<DircmBeam>& out) const {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        const std::size_t first = out.size();
        models_[i]->dircmBeams(out);
        for (std::size_t k = first; k < out.size(); ++k) {
            out[k].entity = vehicle_;
            out[k].payload = static_cast<std::uint16_t>(i);
        }
    }
}

void Host::laserSpots(std::vector<LaserSpot>& out) const {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        LaserSpot spot;
        if (models_[i]->laserSpot(spot)) {
            spot.entity = vehicle_;
            spot.payload = static_cast<std::uint16_t>(i);
            out.push_back(spot);
        }
    }
}

bool Host::commLinkForFrequency(double frequencyHz, CommLinkParams& out) const noexcept {
    if (!std::isfinite(frequencyHz) || !(frequencyHz > 0.0)) return false;
    bool found = false;
    CommLinkParams best{};
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        CommLinkParams p;
        if (!models_[i]->commLinkParams(p)) continue;
        if (frequencyHz < p.bandMinHz || frequencyHz > p.bandMaxHz) continue;
        if (!found || p.processingGainDb > best.processingGainDb ||
            (p.processingGainDb == best.processingGainDb && p.txPowerW > best.txPowerW)) {
            best = p;
            found = true;
        }
    }
    if (found) out = best;
    return found;
}

bool Host::commLinkFailedForFrequency(double frequencyHz) const noexcept {
    if (!std::isfinite(frequencyHz) || !(frequencyHz > 0.0)) return false;
    bool hasFailed = false;
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || !models_[i]->coversCommFrequency(frequencyHz)) continue;
        if (state_[i].state == PayloadState::Operate) return false;
        if (state_[i].state == PayloadState::Failed) hasFailed = true;
    }
    return hasFailed;
}

bool Host::iffResponderActive(bool crewLost, bool crashed) const noexcept {
    if (crewLost || crashed) return false;
    bool hasExplicitIff = false;
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || !models_[i]->isIffCapable()) continue;
        hasExplicitIff = true;
        if (state_[i].state == PayloadState::Operate) return true;
    }
    // Aircraft carrying an explicit Mode 5 IFF terminal only reply when it operates;
    // airframes without a separate IFF payload card use their baseline transponder while alive.
    return !hasExplicitIff;
}

bool Host::pntSolution(PntSolution& out) const noexcept {
    bool found = false;
    PntSolution best{};
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        PntSolution s;
        if (!models_[i]->pntSolution(s) || !s.active) continue;
        if (!found || (s.gnssCapable && !best.gnssCapable)) {
            best = s;
            found = true;
        }
    }
    if (found) out = best;
    return found;
}

bool Host::refuelTransferDemand(std::uint16_t& payloadOut, RefuelTransferDemand& out) const noexcept {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        RefuelTransferDemand d;
        if (models_[i]->refuelTransferDemand(d) && d.active) {
            payloadOut = static_cast<std::uint16_t>(i);
            out = d;
            return true;
        }
    }
    return false;
}

void Host::recordRefuelTransfer(std::uint16_t payload, const RefuelTransferOutcome& outcome, double simTime) {
    if (payload < models_.size() && models_[payload]) {
        models_[payload]->recordRefuelTransfer(outcome, simTime);
    }
}

bool Host::commRelayParams(CommRelayParams& out) const noexcept {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        CommRelayParams p;
        if (models_[i]->commRelayParams(p) && p.active) {
            out = p;
            return true;
        }
    }
    return false;
}

void Host::setCommRelayStats(std::uint64_t relayedPackets, double lastRelayTimeS) {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (models_[i] && i < payloads_.size() && payloads_[i].family == Family::CommRelay) {
            models_[i]->setCommRelayStats(relayedPackets, lastRelayTimeS);
        }
    }
}

void Host::takeCargoDropRequests(std::vector<CargoDropRequest>& out) {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (!models_[i] || state_[i].state != PayloadState::Operate) continue;
        CargoDropRequest req;
        if (models_[i]->takeCargoDropRequest(req)) {
            req.payload = static_cast<std::uint16_t>(i);
            out.push_back(req);
        }
    }
}

void Host::recordCargoDropOutcome(std::uint16_t payload, bool released, double droppedMassKg, double simTime) {
    if (payload >= models_.size() || !models_[payload]) return;
    models_[payload]->recordCargoDropOutcome(released, droppedMassKg, simTime);
    if (state_[payload].task != 0) {
        if (ActivityRecord* a = live(state_[payload].task)) a->percent = models_[payload]->percent();
        const Reason fin = models_[payload]->finished();
        if (fin != Reason::None) {
            const control::ActivityState st = (fin == Reason::GoalReached) ? control::ActivityState::Completed : control::ActivityState::Failed;
            end(state_[payload].task, st, fin, simTime);
        }
    }
}

std::vector<Contact> Host::contacts(std::uint16_t payload) const {
    std::vector<Contact> out;
    if (payload >= models_.size() || !models_[payload] || state_[payload].state != PayloadState::Operate) return out;
    models_[payload]->contacts(out);
    for (Contact& c : out) c.payload = payload, c.id |= static_cast<std::uint64_t>(payload) << 48;
    return out;
}

std::vector<PayloadValue> Host::report(std::uint16_t payload) const {
    std::vector<PayloadValue> out;
    if (payload < models_.size() && models_[payload]) models_[payload]->report(out);
    if (payload < radars_.size() && radars_[payload]) radars_[payload]->payloadReport(out);
    if (payload < payloads_.size() && payloads_[payload].family == Family::StoreStation) {
        std::size_t total = 0;
        std::size_t available = 0;
        std::size_t releasing = 0;
        std::size_t released = 0;
        std::size_t jettisoned = 0;
        std::size_t lost = 0;
        double carriedMassKg = 0.0;
        for (const auto& s : stores_) {
            if (s.payload != payload) continue;
            ++total;
            switch (s.status) {
            case StoreStatus::Loaded:
            case StoreStatus::PoweringUp:
            case StoreStatus::Ready:
                ++available;
                carriedMassKg += massOf(s);
                break;
            case StoreStatus::PoweringDown:
                carriedMassKg += massOf(s);
                break;
            case StoreStatus::Releasing:
                ++releasing;
                carriedMassKg += massOf(s);
                break;
            case StoreStatus::Released:
                ++released;
                break;
            case StoreStatus::Jettisoned:
                ++jettisoned;
                break;
            case StoreStatus::Lost:
                ++lost;
                break;
            }
        }
        const std::size_t stationCount =
            (payload < cards_.size() && cards_[payload]) ? cards_[payload]->stations.size() : 0;
        out.push_back({"station_count", static_cast<double>(stationCount), "1"});
        out.push_back({"stores_total", static_cast<double>(total), "1"});
        out.push_back({"stores_available", static_cast<double>(available), "1"});
        out.push_back({"stores_releasing", static_cast<double>(releasing), "1"});
        out.push_back({"stores_released", static_cast<double>(released), "1"});
        out.push_back({"stores_jettisoned", static_cast<double>(jettisoned), "1"});
        out.push_back({"stores_lost", static_cast<double>(lost), "1"});
        out.push_back({"carried_mass_kg", carriedMassKg, "kg"});
    }
    return out;
}

void Host::sense(double simTime, const sim::VehicleState& own, const radar::Scene& scene) {
    for (std::size_t i = 0; i < radars_.size(); ++i) {
        auto& r = radars_[i];
        if (!r || !r->active()) continue;
        r->step(simTime, own, scene);
        // the target it tracked is lost: its activity failed (the radar has stopped; what it does next is its
        // controller's to say)
        if (r->lost() && state_[i].amti) end(state_[i].amti, control::ActivityState::Failed, Reason::TrackLost, simTime);
    }
}

} // namespace fsim::ms
