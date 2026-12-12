// Mission Systems (ADR-30), sensing, weapon release, RF/RCS queries, and ballistic gun projectiles.
#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldInternal.h"
#include "simulation/runtime/world/WorldLiquidMaterials.h"
#include "simulation/runtime/world/WorldRefuelRelay.h"
#include "simulation/runtime/services/AgentRules.h"
#include "simulation/mission_systems/components/interfaces/GuidanceStateResetV1.h"
#include "simulation/mission_systems/components/interfaces/SeekerLaunchNavigationV1.h"
#include "simulation/mission_systems/countermeasure/Dispenser.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/gun/Gun.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "simulation/mission_systems/rcs/StoreRcs.h"
#include "simulation/mission_systems/rf/Path.h"
#include "simulation/mission_systems/weapon/Autopilot.h"
#include "simulation/mission_systems/weapon/Composition.h"
#include "simulation/mission_systems/weapon/ControlObservationV1.h"
#include "simulation/mission_systems/weapon/LaunchEligibility.h"
#include "simulation/mission_systems/weapon/OperatingPointControlV1.h"
#include "simulation/mission_systems/weapon/TrackKinematics.h"
#include "simulation/flight/Attitude.h"
#include "simulation/flight/JsbsimModel.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "fsim/BuiltinEffects.h"
#include "foundation/core/Geodesy.h"
#include "foundation/core/Log.h"
#include "foundation/core/Units.h"
#include "foundation/io/AssetResolver.h"
#include "foundation/transport/WeaponDiagnosticCaptureBindingV1.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>

namespace fsim::session {

using detail::estimateOf;

namespace {

void ecefToGeodeticWgs84(const double p[3], double& lat, double& lon, double& altM, double* upOut = nullptr) noexcept {
    constexpr double a = 6378137.0;
    constexpr double f = 1.0 / 298.257223563;
    constexpr double e2 = f * (2.0 - f);
    constexpr double b = a * (1.0 - f);
    constexpr double ep2 = (a * a - b * b) / (b * b);
    const double x = p[0], y = p[1], z = p[2];
    const double r = std::hypot(x, y);
    lon = std::atan2(y, x);
    if (r < 1e-6) {
        lat = z >= 0.0 ? 1.5707963267948966 : -1.5707963267948966;
        altM = std::abs(z) - b;
    } else {
        const double th = std::atan2(z * a, r * b);
        const double st = std::sin(th), ct = std::cos(th);
        lat = std::atan2(z + ep2 * b * st * st * st, r - e2 * a * ct * ct * ct);
        const double slat = std::sin(lat), clat = std::cos(lat);
        const double N = a / std::sqrt(1.0 - e2 * slat * slat);
        altM = (std::abs(clat) > 1e-6) ? (r / clat - N) : (std::abs(z) / std::abs(slat) - N * (1.0 - e2));
    }
    if (upOut) {
        const double cl = std::cos(lat);
        upOut[0] = cl * std::cos(lon);
        upOut[1] = cl * std::sin(lon);
        upOut[2] = std::sin(lat);
    }
}


std::optional<ms::damage::V3> authoredContactNose(sim::FlightModel& model) {
    const auto version=model.property("fsim/model/nose-version");
    if (!version.valid() || version.get()!=1) return std::nullopt;
    const char* axes[]={"x","y","z"};
    double nose[3],origin[3];
    for (int k=0;k<3;++k) {
        const auto n=model.property(std::string("fsim/model/nose-")+axes[k]+"-in");
        const auto o=model.property(std::string("fsim/model/origin-")+axes[k]+"-in");
        if (!n.valid() || !o.valid() || !std::isfinite(n.get()) || !std::isfinite(o.get())) return std::nullopt;
        nose[k]=n.get(); origin[k]=o.get();
    }
    const ms::damage::V3 body{(origin[0]-nose[0])*.0254,(nose[1]-origin[1])*.0254,(origin[2]-nose[2])*.0254};
    if (!std::isfinite(body.x) || !std::isfinite(body.y) || !std::isfinite(body.z)) return std::nullopt;
    return body;
}

} // namespace

// --- Mission Systems (ADR-30) -------------------------------------------------

const ms::Host* World::missionSystems(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->ms : nullptr;
}

ms::CapabilityStatus World::missionCapabilityStatus(std::uint32_t id, std::string_view capability) const {
    ms::CapabilityStatus out;
    const Entry* e = entry(id);
    if (!e) {
        out.availability = control::Availability::Unavailable, out.reason = ms::Reason::UnknownVehicle;
        return out;
    }
    const int index = e->ms.find(capability);
    if (index < 0) {
        out.availability = control::Availability::Unavailable, out.reason = ms::Host::refusal(capability);
        return out;
    }
    return e->ms.status(static_cast<std::size_t>(index));
}

ms::CommandResult World::submit(std::uint32_t id, const ms::StateCommand& command, const ms::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    return e->ms.submit(command, options, simTime_);
}

ms::CommandResult World::submit(std::uint32_t id, const ms::BitCommand& command, const ms::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    return e->ms.submit(command, options, simTime_);
}

ms::CommandResult World::submit(std::uint32_t id, const ms::AmtiCommand& command, const ms::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    return e->ms.submit(command, options, simTime_);
}

ms::CommandResult World::submit(std::uint32_t id, const ms::PayloadTask& command, const ms::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    if (command.kind == ms::TaskKind::Fire &&
        (e->crewLost || (e->pilot.manned() && (e->pilot.state().gloc || e->pilot.state().hypoxicIncapacitation)))) {
        return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::Restricted, 0, options.commandId};
    }
    return e->ms.submit(command, options, simTime_);
}

ms::CommandResult World::submit(std::uint32_t id, const ms::EaDeceptionCommandV1& command, const ms::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    return e->ms.submit(command, options, simTime_);
}

void World::gatherActiveEaEmissions(Span<const sim::VehicleState> states, std::vector<ms::Emission>& out) const {
    out.clear();
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || states[s].crashed || states[s].diverged) continue;
        bool hasEa = false;
        for (const auto& p : e->ms.payloads()) {
            if (p.family == ms::Family::ElectronicAttack && p.state == ms::PayloadState::Operate) {
                hasEa = true;
                break;
            }
        }
        if (!hasEa) continue;
        eaScratchBuf_.clear();
        e->ms.emissions(states[s], simTime_, eaScratchBuf_);
        for (const auto& em : eaScratchBuf_) {
            if (em.mode == ms::EmitterMode::Jammer && em.state && em.powerW > 0.0) out.push_back(em);
        }
    }
}

void World::gatherActiveDircmBeams(std::vector<ms::DircmBeam>& out) const {
    out.clear();
    const auto states = pool_->states();
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || states[s].crashed || states[s].diverged) continue;
        e->ms.dircmBeams(out);
    }
}

void World::gatherActiveLaserSpots(std::vector<ms::LaserSpot>& out) const {
    out.clear();
    const auto states = pool_->states();
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || states[s].crashed || states[s].diverged) continue;
        e->ms.laserSpots(out);
    }
}

void World::applyPntCouplingToSensed(Entry& e, double nowS) const noexcept {
    if (!e.pntCoupling.active) return;
    if (e.pntCoupling.gnssDenied) e.sensed.gnssValid = false;
    const double totalErrM = std::hypot(e.pntCoupling.horizErrorM, e.pntCoupling.vertErrorM);
    if (std::isfinite(totalErrM) && totalErrM > 0.0) {
        e.sensed.positionErrorM = std::max(e.sensed.positionErrorM, totalErrM);
    }
    if (e.pntCoupling.horizErrorM > 0.0 || e.pntCoupling.vertErrorM > 0.0 || e.pntCoupling.velErrorMs > 0.0) {
        // Deterministic Schuler-period (84.4 min) drift direction on sensed navigation only; truth pool_->states() untouched.
        constexpr double kSchulerPeriodS = 5063.5;
        const double phase = e.pntCoupling.driftAzRad + (2.0 * ms::geom::kPi / kSchulerPeriodS) * nowS;
        const double cPh = std::cos(phase);
        const double sPh = std::sin(phase);
        const double dNorth = e.pntCoupling.horizErrorM * cPh;
        const double dEast = e.pntCoupling.horizErrorM * sPh;
        const double dAlt = e.pntCoupling.vertErrorM * std::cos(0.7 * phase + 0.5);
        double lat = e.sensed.state.latitudeRad;
        double lon = e.sensed.state.longitudeRad;
        geo::offsetLatLon(lat, lon, dNorth, dEast, lat, lon);
        e.sensed.state.latitudeRad = lat;
        e.sensed.state.longitudeRad = lon;
        e.sensed.state.altitudeMslM += dAlt;
        ms::rf::geodeticToEcef(lat, lon, e.sensed.state.altitudeMslM, e.sensed.state.positionEcef);
        e.sensed.state.velocityNedMs[0] += e.pntCoupling.velErrorMs * cPh;
        e.sensed.state.velocityNedMs[1] += e.pntCoupling.velErrorMs * sPh;
    }
}

std::vector<ms::PayloadValue> World::payloadReport(std::uint32_t id, std::uint16_t payload) const {
    const Entry* e = entry(id);
    if (!e) return {};
    auto rep = e->ms.report(payload);
    const auto& list = e->ms.payloads();
    if (payload < list.size() && list[payload].family == ms::Family::Countermeasures) {
        const ms::CountermeasureInventory inv = countermeasures(id);
        rep.push_back({"chaff_remaining", static_cast<double>(inv.chaff), "cartridges"});
        rep.push_back({"flares_remaining", static_cast<double>(inv.flare), "cartridges"});
    }
    return rep;
}

std::vector<ms::StoreInfo> World::stores(std::uint32_t id) const {
    const Entry* e = entry(id);
    return e ? e->ms.stores() : std::vector<ms::StoreInfo>{};
}

double World::weightRoomKg(Entry& e) {
    const double most = e.profile ? e.profile->envelope.maxTakeoffKg : std::numeric_limits<double>::quiet_NaN();
    const double weighed = pool_->vehicle(e.slot).energy().massKg; // (as of its last step: loads since are not in it)
    if (!std::isfinite(most) || !std::isfinite(weighed)) return std::numeric_limits<double>::infinity();
    const double carried = e.ms.storesMassKg();
    return e.storeFlight.weightRoomKg(most, weighed, carried, loadTick_);
}

ms::Reason World::loadStore(std::uint32_t id, std::uint16_t payload, int station, const std::string& store, int count, double massKg) {
    Entry* e = entry(id);
    if (!e) return ms::Reason::UnknownVehicle;
    const ms::Reason r = e->ms.load(payload, station, store, count, weightRoomKg(*e), massKg);
    if(r==ms::Reason::None)for(const auto& installed:e->ms.stores())
        if(installed.payload==payload&&installed.station==station) {
            e->onRailSeekers.erase(installed.index);
            if (pool_->workers() > 1u) {
                if (const auto* card = e->ms.storeCard(installed.index); card && !card->model.empty()) {
                    std::string fam, ac;
                    if (parseType(card->model, fam, ac) && fam == "jsbsim") requestStandbyModels(ac, options_.publish ? 8u : 1u);
                }
            }
        }
    applyStoreMasses(); // (the flight model's masses at once: a load is between steps)
    return r;
}

ms::Reason World::loadLoadout(std::uint32_t id, const std::string& loadout) {
    Entry* e = entry(id);
    if (!e) return ms::Reason::UnknownVehicle;
    const ms::Reason r = e->ms.loadLoadout(loadout, weightRoomKg(*e));
    if(r==ms::Reason::None) {
        e->onRailSeekers.clear();
        if (pool_->workers() > 1u) {
            for (const auto& installed : e->ms.stores()) {
                if (const auto* card = e->ms.storeCard(installed.index); card && !card->model.empty()) {
                    std::string fam, ac;
                    if (parseType(card->model, fam, ac) && fam == "jsbsim") requestStandbyModels(ac, options_.publish ? 8u : 1u);
                }
            }
        }
    }
    applyStoreMasses();
    return r;
}

ms::CommandResult World::submit(std::uint32_t id, const ms::StrikeCommand& command, const ms::CommandOptions& options) {
    if (options.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's strike names no entity, and asks for consent)
        for (const AgentRecord& a : agents_)
            if (a.controller == options.controller &&
                (a.vehicle != id || agentStrike(AgentIdentity{a.vehicle, a.controller, {}}, command, this) != ms::Reason::None))
                return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::NotAllowed, 0, options.commandId};
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    if (e->crewLost || (e->pilot.manned() && (e->pilot.state().gloc || e->pilot.state().hypoxicIncapacitation))) {
        return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::Restricted, 0, options.commandId};
    }
    std::vector<std::uint16_t> selected;
    const bool previewOk = e->ms.previewStrike(command, selected) == ms::Reason::None;
    if (command.target && previewOk) {
        for (const auto index : selected)
            if (const auto reason = weaponLaunchEligibility(*e, index, command.target); reason != ms::Reason::None)
                return ms::CommandResult{control::CommandStatus::Rejected, reason, 0, options.commandId};
    }
    const auto res = e->ms.submit(command, options, simTime_);
    if (res.status == control::CommandStatus::Accepted && previewOk && pool_->workers() > 1u) {
        for (const auto index : selected) {
            if (const auto* card = e->ms.storeCard(index); card && !card->model.empty()) {
                std::string fam, ac;
                if (parseType(card->model, fam, ac) && fam == "jsbsim")
                    requestStandbyModels(ac, options_.publish ? 6u : 2u);
            }
        }
    }
    return res;
}

bool World::resolveWeaponTarget(std::uint32_t launcher, std::uint32_t target, sim::VehicleState& out) const {
    if (target < kDesignations) {
        const auto* state = vehicleState(target);
        if (!state) return false;
        out = *state;
        return true;
    }
    const auto* d = designation(target);
    if (!d || d->owner != launcher || !entry(launcher)) return false;
    if(d->fusedEntityV1)return resolveFusedWeaponTargetV1(launcher,target,out);
    if(!d->valid)return false;
    // Resolve from current measured/delivered reports at this boundary. The
    // step-start designation cache can precede this tick's flight and sensing.
    if (d->source != comm::kNoSystem) {
        const auto* track = dms_.linkTrack(d->owner, d->source, d->payload, d->track);
        if (!track) return false;
        const auto estimate = estimateOf(*track, simTime_);
        if (!estimate) return false;
        out = *estimate;
        return true;
    }
    for (const auto& track : amtiTracks(d->owner, d->payload)) if (track.id == d->track) {
        const auto estimate = estimateOf(track);
        if (!estimate) return false;
        out = *estimate;
        return true;
    }
    return false;
}

ms::Reason World::weaponLaunchEligibility(const Entry& launcher, std::uint16_t store, std::uint32_t target) const {
    const auto* card = launcher.ms.storeCard(store);
    if (!card || card->storeClass != "aam") return ms::Reason::None;
    std::string configurationError;
    const auto spec=configuredWeaponSpec(*card,configurationError);
    if (!spec) {
        LOG_WARN("session") << card->id << ": " << configurationError;
        return ms::Reason::InvalidParameter;
    }
    if (!target) return ms::Reason::None;
    sim::VehicleState estimate{};
    const bool resolved = resolveWeaponTarget(launcher.info.id, target, estimate);
    const auto eligibility = ms::weapon::checkLaunchEligibility(*card, pool_->states()[launcher.slot], resolved ? &estimate : nullptr,spec->seekerModel);
    if (eligibility.reason != ms::Reason::None) return eligibility.reason;
    if (!eligibility.illuminationRequired) return ms::Reason::None;
    const auto* d = designation(target);
    const auto radar = d ? launcher.ms.radarStatus(d->payload) : ms::RadarStatus{};
    return ms::weapon::checkLaunchIllumination(launcher.info.id,
        {d != nullptr, d ? d->owner : 0, d ? d->track : 0, radar.illuminating,
         radar.designatedTrack, d && d->source == comm::kNoSystem});
}

ms::CommandResult World::submit(std::uint32_t id, const ms::JettisonCommand& command, const ms::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, 0, options.commandId};
    if (e->crewLost || (e->pilot.manned() && (e->pilot.state().gloc || e->pilot.state().hypoxicIncapacitation))) {
        return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::Restricted, 0, options.commandId};
    }
    return e->ms.submit(command, options, simTime_);
}

double World::massKg(std::uint32_t id) const {
    const Entry* e = entry(id);
    return e ? pool_->vehicle(e->slot).energy().massKg : std::numeric_limits<double>::quiet_NaN();
}

bool World::cgFromOriginBodyM(std::uint32_t id, double out[3]) const {
    const Entry* e = entry(id);
    if (!e) return false;
    pool_->vehicle(e->slot).cgFromOriginBodyM(out);
    return true;
}

ms::Reason World::strikeConsent(ms::ActivityId activity, bool granted) {
    Entry* e = entry(static_cast<std::uint32_t>(activity >> 32));
    return e ? e->ms.strikeConsent(activity, granted, simTime_) : ms::Reason::UnknownActivity;
}

std::optional<ms::StrikeStatus> World::strikeStatus(ms::ActivityId activity) const {
    const Entry* e = entry(static_cast<std::uint32_t>(activity >> 32));
    return e ? e->ms.strikeStatus(activity) : std::nullopt;
}

void World::transferFuel() {
    for (auto& e : entries_) {
        if (!e || !e->storeFlight.hasStations() || !(e->ms.externalFuelKg() > 0.0)) continue;
        auto& model = pool_->vehicle(e->slot);
        e->storeFlight.transferFuel(e->ms, model, options_.dt);
    }
}

void World::applyStoreMasses() {
    for (auto& e : entries_)
        if (e) applyStoreMasses(*e);
}

void World::applyStoreMasses(Entry& e) {
    e.storeFlight.applyMasses(e.ms, pool_->vehicle(e.slot));
}

void World::flyReleases() {
    bool any = false; // (most steps release nothing: nothing allocated then)
    for (const auto& e : entries_) any = any || (e && e->ms.releasing());
    if (!any) return;
    // (launching makes entities: the launchers' ids first, each looked up again after)
    std::vector<std::uint32_t> launchers;
    for (const auto& e : entries_)
        if (e && e->ms.releasing()) launchers.push_back(e->info.id);
    struct PendingLauncherReleases {
        std::uint32_t launcher = 0;
        std::vector<ms::Host::Release> releases;
        std::map<ms::ActivityId, ms::Reason> refusals;
    };
    std::vector<PendingLauncherReleases> pending;
    pending.reserve(launchers.size());
    for (const std::uint32_t launcher : launchers) {
        Entry* e = entry(launcher);
        if (!e) continue;
        PendingLauncherReleases batch;
        batch.launcher = launcher;
        batch.releases = e->ms.takeReleases();
        // Validate every due member of an activity before spawning any. A
        // native execution refusal preserves its actual reason and earlier
        // released weapons. Generic cancellation keeps its queued semantics.
        for (const auto& release : batch.releases) if (!release.jettisoned && !batch.refusals.count(release.activity)) {
            const auto reason = weaponLaunchEligibility(*e, release.store, release.target);
            if (reason != ms::Reason::None) batch.refusals.emplace(release.activity, reason);
        }
        for (auto it = batch.refusals.begin(); it != batch.refusals.end();) {
            if (!e->ms.releaseRefused(it->first, it->second, simTime_)) it = batch.refusals.erase(it);
            else ++it;
        }
        pending.push_back(std::move(batch));
    }
    // Preload fresh JSBSim weapon flight models concurrently on pool workers when
    // >= 2 due releases require new XML loads (no matching free slot). Serial
    // entity/ID/RNG/event creation and launcher mass updates remain in exact order.
    struct PreloadJob {
        std::size_t batchIdx = 0;
        std::size_t relIdx = 0;
        sim::AircraftSpec files;
        sim::InitialConditions ic;
        std::unique_ptr<sim::FlightModel> model;
        bool loaded = false;
    };
    std::vector<PreloadJob> preloadJobs;
    if (pool_->workers() > 1u) {
        std::unordered_map<std::string, std::size_t> freeCount;
        for (std::size_t s : freeSlots_) ++freeCount[slotAircraft_[s]];
        {
            std::lock_guard<std::mutex> lk(standby_.mutex);
            for (const auto& [ac, vec] : standby_.ready) freeCount[ac] += vec.size();
        }
        io::AssetResolver resolver;
        for (std::size_t bi = 0; bi < pending.size(); ++bi) {
            const auto& batch = pending[bi];
            const Entry* le = entry(batch.launcher);
            if (!le) continue;
            double cg[3];
            pool_->vehicle(le->slot).cgFromOriginBodyM(cg);
            for (std::size_t ri = 0; ri < batch.releases.size(); ++ri) {
                const auto& r = batch.releases[ri];
                if (batch.refusals.count(r.activity)) continue;
                std::string family, aircraft;
                if (!parseType(r.launch.type, family, aircraft) || family != "jsbsim") continue;
                if (auto fcIt = freeCount.find(aircraft); fcIt != freeCount.end() && fcIt->second > 0u) {
                    --fcIt->second;
                    continue;
                }
                ms::WeaponLaunch launch = r.launch;
                for (int k = 0; k < 3; ++k) launch.offsetBodyM[k] -= cg[k];
                VehicleSpec spec;
                if (!buildWeaponLaunchSpec(*le, launch, spec)) continue;
                if (terrain_) {
                    const double latRad = units::degreesToRadians(spec.initial.latitudeDeg);
                    const double lonRad = units::degreesToRadians(spec.initial.longitudeDeg);
                    if (options_.terrainOffline)
                        terrain_->prefetch(latRad, lonRad, options_.terrainPrefetchRadiusM);
                    else
                        terrain_->requestAround(latRad, lonRad);
                }
                PreloadJob job;
                job.batchIdx = bi;
                job.relIdx = ri;
                job.files = sim::AircraftSpec{aircraft, jsbsimRoot_, resolver.findAircraft(aircraft, jsbsimRoot_)};
                job.ic = spec.initial;
                preloadJobs.push_back(std::move(job));
            }
        }
        if (preloadJobs.size() >= 2u) {
            pool_->forEach(preloadJobs.size(), [&](std::size_t j) {
                auto& job = preloadJobs[j];
                auto jsb = std::make_unique<sim::JsbsimModel>(options_.dt, ground_);
                if (jsb->load(job.files, job.ic)) {
                    job.model = std::move(jsb);
                    job.loaded = true;
                }
            });
        } else {
            preloadJobs.clear();
        }
    }
    std::size_t nextPreload = 0;
    for (std::size_t bi = 0; bi < pending.size(); ++bi) {
        const std::uint32_t launcher = pending[bi].launcher;
        Entry* e = entry(launcher);
        if (!e) continue;
        auto& releases = pending[bi].releases;
        auto& refusals = pending[bi].refusals;
        for (std::size_t ri = 0; ri < releases.size(); ++ri) {
            auto& r = releases[ri];
            std::unique_ptr<sim::FlightModel> preloadedModel;
            sim::InitialConditions preloadedIc{};
            bool hasPreloaded = false;
            if (nextPreload < preloadJobs.size() &&
                preloadJobs[nextPreload].batchIdx == bi &&
                preloadJobs[nextPreload].relIdx == ri) {
                if (preloadJobs[nextPreload].loaded) {
                    preloadedModel = std::move(preloadJobs[nextPreload].model);
                    preloadedIc = preloadJobs[nextPreload].ic;
                    hasPreloaded = true;
                }
                ++nextPreload;
            }
            if (refusals.count(r.activity)) continue;
            // the station's place is from the carrier's model origin (its empty CG); the state is at its CG now
            double cg[3];
            pool_->vehicle(e->slot).cgFromOriginBodyM(cg);
            for (int k = 0; k < 3; ++k) r.launch.offsetBodyM[k] -= cg[k];
            const ms::StoreCard* releasedCard = e->ms.storeCard(r.store);
            std::shared_ptr<const ms::components::ProfileV1> releaseProfile;
            ms::weapon::PlantAdapterV1 releasePlant;
            std::optional<ms::weapon::Spec> releaseGuidance;
            std::unique_ptr<ms::weapon::FuzeAdapter> releaseFuze;
            std::unique_ptr<ms::damage::WarheadAdapter> releaseWarhead;
            std::unique_ptr<ms::components::SeekerProviderV1> releaseSeeker;
            std::optional<ms::weapon::Observation> releaseSeekerEstimate;
            std::unique_ptr<ms::components::GuidanceProviderV1> releaseGuidanceProvider;
            ms::components::PlantProvidersV1 releasePlantProviders;
            std::string configurationError;
            bool configured=true;
            bool armedEffects=false;
            bool releaseTerrainContact=false;
            const bool isGuidedClass = releasedCard &&
                (releasedCard->storeClass == "aam" || releasedCard->storeClass == "sam" ||
                 releasedCard->storeClass == "arm" || releasedCard->storeClass == "pgm");
            bool guided=!r.launch.inert && isGuidedClass && !releasedCard->seeker.empty();
            if (releasedCard) {
                releaseProfile=payloadProfile(*releasedCard,configurationError);
                configured=static_cast<bool>(releaseProfile);
                if(configured && !r.launch.inert && releaseProfile->explicitProfile())
                    guided=releaseProfile->find("guidance") && releaseProfile->find("guidance")->availability!=ms::components::AvailabilityV1::NotApplicable;
                if (configured && guided) {
                    releaseGuidance=configuredWeaponSpec(*releasedCard,configurationError);
                    configured=releaseGuidance.has_value();
                    if(configured && !releaseProfile->explicitProfile()) {
                        std::optional<ms::weapon::Observation> initialEstimate;
                        sim::VehicleState targetEstimate{};
                        const bool allowInitialTarget = designation(r.target) || (r.target != 0 && releasedCard->storeClass != "aam");
                        if(allowInitialTarget && resolveWeaponTarget(launcher,r.target,targetEstimate)) {
                            double v[3];ms::geom::velocityEcef(targetEstimate,v);
                            initialEstimate=ms::weapon::Observation{r.target,
                                {targetEstimate.positionEcef[0],targetEstimate.positionEcef[1],targetEstimate.positionEcef[2]},
                                {v[0],v[1],v[2]},false};
                        }
                        releaseSeeker=ms::components::nativeSeekerProviderV1(releaseGuidance->seekerModel);
                        releaseGuidanceProvider=ms::components::nativeGuidanceProviderV1(*releaseGuidance,initialEstimate);
                    }
                }
                if (configured && releaseProfile->explicitProfile()) {
                    const auto& profile=*releaseProfile;
                    const auto* fuze=profile.find("fuze");
                    const auto* warhead=profile.find("warhead");
                    armedEffects=!r.launch.inert &&
                        ((fuze && fuze->availability!=ms::components::AvailabilityV1::NotApplicable) ||
                         (warhead && warhead->availability!=ms::components::AvailabilityV1::NotApplicable));
                    ms::components::ProfileV1 validation=profile;
                    if(guided || armedEffects)configured=payloadProviders_.validationProfile(profile,validation,configurationError);
                    else {
                        const auto select=[&](const char* kind,const auto& table) {
                            const auto* d=profile.find(kind);
                            if(!d){configurationError="required native phase descriptor missing";return false;}
                            if(d->availability!=ms::components::AvailabilityV1::Available)return true;
                            return table.descriptor(*d,validation.components.at(kind),configurationError);
                        };
                        configured=select("aerodynamics",payloadProviders_.aerodynamics);
                        if(configured && !r.launch.inert)configured=select("propulsion",payloadProviders_.propulsion);
                    }
                    if (configured && guided) {
                        configured=ms::weapon::configurePlantV1(*validation.find("autopilot"),*validation.find("allocator"),
                            *validation.find("actuator"),*validation.find("propulsion"),*validation.find("aerodynamics"),
                            *releasedCard,releasePlant,configurationError);
                        if (configured) {
                            std::optional<ms::weapon::Observation> initialEstimate;
                            sim::VehicleState targetEstimate{};
                            if(designation(r.target) && resolveWeaponTarget(launcher,r.target,targetEstimate)) {
                                double v[3];ms::geom::velocityEcef(targetEstimate,v);
                                initialEstimate=ms::weapon::Observation{r.target,
                                    {targetEstimate.positionEcef[0],targetEstimate.positionEcef[1],targetEstimate.positionEcef[2]},
                                    {v[0],v[1],v[2]},false};
                            }
                            releaseSeekerEstimate=initialEstimate;
                            ms::components::ProviderContextV1 context{*releasedCard,profile,*releaseGuidance,initialEstimate};
                            const bool needsSeeker=profile.find("seeker")->availability!=ms::components::AvailabilityV1::NotApplicable;
                            if(needsSeeker)releaseSeeker=payloadProviders_.seeker.create(*profile.find("seeker"),context,configurationError);
                            if(!needsSeeker || releaseSeeker)releaseGuidanceProvider=payloadProviders_.guidance.create(*profile.find("guidance"),context,configurationError);
                            if(releaseGuidanceProvider)releaseFuze=payloadProviders_.fuze.create(*profile.find("fuze"),context,configurationError);
                            if(releaseFuze)releaseWarhead=payloadProviders_.warhead.create(*profile.find("warhead"),context,configurationError);
                            configured=(!needsSeeker || releaseSeeker) && releaseGuidanceProvider && releaseFuze && releaseWarhead;
                            if(configured&&profile.find("seeker")->bindings.count("measurement_model")&&
                               (!dynamic_cast<ms::components::SeekerExecutionV2*>(releaseSeeker.get())||
                                !dynamic_cast<ms::components::MeasuredGuidanceV2*>(releaseGuidanceProvider.get()))) {
                                configurationError="selected measured model lacks its execution interface";configured=false;
                            }
                        }
                    } else if (configured && r.launch.inert) configured=ms::weapon::configureBallisticPlantV1(*validation.find("aerodynamics"),*releasedCard,releasePlant,configurationError);
                    else if (configured) configured=ms::weapon::configureUnguidedPlantV1(*validation.find("propulsion"),*validation.find("aerodynamics"),*releasedCard,releasePlant,configurationError);
                    if(configured && armedEffects && !guided) {
                        releaseGuidance=configuredWeaponSpec(*releasedCard,configurationError);
                        configured=releaseGuidance.has_value();
                        if(configured) {
                            ms::components::ProviderContextV1 context{*releasedCard,profile,*releaseGuidance,std::nullopt};
                            releaseFuze=payloadProviders_.fuze.create(*profile.find("fuze"),context,configurationError);
                            if(releaseFuze)releaseWarhead=payloadProviders_.warhead.create(*profile.find("warhead"),context,configurationError);
                            configured=releaseFuze && releaseWarhead;
                        }
                    }
                    if(configured && releaseFuze) {
                        const auto* selected=validation.find("fuze");
                        releaseTerrainContact=selected && selected->bindings.count("terrain_contact") &&
                            selected->bindings.at("terrain_contact")=="native.structure_contact.v1";
                    }
                    if(configured) {
                        const char* kinds[]={"autopilot","allocator","actuator","propulsion","aerodynamics"};
                        for(std::size_t k=0;k<5;++k)if(releasePlant.required[k] && releasePlant.availability[k]==ms::components::AvailabilityV1::Available)
                            releasePlant.expected[k].fingerprint=ms::weapon::plantFingerprintV1(*profile.find(kinds[k]));
                        ms::components::ProviderContextV1 context{*releasedCard,profile,releaseGuidance.value_or(ms::weapon::Spec{}),std::nullopt};
                        configured=payloadProviders_.createPlant(profile,context,releasePlant,releasePlantProviders,configurationError);
                    }
                }
            }
            const auto refuse=[&] {
                LOG_WARN("session") << (releasedCard ? releasedCard->id : r.launch.type) << ": native component execution refused: " << configurationError;
                e->ms.releaseExecutionRefused(r.activity,ms::Reason::InvalidParameter,simTime_);
                refusals.emplace(r.activity,ms::Reason::InvalidParameter);
            };
            if (!configured) {refuse();continue;}
            bool nativeBindingRefused=false;
            std::function<bool(sim::FlightModel&)> validate;
            if (releasePlant.configured) validate=[&](sim::FlightModel& model) {
                bool engineMatches=true;
                if (releasePlant.required[3]) {
                    sim::VehicleState state;model.state(state);
                    engineMatches=releasePlant.availability[3]==ms::components::AvailabilityV1::Available
                        ? state.engineCount>=0 && releasePlantProviders.propulsion &&
                            releasePlantProviders.propulsion->acceptsEngineCount(static_cast<unsigned>(state.engineCount))
                        : state.engineCount==0;
                }
                if (engineMatches && releasePlantProviders.available(releasePlant,nativePlantIdentity(model,releasePlant))) return true;
                configurationError="loaded native component identity differs from the selected card profile";
                nativeBindingRefused=true;return false;
            };
            if (hasPreloaded && preloadedModel) {
                // If an earlier release from the same launcher shifted its CG/state,
                // apply the exact updated initial conditions via O(0.1ms) reset().
                VehicleSpec actualSpec;
                const auto sameIc = [](const sim::InitialConditions& a, const sim::InitialConditions& b) noexcept {
                    return a.latitudeDeg == b.latitudeDeg && a.longitudeDeg == b.longitudeDeg &&
                           a.altitudeMslM == b.altitudeMslM && a.headingDeg == b.headingDeg &&
                           a.pitchDeg == b.pitchDeg && a.rollDeg == b.rollDeg &&
                           a.airspeedTrueMs == b.airspeedTrueMs && a.onGround == b.onGround &&
                           a.enginesRunning == b.enginesRunning &&
                           a.velocityNedMs[0] == b.velocityNedMs[0] && a.velocityNedMs[1] == b.velocityNedMs[1] &&
                           a.velocityNedMs[2] == b.velocityNedMs[2] &&
                           a.bodyRatesRadS[0] == b.bodyRatesRadS[0] && a.bodyRatesRadS[1] == b.bodyRatesRadS[1] &&
                           a.bodyRatesRadS[2] == b.bodyRatesRadS[2];
                };
                if (buildWeaponLaunchSpec(*e, r.launch, actualSpec, r.target) && !sameIc(preloadedIc, actualSpec.initial)) {
                    if (!preloadedModel->reset(actualSpec.initial)) preloadedModel.reset();
                }
            }
            const std::uint32_t weapon = launchWeaponChecked(launcher,r.launch,validate,std::move(preloadedModel),r.target);
            if (nativeBindingRefused) {refuse();continue;}
            if (Entry* w = weapon ? entry(weapon) : nullptr) {
                const auto& info = entry(launcher)->ms.stores();
                w->origin.store = r.store < info.size() ? info[r.store].store : "";
                w->origin.station = r.store < info.size() ? info[r.store].station : 0;
                if ((releasedCard && releasedCard->value("main_cds_m2", 0.0) > 1.0) ||
                    w->origin.store == "cds-a22" || w->origin.store == "463l-pallet") {
                    w->hasCargoChute = true;
                }
                w->origin.activity = r.activity;
                w->origin.target = r.target;
                w->origin.jettisoned = r.jettisoned;
                w->payloadProfile=std::move(releaseProfile);
                w->plantAdapter=std::move(releasePlant);
                w->plantProviders=std::move(releasePlantProviders);
                w->seekerProvider=std::move(releaseSeeker);
                w->fuzeAdapter=std::move(releaseFuze);
                w->terrainContactEnabled=releaseTerrainContact;
                w->warheadAdapter=std::move(releaseWarhead);
                if (w->plantAdapter.configured) {
                    const char* kinds[]={"autopilot","allocator","actuator","propulsion","aerodynamics"};
                    const char* fields[]={"schema-version","implementation-code","profile-fingerprint"};
                    auto& model=pool_->vehicle(w->slot);
                    for (std::size_t k=0;k<5;++k) if (w->plantAdapter.required[k] &&
                        w->plantAdapter.availability[k]==ms::components::AvailabilityV1::Available) for (std::size_t j=0;j<3;++j)
                        w->plantMetadata[k][j]=model.property(std::string("fsim/components/")+kinds[k]+"/"+fields[j]);
                }
                if (releasedCard) {
                    w->contactNoseFromOriginBodyM=authoredContactNose(pool_->vehicle(w->slot));
                    const double lenM = releasedCard->value("length_m", 0.0);
                    const double diamM = releasedCard->value("diameter_m", 0.0);
                    if (lenM > 0.0) {
                        const double d = (diamM > 0.0) ? diamM : (lenM * 0.08);
                        w->nominalExtentRmsM = std::sqrt((lenM * lenM + 2.0 * d * d) / 12.0);
                    }
                }
                if (releasedCard && (guided || armedEffects)) {
                    const auto warhead=w->warheadAdapter ? std::optional<ms::damage::Warhead>{w->warheadAdapter->model()}
                                                        : ms::damage::warheadOf(*releasedCard);
                    if (warhead && (warhead->modelVersion==1 || warhead->modelVersion==2 || warhead->modelVersion==3 || warhead->modelVersion==4)) {
                        w->fixedBurstRequired=true;
                        if (w->contactNoseFromOriginBodyM && warhead->stationStructuralM) {
                            const auto station=*warhead->stationStructuralM;
                            w->burstFromOriginBodyM=*w->contactNoseFromOriginBodyM+ms::damage::V3{-station.x,station.y,-station.z};
                        }
                    }
                    const auto& spec=*releaseGuidance;
                    if (spec.fuzeModelVersion==1 && w->contactNoseFromOriginBodyM && spec.fuzeStationStructuralM) {
                        const auto station=*spec.fuzeStationStructuralM;
                        w->fuzeFromOriginBodyM=*w->contactNoseFromOriginBodyM+ms::damage::V3{-station.x,station.y,-station.z};
                    }
                }
                if (guided) {
                    const auto guidance=*releaseGuidance;
                    const bool infrared=guidance.seeker.find("infrared")!=std::string::npos;
                    w->launchSeekerCue = infrared ? onRailSeekerObservation(*e, *releasedCard,r.store) : 0;
                    if(infrared)if(auto* sensor=dynamic_cast<ms::components::SeekerExecutionV2*>(w->seekerProvider.get())) {
                        const auto cached=e->onRailSeekers.find(r.store);
                        if(cached!=e->onRailSeekers.end()) {
                            const auto* descriptor=w->payloadProfile?w->payloadProfile->find("seeker"):nullptr;
                            if(cached->second.card==releasedCard&&cached->second.provider&&descriptor&&
                               descriptor->bindings.count("receiver_model")&&cached->second.provider->config().engineering.version==3) {
                                // This is the same powered physical receiver, now
                                // separated from its rail. Retain its gimbal,
                                // exposure/processing queue, optical response,
                                // tracker and RNG state. A noisy bearing estimate
                                // is not the receiver's actual pointing state.
                                bool navigationReady=true;
                                if(releaseSeekerEstimate&&(guidance.inertialMidcourse||guidance.launcherUpdates)) {
                                    auto* initialization=dynamic_cast<ms::components::SeekerLaunchNavigationV1*>(cached->second.provider.get());
                                    navigationReady=initialization&&initialization->seedLaunchNavigationV1(*releaseSeekerEstimate);
                                }
                                if(navigationReady) {
                                    w->seekerProvider=std::move(cached->second.provider);
                                    // Pending measurements retain their actual
                                    // capture epochs and attribution indices.
                                    // Their separate referee join must follow
                                    // the receiver across this ownership seam.
                                    w->seekerAttributionsV3=std::move(cached->second.sceneAttributionsV3);
                                }
                                else if(cached->second.result.tracking&&cached->second.result.track)
                                    sensor->seedTrack(*cached->second.result.track);
                            } else if(cached->second.result.tracking&&cached->second.result.track)
                                sensor->seedTrack(*cached->second.result.track);
                        }
                        e->onRailSeekers.erase(r.store);
                    }
                    w->guidance=std::move(releaseGuidanceProvider);
                    auto& wm = pool_->vehicle(w->slot);
                    auto& f = w->finControl;
                    f.version = wm.property("fsim/missile-control/version");
                    f.qbar = wm.property("aero/qbar-psf"); f.area = wm.property("metrics/Sw-sqft");
                    f.diameter = wm.property("metrics/cbarw-ft");
                    f.span = wm.property("metrics/bw-ft");
                    f.referenceVersion=wm.property("fsim/missile-control/reference-version");
                    f.aeroReferenceX=wm.property("fsim/missile-control/aero-reference-x-m");
                    const char* forceAxes[]={"forces/fbx-aero-lbs","forces/fby-aero-lbs","forces/fbz-aero-lbs"};
                    const char* momentAxes[]={"moments/l-aero-lbsft","moments/m-aero-lbsft","moments/n-aero-lbsft"};
                    for (std::size_t k=0;k<3;++k) {
                        f.aeroForce[k]=wm.property(forceAxes[k]); f.aeroMoment[k]=wm.property(momentAxes[k]);
                    }
                    f.totalAxialForce=wm.property("forces/fbx-total-lbs");
                    if(!wm.properties("fsim/thrust-vector-control").empty()) {
                        const std::string prefix="fsim/thrust-vector-control/";
                        f.vectorVersion=wm.property(prefix+"version");f.vectorLimit=wm.property(prefix+"limit_rad");
                        f.vectorRate=wm.property(prefix+"rate_rad_s");f.vectorPitchGain=wm.property(prefix+"pitch_gain");
                        f.vectorYawGain=wm.property(prefix+"yaw_gain");f.vectorExitX=wm.property(prefix+"exit_x_body_m");
                        f.vectorPitch=wm.property("propulsion/engine/pitch-angle-rad");
                        f.vectorYaw=wm.property("propulsion/engine/yaw-angle-rad");
                        const char* force[]={"forces/fbx-prop-lbs","forces/fby-prop-lbs","forces/fbz-prop-lbs"};
                        const char* moment[]={"moments/l-prop-lbsft","moments/m-prop-lbsft","moments/n-prop-lbsft"};
                        for(std::size_t k=0;k<3;++k) {
                            f.propulsionForce[k]=wm.property(force[k]);f.propulsionMoment[k]=wm.property(moment[k]);
                        }
                    }
                    f.lag = wm.property("fsim/missile-control/lag-coefficient-s-1");
                    f.normalizationVersion=wm.property("fsim/missile-control/normalization-version");
                    f.actuatorVersion=wm.property("fsim/missile-control/actuator-version");
                    f.channelRate=wm.property("fsim/missile-control/channel-rate-rad_s");
                    f.finCount=wm.property("fsim/missile-control/fin-count");
                    const double finCount=f.finCount.get();
                    std::set<std::size_t> passiveFins;
                    for(const auto& property:wm.properties("fsim/passive-rolleron-v1")) {
                        const auto& key=property.first;
                        if(key.size()>10&&key.compare(key.size()-10,10,"/fin-index")==0&&
                           std::isfinite(property.second)&&property.second>=0&&property.second<finCount&&property.second==std::floor(property.second))
                            passiveFins.insert(static_cast<std::size_t>(property.second));
                    }
                    f.passiveFinCountV1=passiveFins.size();
                    if (std::isfinite(finCount) && finCount>=1 && finCount<=ipc::kWeaponControlMaxFins && std::floor(finCount)==finCount)
                        for (std::size_t k=0;k<static_cast<std::size_t>(finCount);++k)
                            if(!passiveFins.count(k))f.finRates.push_back(wm.property("fsim/missile-control/fin-"+std::to_string(k)+"-rate-rad_s"));
                    const char* axes[3] = {"aileron", "elevator", "rudder"};
                    const char* inertia[3] = {"ixx", "iyy", "izz"};
                    for (std::size_t k=0; k<3; ++k) {
                        f.inertia[k] = wm.property(std::string("inertia/")+inertia[k]+"-slugs_ft2");
                        f.limits[k] = wm.property(std::string("fsim/missile-control/")+axes[k]+"-limit-rad");
                        f.lowerStops[k]=wm.property(std::string("fsim/missile-control/")+axes[k]+"-min-rad");
                        f.upperStops[k]=wm.property(std::string("fsim/missile-control/")+axes[k]+"-max-rad");
                    }
                    const char* coefficients[12] = {"cz-alpha", "cy-beta", "cm-alpha", "cn-beta", "cm-q", "cn-r",
                        "cl-p", "cz-elevator", "cy-rudder", "cm-elevator", "cn-rudder", "cl-aileron"};
                    for (std::size_t k=0; k<12; ++k)
                        f.derivatives[k] = wm.property(std::string("fsim/control/")+coefficients[k]);
                    if(w->plantAdapter.implementations[0]==3) {
                        const std::string prefix="fsim/control-operating-point-v1/";
                        f.operatingVersion=wm.property(prefix+"version");f.operatingSubsteps=wm.property("fsim/integration-v1/substeps");
                        const char* failures[]={"fail_stuck","fail_zero","fail_hardover"};
                        for(std::size_t k=0;k<3;++k) {
                            for(std::size_t state=0;state<3;++state)
                                f.operatingFailure[k][state]=wm.property(std::string("fcs/")+axes[k]+"-actuator/malfunction/"+failures[state]);
                            f.operatingInput[k]=wm.property(std::string("fcs/")+axes[k]+"-control");
                            f.operatingLag[k]=wm.property(std::string("fcs/")+axes[k]+"-lag-state");
                            f.operatingChannel[k]=wm.property(std::string("fcs/")+axes[k]+"-response-rad");
                        }
                        const char* loads[]={"CD","CY","CL","Cl","Cm","Cn"};
                        for(std::size_t i=0;i<f.finRates.size();++i) {
                            Entry::FinControlReads::OperatingFin fin;const auto name="fin-"+std::to_string(i);
                            fin.actual=wm.property("fcs/"+name+"-delta-rad");fin.minimum=wm.property("fsim/missile-control/"+name+"-min-rad");
                            fin.maximum=wm.property("fsim/missile-control/"+name+"-max-rad");fin.rate=f.finRates[i];
                            for(std::size_t state=0;state<3;++state)fin.failure[state]=wm.property("fcs/"+name+"-actuator/malfunction/"+failures[state]);
                            for(std::size_t k=0;k<3;++k)fin.mixer[k]=wm.property(prefix+name+"/mix-"+axes[k]);
                            const auto countHandle=wm.property(prefix+name+"/knot-count");const double knots=countHandle.get();
                            if(countHandle.valid()&&std::isfinite(knots)&&knots>=2&&knots<=65&&knots==std::floor(knots))
                                for(std::size_t j=0;j<static_cast<std::size_t>(knots);++j) {
                                    const auto knot=prefix+name+"/knot-"+std::to_string(j);
                                    fin.angles.push_back(wm.property(knot+"-rad"));std::array<PropertyHandle,6> row;
                                    for(std::size_t k=0;k<6;++k)row[k]=wm.property(knot+"/"+loads[k]);
                                    fin.loads.push_back(std::move(row));
                                }
                            f.operatingFins.push_back(std::move(fin));
                        }
                    }
                    w->origin.seeker = guidance.seeker;
                    w->origin.phase = (infrared || guidance.seeker == "passive_rf") ? ms::WeaponPhase::Seeking : ms::WeaponPhase::Midcourse;
                }
                if(releasedCard)bindWeaponLinkV1(*w,*e,*releasedCard,guided?*releaseGuidance:ms::weapon::Spec{});
                recordEngagement("launch", *w, r.target);
                // a tank leaves with the fuel left in it distributed across its axial compartments (B-49);
                // a configurable-mass cargo store leaves with its configured load mass (B-34)
                constexpr double kLbPerKg = 2.2046226218487757;
                const double fuel = entry(launcher)->ms.storeFuelKg(r.store);
                auto& wm = pool_->vehicle(w->slot);
                if (fuel > 0.0) {
                    const auto nComp = wm.property("fsim/store/fuel-compartments");
                    wm.beginMassChange();
                    if (nComp.valid() && static_cast<int>(std::lround(nComp.get())) == 3) {
                        // 3 axial fuel bays (fwd 30%, mid 40%, aft 30%): aft drains first, then fwd, then mid
                        const double cap = releasedCard ? std::max(releasedCard->value("fuel_kg", fuel), fuel) : fuel;
                        const double capMid = 0.40 * cap;
                        const double capFwd = 0.30 * cap;
                        const double mMid = std::min(fuel, capMid);
                        const double mFwd = std::clamp(fuel - capMid, 0.0, capFwd);
                        const double mAft = std::max(0.0, fuel - mMid - mFwd);
                        wm.property("inertia/pointmass-weight-lbs").set(mFwd * kLbPerKg);
                        wm.property("inertia/pointmass-weight-lbs[1]").set(mMid * kLbPerKg);
                        wm.property("inertia/pointmass-weight-lbs[2]").set(mAft * kLbPerKg);
                    } else {
                        wm.property("inertia/pointmass-weight-lbs").set(fuel * kLbPerKg);
                    }
                    wm.endMassChange(nullptr, nullptr);
                } else if (r.customMassKg >= 0.0) {
                    const auto tare = wm.property("fsim/store/cargo-tare-kg");
                    if (tare.valid()) {
                        const double loadKg = std::max(0.0, r.customMassKg - tare.get());
                        wm.beginMassChange();
                        wm.property("inertia/pointmass-weight-lbs").set(loadKg * kLbPerKg);
                        wm.endMassChange(nullptr, nullptr);
                    }
                }
            }
            if (Entry* l = entry(launcher)) {
                // off the carrier at once: its station's mass, its CG and state moved to what is left, and the
                // ejector's linear & angular reaction the other way on it (MIL-HDBK-1763; rail missiles: none)
                const auto& info = l->ms.stores();
                const double kg = weapon && r.store < info.size() ? info[r.store].massKg : 0.0;
                auto& model = pool_->vehicle(l->slot);
                double preCg[3] = {0.0, 0.0, 0.0};
                const bool havePreCg = model.cgFromOriginBodyM(preCg);
                model.beginMassChange();
                l->ms.released(r.store, weapon, simTime_);
                applyStoreMasses(*l);
                const double reaction[3] = {-kg * r.launch.ejectionBodyMs[0], -kg * r.launch.ejectionBodyMs[1], -kg * r.launch.ejectionBodyMs[2]};
                model.endMassChange(nullptr, reaction);
                // Conserve angular momentum about the post-release CG for asymmetric/outboard ejector racks:
                // H_reaction = r_post x J_reaction (exact zero no-op for rail launches or CG-aligned stations).
                double postCg[3] = {0.0, 0.0, 0.0};
                if (kg > 0.0 && havePreCg && model.cgFromOriginBodyM(postCg)) {
                    const double arm[3] = {
                        (preCg[0] + r.launch.offsetBodyM[0]) - postCg[0],
                        (preCg[1] + r.launch.offsetBodyM[1]) - postCg[1],
                        (preCg[2] + r.launch.offsetBodyM[2]) - postCg[2]};
                    const double angularImpulseNmS[3] = {
                        arm[1] * reaction[2] - arm[2] * reaction[1],
                        arm[2] * reaction[0] - arm[0] * reaction[2],
                        arm[0] * reaction[1] - arm[1] * reaction[0]};
                    const double angMag = std::sqrt(angularImpulseNmS[0] * angularImpulseNmS[0] +
                                                    angularImpulseNmS[1] * angularImpulseNmS[1] +
                                                    angularImpulseNmS[2] * angularImpulseNmS[2]);
                    if (angMag > 1e-6 && std::isfinite(angMag)) {
                        model.applyImpulse(nullptr, angularImpulseNmS);
                    }
                }
                // Later releases use their own current CG and the matching
                // native pose/velocity; the model origin remains fixed.
                pool_->refreshState(l->slot);
            }
        }
    }
}

ms::RadarStatus World::radarStatus(std::uint32_t id, std::uint16_t payload) const noexcept {
    const Entry* e = entry(id);
    return e ? e->ms.radarStatus(payload) : ms::RadarStatus{};
}

std::vector<ms::AmtiDetection> World::amtiDetections(std::uint32_t id, std::uint16_t payload, std::uint64_t since) const {
    std::vector<ms::AmtiDetection> out;
    const Entry* e = entry(id);
    const ms::radar::Radar* r = e ? e->ms.radar(payload) : nullptr;
    if (!r) return out;
    const auto& kept = r->detections();
    // (serials are consecutive: the first wanted is at its distance from the oldest kept)
    std::size_t first = 0;
    if (!kept.empty() && since > kept.front().serial) first = static_cast<std::size_t>(std::min<std::uint64_t>(since - kept.front().serial, kept.size()));
    out.reserve(kept.size() - first);
    for (std::size_t i = first; i < kept.size(); ++i) {
        const ms::radar::Detection& d = kept[i];
        ms::AmtiDetection a;
        a.serial = d.serial;
        a.payload = payload;
        a.timeS = d.timeS;
        a.truth = d.truth;
        a.rangeM = d.rangeM;
        a.azimuthRad = d.azimuthRad;
        a.elevationRad = d.elevationRad;
        a.rangeRateMs = d.rangeRateMs;
        a.snrDb = d.snrDb;
        a.latitudeRad = d.latitudeRad;
        a.longitudeRad = d.longitudeRad;
        a.heightM = d.heightM;
        out.push_back(a);
    }
    return out;
}

std::vector<ms::AmtiTrack> World::amtiTracks(std::uint32_t id, std::uint16_t payload) const {
    const Entry* e = entry(id);
    if (!e) return {};
    return e->ms.amtiTracks(payload, simTime_, pool_->states()[e->slot]);
}

std::vector<ms::FusedEntityV1> World::fusedTracksV1(std::uint32_t id) const {
    const Entry* e=entry(id);return e?e->fusion.snapshot():std::vector<ms::FusedEntityV1>{};
}

ms::FusionStatusV1 World::fusionStatusV1(std::uint32_t id) const {
    ms::FusionStatusV1 status;status.timeS=simTime_;
    if(const auto* e=entry(id))status.rejectedInputs=e->fusion.rejected(),status.capacityRefusals=e->fusion.capacityRefusals();
    return status;
}

void World::fuseTracksV1() {
    const auto states=pool_->states();
    for(auto& pointer:entries_) {
        if(!pointer)continue;
        auto& e=*pointer;
        bool hasRadarTracks = false;
        for(const auto& payload:e.ms.payloads()) {
            if(payload.family!=ms::Family::AirRadar)continue;
            const auto* rad = e.ms.radar(payload.index);
            if(rad && !rad->tracks().empty()) { hasRadarTracks = true; break; }
        }
        const auto* links = dms_.linkTracksOf(e.info.id);
        const bool hasLinkTracks = (links != nullptr && !links->empty());
        // Exact 0-ULP O(1) skip when an entity has no radar tracks, no link tracks, and no active fused rows.
        if(!hasRadarTracks && !hasLinkTracks && e.fusion.empty()) {
            e.fusion.advanceEmpty(simTime_);
            continue;
        }
        fusionObsBuf_.clear();
        const auto system=dms_.systemOf(e.info.id);
        if(hasRadarTracks) {
            for(const auto& payload:e.ms.payloads()) {
                if(payload.family!=ms::Family::AirRadar)continue;
                const auto* rad = e.ms.radar(payload.index);
                if(!rad || rad->tracks().empty())continue;
                for(const auto& track:e.ms.amtiTracks(payload.index,simTime_,states[e.slot])) {
                    ms::track::Fusion::Observation o;
                    o.source.system=system;o.source.payload=track.payload;o.source.track=track.id;
                    o.source.sampleTimeS=o.source.receivedTimeS=track.lastUpdateS;
                    o.estimate.t=track.timeS;
                    std::copy(std::begin(track.stateEcef),std::end(track.stateEcef),o.estimate.x.a.begin());
                    std::copy(std::begin(track.covarianceEcef),std::end(track.covarianceEcef),o.estimate.p.a.begin());
                    fusionObsBuf_.push_back(std::move(o));
                }
            }
        }
        // Read the modeled DMS picture, never the consuming public inbox.
        if(hasLinkTracks)for(const auto& link:*links) {
            ms::track::Fusion::Observation o;
            o.source.kind=ms::FusionSourceKindV1::DeliveredLink;o.source.system=link.source;
            o.source.payload=link.report.payload;o.source.track=link.report.track;
            o.source.sampleTimeS=link.report.timeS;o.source.receivedTimeS=link.receivedS;
            o.source.diagonalLinkCovariance=true;o.estimate.t=link.report.timeS;
            if(const auto state=estimateOf(link,link.report.timeS)) {
                double velocity[3];ms::geom::velocityEcef(*state,velocity);
                for(std::size_t i=0;i<3;++i) {
                    o.estimate.x.a[2*i]=state->positionEcef[i];o.estimate.x.a[2*i+1]=velocity[i];
                    const double p=link.report.positionSigmaM,v=link.report.velocitySigmaMs;
                    // The wire supplies three-axis RMS values, not isotropic
                    // covariances. With arbitrary anisotropy/cross-correlation,
                    // normalized trace(P)=6 gives P <= 6*diag(p^2,v^2,...).
                    // Fusion then propagates this bound from the sample epoch.
                    o.estimate.p(2*i,2*i)=p>0&&std::isfinite(p)?6*p*p:0;
                    o.estimate.p(2*i+1,2*i+1)=v>0&&std::isfinite(v)?6*v*v:0;
                }
            }
            fusionObsBuf_.push_back(std::move(o)); // missing/invalid covariance is explicitly rejected by fusion
        }
        e.fusion.advanceInPlace(simTime_,fusionObsBuf_);
    }
}

std::vector<ms::Contact> World::contacts(std::uint32_t id, std::uint16_t payload) const {
    const Entry* e = entry(id);
    return e ? e->ms.contacts(payload) : std::vector<ms::Contact>{};
}

void World::sense() {
    // the world each radar looks into, and each of the other payloads' models listens to: the other entities as the
    // step left them, and what they radiate
    struct Scene final : ms::Scene {
        const World& world;
        std::uint32_t own = 0;
        const Entry* ownEntry = nullptr;
        std::vector<std::pair<PathKey, PathExcess>>* localMisses = nullptr;
        Span<const sim::VehicleState> states;
        struct CachedNoiseJammer {
            const ms::Emission* em = nullptr;
            double db[3] = {0.0, 0.0, 0.0};
            double txGainDbi = 0.0;
            double lastFreqHz = -1.0;
            double lastBaseDensityWHz = 0.0;
        };
        mutable std::vector<CachedNoiseJammer> cachedJammers_;
        mutable std::vector<ms::ea::DrfmGhost> deceptionGhostsBuf_;
        mutable bool cachedJammersInit_ = false;
        Scene(const World& w, Span<const sim::VehicleState> s) : world(w), states(s) {}
        std::size_t targets(std::uint32_t* ids, const sim::VehicleState** out, std::size_t max) const override {
            std::size_t n = 0;
            for (std::size_t s = 0; s < world.entries_.size() && n < max; ++s)
                if (const Entry* e = world.entries_[s].get(); e && e->info.id != own) ids[n] = e->info.id, out[n++] = &states[s];
            for (const auto& c : world.activeChaff_) {
                if (n >= max) break;
                ids[n] = c.id;
                out[n++] = &c.state;
            }
            return n;
        }
        double sigma(std::uint32_t target, double frequencyHz, double polarizationRad, double& fluctuation) const override {
            if (target >= ms::kDecoyIds) {
                for (const auto& c : world.activeChaff_) {
                    if (c.id == target) {
                        fluctuation = 1.0; // Swerling-2 Rayleigh independent dipole cloud scattering
                        const double rcs = ms::countermeasure::chaffRcsM2(c.decoy, c.ageS, frequencyHz);
                        return rcs > 1e-4 ? rcs : std::numeric_limits<double>::quiet_NaN();
                    }
                }
                return std::numeric_limits<double>::quiet_NaN();
            }
            const Entry* te = world.entryFast(target);
            if (!ownEntry || !te) return std::numeric_limits<double>::quiet_NaN();
            ms::RcsQuery q;
            q.frequencyHz = frequencyHz;
            q.transmitPolarizationRad = polarizationRad;
            const auto rcs = world.radarCrossSection(*ownEntry, *te, q);
            if (!rcs || !rcs->modelled) return std::numeric_limits<double>::quiet_NaN();
            fluctuation = rcs->fluctuation;
            return rcs->sigmaM2;
        }
        double targetExtentRmsM(std::uint32_t target)const override {
            if (target >= ms::kDecoyIds) {
                for (const auto& c : world.activeChaff_)
                    if (c.id == target) return c.extentRmsM;
                return 0.0;
            }
            const auto* e=world.entryFast(target);
            return e ? e->cachedExtentRmsM : 0.0;
        }
        bool resolveRfEndpoint(std::uint32_t id, double ecef[3], double& lat, double& lon, double& alt) const noexcept {
            if (id == own && ownEntry) {
                const sim::VehicleState& s = states[ownEntry->slot];
                ecef[0] = s.positionEcef[0], ecef[1] = s.positionEcef[1], ecef[2] = s.positionEcef[2];
                lat = s.latitudeRad, lon = s.longitudeRad, alt = s.altitudeMslM;
                return true;
            }
            if (const Entry* e = world.entryFast(id)) {
                const sim::VehicleState& s = states[e->slot];
                ecef[0] = s.positionEcef[0], ecef[1] = s.positionEcef[1], ecef[2] = s.positionEcef[2];
                lat = s.latitudeRad, lon = s.longitudeRad, alt = s.altitudeMslM;
                return true;
            }
            if (id >= ms::kDecoyIds) {
                for (const auto& c : world.activeChaff_) {
                    if (c.id == id) {
                        ecef[0] = c.state.positionEcef[0], ecef[1] = c.state.positionEcef[1], ecef[2] = c.state.positionEcef[2];
                        lat = c.state.latitudeRad, lon = c.state.longitudeRad, alt = c.state.altitudeMslM;
                        return true;
                    }
                }
                return false;
            }
            if (const comm::C2NodeSpec* c2 = world.c2Node(id)) {
                lat = c2->latitudeRad, lon = c2->longitudeRad, alt = c2->altitudeMslM;
                ms::rf::geodeticToEcef(lat, lon, alt, ecef);
                return true;
            }
            return false;
        }
        double pairPathLossDb(std::uint32_t idA, std::uint32_t idB, double frequencyHz) const override {
            double aEcef[3] = {0.0, 0.0, 0.0}, bEcef[3] = {0.0, 0.0, 0.0};
            double aLat = 0.0, aLon = 0.0, aAlt = 0.0, bLat = 0.0, bLon = 0.0, bAlt = 0.0;
            if (!resolveRfEndpoint(idA, aEcef, aLat, aLon, aAlt) ||
                !resolveRfEndpoint(idB, bEcef, bLat, bLon, bAlt)) {
                return 200.0;
            }
            const double d[3] = {bEcef[0] - aEcef[0], bEcef[1] - aEcef[1], bEcef[2] - aEcef[2]};
            const double range = std::max(1.0, std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]));
            const double freeSpace = 20.0 * std::log10(4.0 * 3.14159265358979323846 * range * frequencyHz / 299792458.0);
            const bool forward = idA < idB;
            const std::uint32_t idLo = forward ? idA : idB;
            const std::uint32_t idHi = forward ? idB : idA;
            const PathKey key{idLo, idHi, frequencyHz};
            // Deterministic pair-keyed TTL staggering in [0.80 s, 1.20 s) (mean 1.0 s): eliminates
            // 1.0 s thundering-herd terrain-profile spikes in high-entity scenarios while staying
            // strictly thread-count deterministic and preserving full ITU-R P.528 + terrain fidelity.
            const std::uint64_t ttlHash =
                (static_cast<std::uint64_t>(idLo) * 0x9E3779B97F4A7C15ull) ^
                (static_cast<std::uint64_t>(idHi) * 0xBF58476D1CE4E5B9ull);
            const double pairTtlS = 0.80 + 0.40 * (static_cast<double>(ttlHash & 0x3FFu) / 1024.0);
            if (const PathExcess* cached = world.pathExcess_.find(key);
                cached && cached->hasLoss && world.simTime_ - cached->timeS < pairTtlS) {
                return freeSpace + cached->excessDb;
            }
            if (localMisses) {
                for (auto it = localMisses->rbegin(); it != localMisses->rend(); ++it) {
                    if (it->first == key && it->second.hasLoss) return freeSpace + it->second.excessDb;
                }
            }
            // Compute lock-free; buffer locally and merge deterministically after pool_->forEach.
            ms::rf::PathOptions o;
            o.frequencyHz = frequencyHz;
            o.ground = world.ground_.get();
            world.applyEnvironmentRain(o);
            const ms::rf::Terminal tA{aLat, aLon, aAlt};
            const ms::rf::Terminal tB{bLat, bLon, bAlt};
            const auto p = forward ? ms::rf::computePath(tA, tB, o) : ms::rf::computePath(tB, tA, o);
            const double excess = std::isfinite(p.totalDb) && std::isfinite(p.freeSpaceDb)
                                      ? std::max(0.0, p.totalDb - p.freeSpaceDb)
                                      : 120.0;
            if (localMisses) {
                localMisses->push_back({key, PathExcess{world.simTime_, excess, p.terrainMasked, std::isfinite(p.totalDb)}});
            }
            return freeSpace + excess;
        }
        double pathLossDb(std::uint32_t target, double frequencyHz) const override {
            return pairPathLossDb(own, target, frequencyHz);
        }
        double jammingDensityWHz(double frequencyHz, double bandwidthHz,
                                 double beamAzimuthRad, double beamElevationRad,
                                 const ms::rf::Pattern& pattern, unsigned azimuthFaces,
                                 bool electronic, const sim::VehicleState& ownState) const override {
            if (world.noiseJammers_.empty()) return 0.0;
            constexpr double kPi = 3.14159265358979323846;
            if (!cachedJammersInit_) {
                cachedJammersInit_ = true;
                cachedJammers_.reserve(world.noiseJammers_.size());
                for (const ms::Emission& e : world.noiseJammers_) {
                    if (!e.state || e.entity == own) continue;
                    double los[3];
                    const double rangeM = ms::geom::lineOfSight(ownState, e.state->positionEcef, los);
                    if (!(rangeM > 1.0)) continue;
                    CachedNoiseJammer cj;
                    cj.em = &e;
                    ms::geom::toBody(ownState, los, cj.db);
                    cj.txGainDbi = e.gainTowardsDbi(ownState.positionEcef);
                    cachedJammers_.push_back(cj);
                }
            }
            if (cachedJammers_.empty()) return 0.0;
            const double cb = std::cos(beamElevationRad);
            const double beamBody[3] = {cb * std::cos(beamAzimuthRad), cb * std::sin(beamAzimuthRad), -std::sin(beamElevationRad)};
            const double sy = beamBody[1], sz = beamBody[2];
            double totalJ0 = 0.0;
            for (CachedNoiseJammer& cj : cachedJammers_) {
                const ms::Emission& e = *cj.em;
                if (!(e.powerW > 0.0) || !(e.bandwidthHz > 0.0)) continue;
                const double overlap = ms::ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, frequencyHz, bandwidthHz);
                if (overlap <= 0.0) continue;
                const double* db = cj.db;
                double rxGainLin = 0.0;
                if (electronic) {
                    if (azimuthFaces <= 1) {
                        rxGainLin = std::max(1e-12, pattern.gain(db, sy, sz));
                    } else {
                        const double spacing = 2.0 * kPi / static_cast<double>(azimuthFaces);
                        const double centre = std::round(std::atan2(beamBody[1], beamBody[0]) / spacing) * spacing;
                        const double c = std::cos(centre), s = std::sin(centre);
                        const double local[3] = {c * db[0] + s * db[1], -s * db[0] + c * db[1], db[2]};
                        rxGainLin = std::max(1e-12, pattern.gain(local, -s * beamBody[0] + c * beamBody[1], beamBody[2]));
                    }
                } else {
                    double y[3] = {-beamBody[1], beamBody[0], 0.0};
                    const double yl = std::hypot(y[0], y[1]);
                    if (yl < 1e-9) y[0] = 0.0, y[1] = 1.0, y[2] = 0.0;
                    else y[0] /= yl, y[1] /= yl;
                    const double z[3] = {
                        beamBody[1] * y[2] - beamBody[2] * y[1],
                        beamBody[2] * y[0] - beamBody[0] * y[2],
                        beamBody[0] * y[1] - beamBody[1] * y[0]
                    };
                    const double face[3] = {ms::geom::dot3(db, beamBody), ms::geom::dot3(db, y), ms::geom::dot3(db, z)};
                    rxGainLin = std::max(1e-12, pattern.gain(face));
                }
                if (cj.lastFreqHz != frequencyHz) {
                    const double lossDb = pathLossDb(e.entity, frequencyHz);
                    cj.lastBaseDensityWHz = (std::isfinite(cj.txGainDbi) && std::isfinite(lossDb))
                                                ? (e.powerW / e.bandwidthHz) * std::pow(10.0, (cj.txGainDbi - lossDb) / 10.0)
                                                : 0.0;
                    cj.lastFreqHz = frequencyHz;
                }
                totalJ0 += cj.lastBaseDensityWHz * rxGainLin * overlap;
            }
            return totalJ0;
        }
        void deceptionEchoes(double frequencyHz, double bandwidthHz, double averagePowerW,
                             double dwellS, double noiseFigureDb, double systemLossDb,
                             double classCalibrationDb, double beamAzimuthRad, double beamElevationRad,
                             const ms::rf::Pattern& pattern, unsigned azimuthFaces, bool electronic,
                             const sim::VehicleState& ownState, const double rBodyToEcef[9],
                             const double vOwnEcef[3], std::vector<ms::radar::FalseEcho>& out) const override {
            if (world.deceptionJammers_.empty() || !(frequencyHz > 0.0) || !(averagePowerW > 0.0) || !(dwellS > 0.0)) return;
            constexpr double kPi = 3.14159265358979323846;
            constexpr double kLight = 299792458.0;
            constexpr double kKT0DbW = -203.9772348283416; // 10*log10(1.380649e-23 * 290)
            const double lambda = kLight / frequencyHz;
            const double bwAz = pattern.beamwidthRad(false), bwEl = pattern.beamwidthRad(true);
            const double cb = std::cos(beamElevationRad);
            const double beamBody[3] = {cb * std::cos(beamAzimuthRad), cb * std::sin(beamAzimuthRad), -std::sin(beamElevationRad)};
            const double sy = beamBody[1], sz = beamBody[2];
            auto& ghosts = deceptionGhostsBuf_;
            for (const ms::Emission& e : world.deceptionJammers_) {
                if (!e.state || e.entity == own) continue;
                const double overlap = ms::ea::spectralOverlap(e.frequencyHz, e.bandwidthHz, frequencyHz, bandwidthHz);
                if (!(overlap > 0.0)) continue;
                double los[3];
                const double rangeM = ms::geom::lineOfSight(ownState, e.state->positionEcef, los);
                if (!(rangeM > 1.0)) continue;
                const double db[3] = {
                    rBodyToEcef[0] * los[0] + rBodyToEcef[3] * los[1] + rBodyToEcef[6] * los[2],
                    rBodyToEcef[1] * los[0] + rBodyToEcef[4] * los[1] + rBodyToEcef[7] * los[2],
                    rBodyToEcef[2] * los[0] + rBodyToEcef[5] * los[1] + rBodyToEcef[8] * los[2]};
                const double off = std::acos(std::clamp(ms::geom::dot3(db, beamBody), -1.0, 1.0));
                if (off > 3.0 * std::max(bwAz, bwEl)) continue;
                double rxGainDbi = 0.0;
                if (electronic) {
                    if (azimuthFaces <= 1) {
                        rxGainDbi = pattern.gainDbi(db, sy, sz);
                    } else {
                        const double spacing = 2.0 * kPi / static_cast<double>(azimuthFaces);
                        const double centre = std::round(std::atan2(beamBody[1], beamBody[0]) / spacing) * spacing;
                        const double c = std::cos(centre), sn = std::sin(centre);
                        const double local[3] = {c * db[0] + sn * db[1], -sn * db[0] + c * db[1], db[2]};
                        rxGainDbi = 10.0 * std::log10(std::max(1e-12, pattern.gain(local, -sn * beamBody[0] + c * beamBody[1], beamBody[2])));
                    }
                } else {
                    double y[3] = {-beamBody[1], beamBody[0], 0.0};
                    const double yl = std::hypot(y[0], y[1]);
                    if (yl < 1e-9) y[0] = 0.0, y[1] = 1.0, y[2] = 0.0;
                    else y[0] /= yl, y[1] /= yl;
                    const double z[3] = {
                        beamBody[1] * y[2] - beamBody[2] * y[1],
                        beamBody[2] * y[0] - beamBody[0] * y[2],
                        beamBody[0] * y[1] - beamBody[1] * y[0]};
                    const double face[3] = {ms::geom::dot3(db, beamBody), ms::geom::dot3(db, y), ms::geom::dot3(db, z)};
                    rxGainDbi = pattern.gainDbi(face);
                }
                const double lossDb = pathLossDb(e.entity, frequencyHz);
                const double freeSpaceDb = 20.0 * std::log10(4.0 * kPi * rangeM / lambda);
                const double excessDb = std::max(0.0, lossDb - freeSpaceDb);
                if (excessDb > 25.0) continue; // Terrain-masked DRFM repeater cannot receive/retransmit radar pulse
                const double txGainDbi = e.gainTowardsDbi(ownState.positionEcef);
                const double rxGainLin = std::pow(10.0, rxGainDbi / 10.0);
                const double excessLin = std::pow(10.0, excessDb / 10.0);
                ghosts.clear();
                ms::ea::evaluateDrfmGhosts(e, rangeM, averagePowerW, rxGainLin, excessLin, txGainDbi, overlap, ghosts);
                if (ghosts.empty()) continue;
                double vJam[3];
                ms::geom::velocityEcef(*e.state, vJam);
                const double trueRate = (vJam[0] - vOwnEcef[0]) * los[0] +
                                        (vJam[1] - vOwnEcef[1]) * los[1] +
                                        (vJam[2] - vOwnEcef[2]) * los[2];
                const double jamAz = std::atan2(db[1], db[0]);
                const double jamEl = std::atan2(-db[2], std::hypot(db[0], db[1]));
                for (const ms::ea::DrfmGhost& g : ghosts) {
                    const double snrDb = 10.0 * std::log10(averagePowerW) + 2.0 * rxGainDbi +
                                         10.0 * std::log10(4.0 * kPi * g.equivalentRcsM2 / (lambda * lambda)) -
                                         2.0 * lossDb + 10.0 * std::log10(dwellS) - kKT0DbW -
                                         noiseFigureDb - systemLossDb + classCalibrationDb;
                    ms::radar::FalseEcho fe;
                    fe.id = ms::ea::drfmGhostId(e.entity, e.payload, g.slot);
                    fe.rangeM = rangeM + g.rangeOffsetM;
                    fe.azimuthRad = jamAz;
                    fe.elevationRad = jamEl;
                    fe.rangeRateMs = trueRate + g.rangeRateOffsetMs;
                    fe.snrDb = snrDb;
                    fe.fluctuation = 1.0; // Coherent DRFM steady pulse train
                    out.push_back(fe);
                }
            }
        }
        double surfaceHeightM(double latitudeRad, double longitudeRad) const override {
            // (the clutter's ground, out to the radar's horizon: read apart from the tiles the vehicles stand on - a
            // missing level's tile made from its ancestor for each point, and kept, cost 37 us a point and evicted theirs)
            return world.ground_ ? world.ground_->pointHeightAboveEllipsoidM(latitudeRad, longitudeRad) : std::numeric_limits<double>::quiet_NaN();
        }
        double surfaceWindMs() const override {
            const double w = (std::isfinite(world.environment_.windSpeedMs) && world.environment_.windSpeedMs > 0.0)
                                 ? world.environment_.windSpeedMs
                                 : 0.0;
            const double g = (std::isfinite(world.environment_.windGustMs) && world.environment_.windGustMs > 0.0)
                                 ? world.environment_.windGustMs
                                 : 0.0;
            return w + 0.4 * g;
        }
        double surfaceRefractivityN() const override {
            return ms::radar::MeasurementErrors::surfaceRefractivityN(
                world.environment_.temperatureSeaLevelK,
                world.environment_.pressureSeaLevelPa,
                world.environment_.humidity);
        }
        double rainRateMmH() const override {
            if (!std::isfinite(world.environment_.precipitation) || !(world.environment_.precipitation > 0.0)) return 0.0;
            const double p = std::clamp(world.environment_.precipitation, 0.0, 1.0);
            return 50.0 * std::pow(p, 1.6);
        }
        double rainTopM() const override {
            const double cb = std::isfinite(world.environment_.cloudBaseM) ? std::max(0.0, world.environment_.cloudBaseM) : 2000.0;
            return std::clamp(cb + 1500.0, 1000.0, 8000.0);
        }
        double freezingLevelM() const override {
            const double tSl = std::isfinite(world.environment_.temperatureSeaLevelK) ? world.environment_.temperatureSeaLevelK : 288.15;
            return std::clamp((tSl - 273.15) / 0.0065, 0.0, 8000.0);
        }
        void windNedMs(double out[3]) const override {
            const double spd = (std::isfinite(world.environment_.windSpeedMs) && world.environment_.windSpeedMs > 0.0)
                                   ? world.environment_.windSpeedMs : 0.0;
            const double dirRad = units::degreesToRadians(
                std::isfinite(world.environment_.windDirectionDeg) ? world.environment_.windDirectionDeg : 0.0);
            // Meteorological FROM convention -> air parcel moves TO opposite direction
            out[0] = -spd * std::cos(dirRad);
            out[1] = -spd * std::sin(dirRad);
            out[2] = 0.0;
        }
        double turbulence01() const override {
            return std::isfinite(world.environment_.turbulence)
                       ? std::clamp(world.environment_.turbulence, 0.0, 1.0) : 0.0;
        }
        const std::vector<ms::Emission>& emissions() const override { return world.emissions_; }
        const sim::EnvironmentState& environment() const override { return world.environment_; }
        std::uint32_t ownEntity() const override { return own; }
        ms::Role role(std::uint32_t id) const override {
            if (id >= ms::kDecoyIds) return ms::Role::Debris;
            const Entry* e = world.entryFast(id);
            return e ? e->info.role : ms::Role::Aircraft;
        }
        std::uint32_t launcher(std::uint32_t id) const override {
            const Entry* e = world.entryFast(id);
            return e ? e->info.launcher : 0;
        }
        bool weaponBurning(std::uint32_t id) const override {
            const Entry* e = world.entryFast(id);
            return e ? e->origin.burning : false;
        }
        bool iffTransponderActive(std::uint32_t id) const override {
            const Entry* e = world.entryFast(id);
            if (!e || e->slot >= states.size()) return false;
            return e->ms.iffResponderActive(e->crewLost, states[e->slot].crashed || states[e->slot].diverged);
        }
        double iffJammingDegDb(std::uint32_t target, double frequencyHz, bool mode5,
                               double rxGainDbi, const sim::VehicleState& ownState) const override {
            if (world.noiseJammers_.empty()) return 0.0;
            constexpr double kIffBwHz = 3.0e6;
            const double n0 = 1.380649e-23 * 290.0 * std::pow(10.0, 5.0 / 10.0);
            const double ajLin = std::pow(10.0, (mode5 ? 12.0 : 0.0) / 10.0);
            const bool isUplink1030 = (frequencyHz < 1060.0e6);
            double rxPos[3] = {ownState.positionEcef[0], ownState.positionEcef[1], ownState.positionEcef[2]};
            std::uint32_t victimId = own;
            if (isUplink1030) {
                const Entry* te = world.entryFast(target);
                if (!te || te->slot >= states.size()) return 0.0;
                rxPos[0] = states[te->slot].positionEcef[0];
                rxPos[1] = states[te->slot].positionEcef[1];
                rxPos[2] = states[te->slot].positionEcef[2];
                victimId = target;
            }
            double totalJ0 = 0.0;
            for (const ms::Emission& em : world.noiseJammers_) {
                if (!em.state || em.entity == victimId) continue;
                const double overlap = ms::ea::spectralOverlap(em.frequencyHz, em.bandwidthHz, frequencyHz, kIffBwHz);
                if (!(overlap > 0.0)) continue;
                // Both 1090 MHz downlink (jammer -> interrogator) and 1030 MHz uplink (jammer -> target transponder)
                // use full terrain/horizon diffraction + ITU-R P.838-3 rain propagation via pairPathLossDb().
                const double lossDb = isUplink1030
                                          ? pairPathLossDb(em.entity, target, frequencyHz)
                                          : pathLossDb(em.entity, frequencyHz);
                const double txGain = em.gainTowardsDbi(rxPos);
                totalJ0 += ms::ea::receivedJammerDensityWHz(em.powerW, txGain, rxGainDbi, lossDb, em.bandwidthHz, overlap);
            }
            return (totalJ0 > 0.0) ? (10.0 * std::log10(1.0 + totalJ0 / (n0 * ajLin))) : 0.0;
        }
        const std::vector<ms::Decoy>& flares() const override { return world.activeFlares_; }
    };
    const auto states = pool_->states();
    auto syncCommRelays = [&]() {
        if (!dms_.active()) return;
        for (std::size_t s = 0; s < entries_.size(); ++s) {
            Entry* e = entries_[s].get();
            if (!e) continue;
            ms::CommRelayParams rp{};
            Dms::RelayState rs{};
            const bool aliveAirframe = (s < states.size() && !states[s].crashed && !states[s].diverged);
            if (aliveAirframe && e->ms.commRelayParams(rp) && rp.active) {
                rs.active = true;
                rs.jammed = rp.jammed;
                rs.bandMinHz = rp.bandMinHz;
                rs.bandMaxHz = rp.bandMaxHz;
                rs.hopLatencyS = rp.hopLatencyS;
                rs.maxRangeM = rp.maxRangeM;
                rs.maxHops = rp.maxHops;
            }
            dms_.setRelayState(e->info.id, rs);
            e->ms.setCommRelayStats(dms_.relayedCount(e->info.id), dms_.lastRelayedTimeS(e->info.id));
        }
    };
    sensing_.clear();
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s)
        if (Entry* e = entries_[s].get(); e && !states[s].crashed && !states[s].diverged && e->ms.sensing()) sensing_.push_back(s);
    // Always clear previous tick's radiated emissions even when sensing_ is empty (e.g. EMCON shutdown),
    // otherwise passive RF ARM seekers and ESM snapshots would keep seeing stale emissions from a silent radar.
    emissions_.clear();
    noiseJammers_.clear();
    deceptionJammers_.clear();
    c2EmissionStates_.clear();
    if (sensing_.empty()) {
        syncCommRelays();
        return;
    }
    // what radiates, gathered before the workers start: a receiver reads this, never a radar another worker steps
    // (so what it hears is the scan the step before left - the same for any number of workers)
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s)
        if (const Entry* e = entries_[s].get(); e && !states[s].crashed && !states[s].diverged)
            e->ms.emissions(states[s], simTime_, emissions_);
    if (dms_.active()) {
        std::vector<Dms::CarrierEmission> carriers;
        dms_.activeCarriers(simTime_, 1.0, carriers);
        c2EmissionStates_.reserve(carriers.size());
        for (const auto& c : carriers) {
            ms::Emission em;
            em.entity = c.entity;
            em.payload = 0;
            em.mode = ms::EmitterMode::Datalink;
            em.frequencyHz = c.frequencyHz;
            em.bandwidthHz = c.bandwidthHz;
            em.powerW = c.powerW;
            em.peakPowerW = 0.0;
            em.peakGainDbi = 0.0;
            em.sidelobeDbi = 0.0;
            em.allRound = true;
            if (const Entry* e = entry(c.entity)) {
                if (e->slot >= states.size() || states[e->slot].crashed || states[e->slot].diverged) continue;
                ms::CommLinkParams cp{};
                if (e->ms.commLinkForFrequency(c.frequencyHz, cp)) {
                    em.powerW = cp.txPowerW;
                    em.bandwidthHz = std::max(1.0e3, cp.channelBwHz);
                    em.peakGainDbi = cp.rxGainDbi;
                }
                em.state = &states[e->slot];
                emissions_.push_back(em);
            } else if (const comm::C2NodeSpec* c2 = c2Node(c.entity)) {
                sim::VehicleState st{};
                st.latitudeRad = c2->latitudeRad;
                st.longitudeRad = c2->longitudeRad;
                st.altitudeMslM = c2->altitudeMslM;
                ms::rf::geodeticToEcef(st.latitudeRad, st.longitudeRad, st.altitudeMslM, st.positionEcef);
                c2EmissionStates_.push_back(st);
                em.state = &c2EmissionStates_.back();
                emissions_.push_back(em);
            }
        }
    }
    for (const auto& e : entries_) if (e && e->guidance && e->slot < states.size() &&
            !states[e->slot].crashed && !states[e->slot].diverged &&
            e->origin.phase != ms::WeaponPhase::Midcourse && e->origin.phase != ms::WeaponPhase::Unguided &&
            e->origin.seeker == "active_radar") {
        ms::Emission emission;
        emission.entity=e->info.id; emission.mode=ms::EmitterMode::Seeker;
        emission.state=&states[e->slot]; emission.target=e->origin.holding;
        // basis: assumed. Low-power seeker transmitter; the receiver measures its own bearing and strength.
        const auto seeker=e->seekerProvider ? e->seekerProvider->config() : e->guidance->spec().seekerModel;
        if (seeker.engineering.frequencyHz > 0.0 && std::isfinite(seeker.engineering.frequencyHz))
            emission.frequencyHz = seeker.engineering.frequencyHz;
        emission.powerW=seeker.emitterPowerW; emission.peakGainDbi=seeker.emitterPeakGainDbi; emission.sidelobeDbi=seeker.emitterSidelobeDbi;
        emission.azimuthHalfWidthRad=emission.elevationHalfWidthRad=seeker.emitterHalfWidthRad;
        emissions_.push_back(emission);
    }
    // Pre-partition EA jammers once per tick so radar/IFF/DRFM queries are O(J) instead of O(N) per dwell.
    for (const ms::Emission& em : emissions_) {
        if (em.mode != ms::EmitterMode::Jammer || !em.state || !(em.powerW > 0.0)) continue;
        if (em.deceptionMode == ms::EaDeceptionModeV1::Noise) noiseJammers_.push_back(em);
        else deceptionJammers_.push_back(em);
    }
    // Collect active pyrotechnic flare decoys (optical/IR) and chaff dipole clouds (airborne AMTI radar)
    // once before parallel worker sensing using physically calibrated cartridge models (zero per-tick heap alloc).
    activeFlares_.clear();
    activeChaff_.clear();
    auto collectDispenser = [&](const ms::countermeasure::Dispenser* dispenser) {
        if (!dispenser) return;
        for (const auto& d : dispenser->decoys()) {
            const double ageS = std::max(0.0, simTime_ - d.launchTimeS);
            if (ageS >= d.lifeS) continue;
            if (d.kind == ms::countermeasure::Kind::Flare) {
                ms::Decoy flare;
                flare.id = d.id;
                flare.kind = ms::Decoy::Kind::Flare;
                flare.owner = d.owner;
                flare.bornS = d.launchTimeS;
                flare.state.positionEcef[0] = d.position.x;
                flare.state.positionEcef[1] = d.position.y;
                flare.state.positionEcef[2] = d.position.z;
                double lat = 0.0, lon = 0.0, alt = 0.0;
                ecefToGeodeticWgs84(flare.state.positionEcef, lat, lon, alt);
                flare.state.latitudeRad = lat;
                flare.state.longitudeRad = lon;
                flare.state.altitudeMslM = std::max(0.0, alt);
                const double pRatio = ms::countermeasure::isaPressureRatio(
                    flare.state.altitudeMslM, environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa);
                const double windFromRad = units::degreesToRadians(environment_.windDirectionDeg);
                const double wN = -environment_.windSpeedMs * std::cos(windFromRad);
                const double wE = -environment_.windSpeedMs * std::sin(windFromRad);
                const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
                const double wEcef[3] = {-sl * co * wN - so * wE, -sl * so * wN + co * wE, cl * wN};
                const double relAirspeedMs = std::hypot(
                    std::hypot(d.velocity.x - wEcef[0], d.velocity.y - wEcef[1]), d.velocity.z - wEcef[2]);
                const double intensity = ms::countermeasure::flareIntensityWSr(d, ageS, pRatio, relAirspeedMs);
                if (!(intensity > 0.0)) continue;
                flare.intensityWSr = intensity;
                activeFlares_.push_back(flare);
            } else {
                ActiveChaff ch;
                ch.id = d.id;
                ch.decoy = d;
                ch.ageS = ageS;
                ch.extentRmsM = ms::countermeasure::chaffBloomRadiusM(d, ageS) * 0.57735;
                ch.state.positionEcef[0] = d.position.x;
                ch.state.positionEcef[1] = d.position.y;
                ch.state.positionEcef[2] = d.position.z;
                // Identity body-to-ECEF frame so ms::geom::velocityEcef(st, v) yields exact cloud ECEF velocity.
                ch.state.rotationBodyToEcef[0] = 1.0;
                ch.state.rotationBodyToEcef[4] = 1.0;
                ch.state.rotationBodyToEcef[8] = 1.0;
                ch.state.velocityBodyMs[0] = d.velocity.x;
                ch.state.velocityBodyMs[1] = d.velocity.y;
                ch.state.velocityBodyMs[2] = d.velocity.z;
                double lat = 0.0, lon = 0.0, alt = 0.0;
                ecefToGeodeticWgs84(ch.state.positionEcef, lat, lon, alt);
                ch.state.latitudeRad = lat;
                ch.state.longitudeRad = lon;
                ch.state.altitudeMslM = std::max(0.0, alt);
                const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
                ch.state.velocityNedMs[0] = -sl * co * d.velocity.x - sl * so * d.velocity.y + cl * d.velocity.z;
                ch.state.velocityNedMs[1] = -so * d.velocity.x + co * d.velocity.y;
                ch.state.velocityNedMs[2] = -cl * co * d.velocity.x - cl * so * d.velocity.y - sl * d.velocity.z;
                ch.state.airspeedTrueMs = std::hypot(d.velocity.x, d.velocity.y, d.velocity.z);
                ch.state.altitudeAglM = ch.state.altitudeMslM;
                activeChaff_.push_back(ch);
            }
        }
    };
    for (const auto& up : entries_) if (up && up->dispenser) collectDispenser(up->dispenser.get());
    for (const auto& d : retiredDispensers_) if (d) collectDispenser(d.get());
    // Build a flat direct id->Entry* lookup table for lock-free O(1) Scene::pathLossDb/sigma lookups,
    // pre-resolve per-entry & per-store RCS table pointers on the main thread when store loadouts change
    // (eliminating global rcsTablesMutex_ contention and substr() heap churn inside parallel radar dwells),
    // and prepare per-entity miss buffers merged deterministically after parallel sensing.
    refreshFastEntryTable();
    for (const auto& up : entries_) {
        if (!up) continue;
        Entry& e = *up;
        if (!e.rcsTableResolved) {
            e.cachedRcsTable = rcsTable(e.info.aircraft);
            e.rcsTableResolved = true;
        }
        // Cache live attached-geometry bounding-volume RMS extent once per entity (recomputed only when
        // panels/components detach) so O(N^2) optical/radar extent queries are a single O(1) load.
        if (!e.damage) {
            e.cachedExtentRmsM = e.nominalExtentRmsM;
        } else {
            const auto view = e.damage->attachedGeometry();
            const std::size_t attachedCnt = view.panelIndices().size() + view.componentIndices().size();
            if (e.cachedExtentAttachedCount != attachedCnt) {
                e.cachedExtentAttachedCount = attachedCnt;
                const auto& frame = view.airframe();
                if (!frame.contactGeometry) {
                    e.cachedExtentRmsM = e.nominalExtentRmsM;
                } else {
                    double lo[3] = {INFINITY, INFINITY, INFINITY}, hi[3] = {-INFINITY, -INFINITY, -INFINITY};
                    bool any = false;
                    auto include = [&](const ms::damage::ContactMesh* mesh) {
                        if (!mesh) return;
                        any = true;
                        const double low[3] = {mesh->low.x, mesh->low.y, mesh->low.z};
                        const double high[3] = {mesh->high.x, mesh->high.y, mesh->high.z};
                        for (int k = 0; k < 3; ++k) {
                            lo[k] = std::min(lo[k], low[k]);
                            hi[k] = std::max(hi[k], high[k]);
                        }
                    };
                    for (auto idx : view.panelIndices()) include(frame.contactGeometry->panel(idx));
                    for (auto idx : view.componentIndices()) include(frame.contactGeometry->component(idx));
                    if (!any) {
                        e.cachedExtentRmsM = e.nominalExtentRmsM;
                    } else {
                        double squared = 0.0;
                        for (int k = 0; k < 3; ++k) squared += (hi[k] - lo[k]) * (hi[k] - lo[k]);
                        e.cachedExtentRmsM = std::sqrt(squared / 12.0);
                    }
                }
            }
        }
        const std::uint64_t rev = e.ms.massRevision();
        if (e.cachedStoreRcsRev != rev) {
            const auto& stores = e.ms.stores();
            std::size_t maxIdx = 0;
            for (const ms::StoreInfo& si : stores) maxIdx = std::max<std::size_t>(maxIdx, static_cast<std::size_t>(si.index) + 1u);
            e.cachedStoreRcsTables.assign(maxIdx, nullptr);
            for (const ms::StoreInfo& si : stores) {
                const ms::StoreCard* sc = e.ms.storeCard(si.index);
                if (sc && sc->model.rfind("jsbsim:", 0) == 0) {
                    e.cachedStoreRcsTables[si.index] = rcsTable(sc->model.substr(7));
                }
            }
            e.cachedStoreRcsRev = rev;
        }
    }
    if (sensePathMisses_.size() < sensing_.size()) sensePathMisses_.resize(sensing_.size());
    for (std::size_t k = 0; k < sensing_.size(); ++k) sensePathMisses_[k].clear();

    // each radar looks on its own (its stream, its detections), on the workers - a contiguous share of them each, in
    // order: the answers are the same for any number of workers
    pool_->forEach(sensing_.size(), [&](std::size_t k) {
        const std::size_t s = sensing_[k];
        Entry& e = *entries_[s];
        Scene scene(*this, states);
        scene.own = e.info.id;
        scene.ownEntry = &e;
        scene.localMisses = &sensePathMisses_[k];
        e.ms.sense(simTime_, states[s], scene);
    });
    for (std::size_t k = 0; k < sensing_.size(); ++k) {
        for (const auto& kv : sensePathMisses_[k]) {
            pathExcess_.put(kv.first, kv.second);
        }
    }
    // Couple operating aircraft PNT solutions (GNSS lock/denial + Schuler INS drift) into sensed state,
    // execute live mass-/CG-conserving aerial refueling transfers, sync CommRelay state to DMS, and
    // trigger due CargoDelivery ramp drops before flyReleases().
    const double stepDtS = options_.dt * static_cast<double>(options_.frameSkip);
    std::vector<ms::CargoDropRequest> cargoDrops;
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || e->info.role != ms::Role::Aircraft) continue;
        ms::PntSolution pnt{};
        if (e->ms.pntSolution(pnt) && pnt.active) {
            e->pntCoupling.active = true;
            e->pntCoupling.gnssDenied = pnt.gnssCapable && !pnt.gnssLocked;
            e->pntCoupling.horizErrorM = pnt.horizErrorM;
            e->pntCoupling.vertErrorM = pnt.vertErrorM;
            e->pntCoupling.velErrorMs = pnt.velErrorMs;
            if (e->pntCoupling.driftAzRad == 0.0) {
                e->pntCoupling.driftAzRad = Rng::forVehicle(options_.seed, 0x504E5444ull, e->info.id).uniform(0.0, 2.0 * ms::geom::kPi);
            }
            e->sensed.state = states[s];
            e->sensed.gnssValid = true;
            e->sensed.positionErrorM = 0.0;
            applyPntCouplingToSensed(*e, simTime_);
        } else if (e->pntCoupling.active) {
            e->pntCoupling = {};
        }

        // Mass- and CG-conserving live aerial refueling execution (KC-135R / KC-46A)
        std::uint16_t refuelPayload = 0;
        ms::RefuelTransferDemand demand{};
        if (!states[s].crashed && !states[s].diverged && !e->crewLost &&
            e->ms.refuelTransferDemand(refuelPayload, demand) && demand.active) {
            Entry* rec = entry(demand.receiver);
            if (rec && rec->info.role == ms::Role::Aircraft && rec->slot < states.size() &&
                !states[rec->slot].crashed && !states[rec->slot].diverged && !rec->crewLost) {
                auto& tankerModel = pool_->vehicle(e->slot);
                auto& receiverModel = pool_->vehicle(rec->slot);
                const auto xfer = refuel_relay::executeMassConservingFuelTransfer(
                    tankerModel, receiverModel, demand.rateKgS, demand.reserveFuelKg, stepDtS);
                if (xfer.transferredKg > 0.0) {
                    pool_->refreshState(e->slot);
                    pool_->refreshState(rec->slot);
                }
                ms::RefuelTransferOutcome outcome{};
                outcome.transferredKg = xfer.transferredKg;
                outcome.dtS = stepDtS;
                outcome.tankerFuelRemainingKg = xfer.tankerFuelAfterKg;
                outcome.tankerReserveHit = xfer.tankerReserveHit;
                outcome.receiverFull = xfer.receiverFull;
                e->ms.recordRefuelTransfer(refuelPayload, outcome, simTime_);
            }
        }

        // Execute due CargoDelivery ramp releases via native StoreStation jettison -> flyReleases()
        cargoDrops.clear();
        e->ms.takeCargoDropRequests(cargoDrops);
        if (states[s].crashed || states[s].diverged || e->crewLost) {
            for (const auto& req : cargoDrops) {
                e->ms.recordCargoDropOutcome(req.payload, false, 0.0, simTime_);
            }
            cargoDrops.clear();
        }
        for (const auto& req : cargoDrops) {
            bool foundStore = false;
            std::uint16_t stationPayload = 0;
            std::uint16_t storeIndex = 0;
            double storeMassKg = 0.0;
            // Release aft-most cargo station first (highest station number, closest to the ramp).
            int bestStationNum = -1;
            for (const auto& si : e->ms.stores()) {
                if (si.status != ms::StoreStatus::Loaded || !si.flyable || !si.jettisonable) continue;
                const ms::StoreCard* sc = e->ms.storeCard(si.index);
                if (!sc || sc->storeClass != "cargo") continue;
                if (req.storeFilter == 1 && sc->id != "cds-a22") continue;
                if (req.storeFilter == 2 && sc->id != "463l-pallet") continue;
                if (si.station > bestStationNum) {
                    bestStationNum = si.station;
                    stationPayload = si.payload;
                    storeIndex = si.index;
                    storeMassKg = si.massKg;
                    foundStore = true;
                }
            }
            if (!foundStore) {
                e->ms.recordCargoDropOutcome(req.payload, false, 0.0, simTime_);
                continue;
            }
            ms::JettisonCommand jc;
            jc.payload = stationPayload;
            jc.stores = {storeIndex};
            jc.emergency = true; // bypass station power-down delay; CargoDelivery controls ramp/envelope
            ms::CommandOptions opt;
            opt.source = control::Source::Override;
            const auto res = e->ms.submit(jc, opt, simTime_);
            const bool accepted = (res.status == control::CommandStatus::Accepted);
            e->ms.recordCargoDropOutcome(req.payload, accepted, accepted ? storeMassKg : 0.0, simTime_);
        }
    }
    syncCommRelays();
}

ms::CommandResult World::cancelMission(std::uint32_t id, control::Caller caller, ms::ActivityId activity) {
    Entry* e = entry(id);
    if (!e) return ms::CommandResult{control::CommandStatus::Rejected, ms::Reason::UnknownVehicle, activity, 0};
    return e->ms.cancel(caller, activity, simTime_);
}

ms::Reason World::failPayload(std::uint32_t id, std::uint16_t payload, bool failed) {
    Entry* e = entry(id);
    if (!e) return ms::Reason::UnknownVehicle;
    return e->ms.setFailed(payload, failed, simTime_);
}


bool World::buildWeaponLaunchSpec(const Entry& from, const ms::WeaponLaunch& launch, VehicleSpec& spec,
                                  std::uint32_t targetId) const {
    const sim::VehicleState& ls = pool_->states()[from.slot];
    // the launcher's body axes in NED (3-2-1: yaw, pitch, roll)
    const double cr = std::cos(ls.eulerRad[0]), sr = std::sin(ls.eulerRad[0]);
    const double cp = std::cos(ls.eulerRad[1]), sp = std::sin(ls.eulerRad[1]);
    const double cy = std::cos(ls.eulerRad[2]), sy = std::sin(ls.eulerRad[2]);
    const double r[3][3] = {{cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy},
                            {cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy},
                            {-sp, sr * cp, cr * cp}};
    auto toNed = [&](const double b[3], double n[3]) {
        for (int i = 0; i < 3; ++i) n[i] = r[i][0] * b[0] + r[i][1] * b[1] + r[i][2] * b[2];
    };
    double offset[3], push[3];
    toNed(launch.offsetBodyM, offset);
    toNed(launch.ejectionBodyMs, push);
    double lat, lon;
    geo::offsetLatLon(ls.latitudeRad, ls.longitudeRad, offset[0], offset[1], lat, lon);
    spec = VehicleSpec{};
    spec.type = launch.type;
    spec.initial.latitudeDeg = units::radiansToDegrees(lat);
    spec.initial.longitudeDeg = units::radiansToDegrees(lon);
    spec.initial.altitudeMslM = ls.altitudeMslM - offset[2];
    spec.initial.rollDeg = units::radiansToDegrees(ls.eulerRad[0]);
    spec.initial.pitchDeg = units::radiansToDegrees(ls.eulerRad[1]);
    spec.initial.headingDeg = units::radiansToDegrees(ls.eulerRad[2]);
    // as its point of the launcher moved (its velocity and its rotation's: omega x r), pushed clear, turning with it
    const double* w = ls.angularRateBodyRadS;
    const double* o = launch.offsetBodyM;
    const double spin[3] = {w[1] * o[2] - w[2] * o[1], w[2] * o[0] - w[0] * o[2], w[0] * o[1] - w[1] * o[0]};
    double spinNed[3];
    toNed(spin, spinNed);
    for (int i = 0; i < 3; ++i) spec.initial.velocityNedMs[i] = ls.velocityNedMs[i] + spinNed[i] + push[i];
    for (int i = 0; i < 3; ++i) spec.initial.bodyRatesRadS[i] = w[i];
    spec.initial.airspeedTrueMs = ls.airspeedTrueMs;
    // Surface VLS / TELAR canister launch: clear deck/rail height, pitch up toward target bearing
    // under gas-generator cold-launch impulse so 6-DOF JSBSim SAMs enter stable boost climbout.
    if (const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(&pool_->vehicle(from.slot))) {
        double launchAzRad = ls.eulerRad[2];
        sim::VehicleState tgtEst{};
        if (targetId != 0u && resolveWeaponTarget(from.info.id, targetId, tgtEst)) {
            const double dLat = tgtEst.latitudeRad - ls.latitudeRad;
            const double dLon = (tgtEst.longitudeRad - ls.longitudeRad) * std::cos(ls.latitudeRad);
            if (std::hypot(dLat, dLon) > 1e-9) launchAzRad = geo::wrapTwoPi(std::atan2(dLon, dLat));
        }
        constexpr double kVlsPitchRad = 55.0 * units::kDegreesToRadians;
        constexpr double kVlsEjectSpeedMs = 75.0;
        const double vHoriz = kVlsEjectSpeedMs * std::cos(kVlsPitchRad);
        spec.initial.altitudeMslM = ls.altitudeMslM + surf->spec().vlsClearanceM;
        spec.initial.rollDeg = 0.0;
        spec.initial.pitchDeg = 55.0;
        spec.initial.headingDeg = units::radiansToDegrees(launchAzRad);
        spec.initial.velocityNedMs[0] = vHoriz * std::cos(launchAzRad);
        spec.initial.velocityNedMs[1] = vHoriz * std::sin(launchAzRad);
        spec.initial.velocityNedMs[2] = -kVlsEjectSpeedMs * std::sin(kVlsPitchRad);
        spec.initial.bodyRatesRadS[0] = 0.0;
        spec.initial.bodyRatesRadS[1] = 0.0;
        spec.initial.bodyRatesRadS[2] = 0.0;
        spec.initial.airspeedTrueMs = kVlsEjectSpeedMs;
        spec.initial.onGround = false;
    }
    spec.initial.enginesRunning = !launch.inert;
    std::string family, model;
    parseType(launch.type, family, model);
    spec.name = launch.name.empty() ? from.info.name + "-" + model + "-" + std::to_string(nextId_) : launch.name;
    return true;
}

std::uint32_t World::launchWeapon(std::uint32_t launcher, const ms::WeaponLaunch& launch) {
    return launchWeaponChecked(launcher,launch,{});
}

std::uint32_t World::launchWeaponChecked(std::uint32_t launcher,const ms::WeaponLaunch& launch,
    const std::function<bool(sim::FlightModel&)>& validate,std::unique_ptr<sim::FlightModel> preloaded,
    std::uint32_t targetId) {
    const Entry* from = entry(launcher);
    if (!from) {
        LOG_ERROR("session") << "launchWeapon: no vehicle " << launcher;
        return 0;
    }
    VehicleSpec spec;
    buildWeaponLaunchSpec(*from, launch, spec, targetId);
    const std::uint32_t id = createVehicleChecked(spec,validate,std::move(preloaded));
    Entry* e = entry(id);
    if (!e) return 0;
    e->info.role = ms::Role::Weapon;
    e->info.launcher = launcher;
    e->info.launchTimeS = simTime_;
    if (e->nominalExtentRmsM <= 0.0) {
        if (const auto scIt = storeCards_.find(e->info.aircraft); scIt != storeCards_.end() && scIt->second) {
            const double lenM = scIt->second->value("length_m", 0.0);
            const double diamM = scIt->second->value("diameter_m", 0.0);
            if (lenM > 0.0) {
                const double d = (diamM > 0.0) ? diamM : (lenM * 0.08);
                e->nominalExtentRmsM = std::sqrt((lenM * lenM + 2.0 * d * d) / 12.0);
            }
        }
    }
    // flown by its own model: no flight capability takes it (MS-7 gives it its seeker and guidance)
    for (std::size_t c = 0; c < e->catalog->size(); ++c)
        e->host.setAvailability(c, control::Availability::Unavailable, control::Reason::Restricted);
    e->inputs = sim::ControlInputs{};
    e->inputs.gearDown=0;
    if (!launch.inert) e->inputs.setThrottleAll(1.0);
    poolInputs_[e->slot] = e->inputs;
    LOG_INFO("session") << "weapon " << id << " '" << e->info.name << "' (" << e->info.type << ") released by vehicle " << launcher;
    return id;
}

void World::endWeapon(Entry& e, ms::WeaponEnd end, const sim::VehicleState& state) {
    if (e.weaponEnded) return;
    if (end==ms::WeaponEnd::Impact) recordEngagement("impact",e,0,"ground_impact");
    if (end==ms::WeaponEnd::Removed) recordEngagement("removal",e,0,"removed");
    // A forced Range removal has no onboard shutdown transmitter event.
    if(end!=ms::WeaponEnd::Removed)sampleWeaponLinkV1(e,true);
    e.weaponEnded = true;e.pulseManagerV1.reset();e.proximityTurnsV1.clear();
    ms::WeaponRecord w = e.origin;
    w.id = e.info.id;
    w.launcher = e.info.launcher;
    w.name = e.info.name;
    w.type = e.info.type;
    w.launchTimeS = e.info.launchTimeS;
    w.store = e.origin.store, w.station = e.origin.station, w.activity = e.origin.activity;
    w.target = e.origin.target, w.jettisoned = e.origin.jettisoned;
    w.endTimeS = simTime_;
    w.end = end;
    w.endLatitudeRad = state.latitudeRad;
    w.endLongitudeRad = state.longitudeRad;
    w.endHeightM = state.altitudeMslM;
    w.endSpeedMs = std::sqrt(state.velocityNedMs[0] * state.velocityNedMs[0] + state.velocityNedMs[1] * state.velocityNedMs[1] +
                             state.velocityNedMs[2] * state.velocityNedMs[2]);
    endedWeapons_.push_front(std::move(w));
    if (endedWeapons_.size() > 256) endedWeapons_.pop_back();
    LOG_INFO("session") << "weapon " << e.info.id << " '" << e.info.name << "': " << ms::weaponEndName(end) << " at t = " << simTime_;
}

std::vector<ms::WeaponRecord> World::weapons() const {
    std::vector<ms::WeaponRecord> out;
    std::vector<const Entry*> live;
    for (const auto& e : entries_)
        if (e && e->info.role == ms::Role::Weapon) live.push_back(e.get());
    std::sort(live.begin(), live.end(), [](const Entry* a, const Entry* b) { return a->info.id < b->info.id; });
    for (const Entry* e : live) {
        ms::WeaponRecord w = e->origin;
        w.id = e->info.id;
        w.launcher = e->info.launcher;
        w.name = e->info.name;
        w.type = e->info.type;
        w.launchTimeS = e->info.launchTimeS;
        w.store = e->origin.store, w.station = e->origin.station, w.activity = e->origin.activity;
        w.target = e->origin.target, w.jettisoned = e->origin.jettisoned;
        out.push_back(std::move(w));
    }
    out.insert(out.end(), endedWeapons_.begin(), endedWeapons_.end());
    return out;
}

std::optional<ms::RadioPath> World::radioPath(std::uint32_t from, std::uint32_t to, const ms::RadioPathOptions& options) const {
    const Entry* a = entry(from);
    const Entry* b = entry(to);
    if (!a || !b) return std::nullopt;
    const sim::VehicleState& sa = pool_->states()[a->slot];
    const sim::VehicleState& sb = pool_->states()[b->slot];
    ms::rf::PathOptions o;
    o.frequencyHz = options.frequencyHz;
    o.polarization = options.polarization;
    o.timePercent = options.timePercent;
    if (options.rainRateMmH > 0.0) {
        o.rainRateMmH = options.rainRateMmH;
        o.rainHeightM = options.rainHeightM;
    } else {
        applyEnvironmentRain(o);
    }
    o.model = options.itm ? ms::rf::PathModel::Itm : ms::rf::PathModel::Auto;
    o.ground = ground_.get();
    const auto p = ms::rf::computePath({sa.latitudeRad, sa.longitudeRad, sa.altitudeMslM}, {sb.latitudeRad, sb.longitudeRad, sb.altitudeMslM}, o);
    ms::RadioPath r;
    r.code = p.code;
    r.viaItm = p.viaItm;
    r.mode = static_cast<int>(p.mode);
    r.groundRangeM = p.groundRangeM;
    r.slantRangeM = p.slantRangeM;
    for (int i = 0; i < 2; ++i) r.elevationRad[i] = p.elevationRad[i], r.azimuthRad[i] = p.azimuthRad[i];
    r.clearanceM = p.clearanceM;
    r.terrainMasked = p.terrainMasked;
    r.freeSpaceDb = p.freeSpaceDb;
    r.basicDb = p.basicDb;
    r.gasDb = p.gasDb;
    r.terrainDb = p.terrainDb;
    r.rainDb = p.rainDb;
    r.totalDb = p.totalDb;
    return r;
}

std::shared_ptr<const ms::rcs::Table> World::rcsTable(const std::string& aircraft) const {
    {
        std::lock_guard<std::mutex> lock(rcsTablesMutex_);
        if (const auto it = rcsTables_.find(aircraft); it != rcsTables_.end()) return it->second;
    }
    std::shared_ptr<const ms::rcs::Table> table;
    std::vector<std::filesystem::path> candidates;
    const io::AssetResolver assets;
    if (const auto dir = assets.findAircraft(aircraft, jsbsimRoot_); !dir.empty()) candidates.push_back(dir / aircraft / "rcs.bin");
    for (const auto& root : assets.aircraftDirs()) {
        candidates.push_back(root / aircraft / "rcs.bin");
        // a stock aircraft drawn by a design of ours (aircraft/models.txt): that design's table
        std::ifstream in(root / "models.txt");
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream fields(line);
            std::string stock, design;
            if (line.empty() || line[0] == '#' || !(fields >> stock >> design) || stock != aircraft) continue;
            candidates.push_back(root / design / "rcs.bin");
        }
    }
    if (const auto store = assets.find("models/" + aircraft + ".rcs.bin")) candidates.push_back(*store);
    for (const auto& file : candidates) {
        std::error_code ec;
        if (!std::filesystem::exists(file, ec)) continue;
        std::string error;
        table = ms::rcs::readTable(file, &error);
        if (!table) LOG_WARN("session") << "rcs: " << error;
        else break;
    }
    std::lock_guard<std::mutex> lock(rcsTablesMutex_);
    auto& slot = rcsTables_[aircraft];
    if (!slot) slot = table;
    return slot;
}

std::optional<ms::RadarCrossSection> World::radarCrossSection(std::uint32_t observer, std::uint32_t target, const ms::RcsQuery& q) const {
    const Entry* o = entry(observer);
    const Entry* t = entry(target);
    if (!o || !t) return std::nullopt;
    return radarCrossSection(*o, *t, q);
}

std::optional<ms::RadarCrossSection> World::radarCrossSection(const Entry& o, const Entry& t, const ms::RcsQuery& q) const {
    const sim::VehicleState& so = pool_->states()[o.slot];
    const sim::VehicleState& st = pool_->states()[t.slot];
    // the line of sight from the target to the radar, and the radar's polarisation, in the target's body axes
    double los[3] = {so.positionEcef[0] - st.positionEcef[0], so.positionEcef[1] - st.positionEcef[1], so.positionEcef[2] - st.positionEcef[2]};
    const double range = std::sqrt(los[0] * los[0] + los[1] * los[1] + los[2] * los[2]);
    if (!(range > 0.0)) return std::nullopt;
    for (double& c : los) c /= range;
    const double cl = std::cos(st.latitudeRad);
    const double up[3] = {cl * std::cos(st.longitudeRad), cl * std::sin(st.longitudeRad), std::sin(st.latitudeRad)};
    double h[3] = {los[1] * up[2] - los[2] * up[1], los[2] * up[0] - los[0] * up[2], los[0] * up[1] - los[1] * up[0]};
    double hn = std::sqrt(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
    if (hn < 1e-9) { // (straight up or down: any horizontal)
        const double east[3] = {-std::sin(st.longitudeRad), std::cos(st.longitudeRad), 0.0};
        std::copy(std::begin(east), std::end(east), std::begin(h)), hn = 1.0;
    }
    for (double& c : h) c /= hn;
    const double v[3] = {h[1] * los[2] - h[2] * los[1], h[2] * los[0] - h[0] * los[2], h[0] * los[1] - h[1] * los[0]};
    double r[9];
    sim::attitude::bodyToEcefFromQuaternion(st.attitudeEcefToBody, r); // ecef = r body: body = r^T ecef
    auto toBody = [&](const double e[3], double b[3]) {
        for (int i = 0; i < 3; ++i) b[i] = r[i] * e[0] + r[3 + i] * e[1] + r[6 + i] * e[2];
    };
    double d[3], vb[3], hb[3];
    toBody(los, d), toBody(v, vb), toBody(h, hb);
    ms::RadarCrossSection out;
    out.aspectAzimuthRad = std::atan2(d[1], d[0]);
    out.aspectElevationRad = std::atan2(-d[2], std::hypot(d[0], d[1]));
    if (t.surfaceModel) {
        out.modelled = true;
        out.sigmaM2 = t.surfaceModel->aspectRcsM2(d);
        out.fluctuation = 1.0;
        return out;
    }
    const ms::rcs::Table* tablePtr = t.rcsTableResolved ? t.cachedRcsTable.get() : nullptr;
    std::shared_ptr<const ms::rcs::Table> fallbackTable;
    if (!t.rcsTableResolved) {
        fallbackTable = rcsTable(t.info.aircraft);
        tablePtr = fallbackTable.get();
    }
    if (!tablePtr) return out;
    // the polarisation angles in the table's theta-phi basis there
    const double ca = std::cos(out.aspectAzimuthRad), sa = std::sin(out.aspectAzimuthRad);
    const double ce = std::cos(out.aspectElevationRad), se = std::sin(out.aspectElevationRad);
    const double theta[3] = {se * ca, se * sa, ce}, phi[3] = {-sa, ca, 0.0};
    auto angle = [&](double psi) {
        double p[3];
        for (int i = 0; i < 3; ++i) p[i] = std::cos(psi) * vb[i] + std::sin(psi) * hb[i];
        return std::atan2(p[0] * phi[0] + p[1] * phi[1] + p[2] * phi[2], p[0] * theta[0] + p[1] * theta[1] + p[2] * theta[2]);
    };
    const double tx = angle(q.transmitPolarizationRad);
    const double rx = angle(std::isfinite(q.receivePolarizationRad) ? q.receivePolarizationRad : q.transmitPolarizationRad);
    out.modelled = true;
    out.sigmaM2 = tablePtr->sigma(d, q.frequencyHz, tx, rx);
    // B-37 (SIM-M10): add radar cross section of externally carried stores; skip closed stealth weapon bays.
    const bool storeCacheValid = (t.cachedStoreRcsRev == t.ms.massRevision());
    for (const ms::StoreInfo& si : t.ms.stores()) {
        if (si.status != ms::StoreStatus::Loaded && si.status != ms::StoreStatus::PoweringUp &&
            si.status != ms::StoreStatus::Ready && si.status != ms::StoreStatus::PoweringDown) {
            continue;
        }
        const ms::Card* stCard = t.ms.card(si.payload);
        const ms::Station* stInfo = stCard ? stCard->station(si.station) : nullptr;
        if (stInfo && !stInfo->bay.empty() && si.bayDoors <= 0.1) continue;
        const ms::StoreCard* sc = t.ms.storeCard(si.index);
        if (!sc) continue;
        double storeSigma = 0.0;
        if (storeCacheValid && si.index < t.cachedStoreRcsTables.size()) {
            if (const ms::rcs::Table* storeTable = t.cachedStoreRcsTables[si.index].get()) {
                storeSigma = storeTable->sigma(d, q.frequencyHz, tx, rx);
            }
        } else if (sc->model.rfind("jsbsim:", 0) == 0) {
            if (const auto storeTable = rcsTable(sc->model.substr(7))) {
                storeSigma = storeTable->sigma(d, q.frequencyHz, tx, rx);
            }
        }
        if (!(storeSigma > 0.0)) {
            storeSigma = ms::rcs::externalStoreSigmaM2(*sc, d, q.frequencyHz);
        }
        if (std::isfinite(storeSigma) && storeSigma > 0.0) out.sigmaM2 += storeSigma;
    }
    out.fluctuation = tablePtr->fluctuation(d, q.frequencyHz);
    return out;
}

void World::stepGunProjectiles(double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) return;
    const auto states = pool_->states();

    // 1. Collect newly shed gun ammunition mass (B-33) and newly fired bursts from all alive aircraft.
    auto& bursts = gunBurstsBuf_;
    auto& spawned = gunSpawnedBuf_;
    bursts.clear();
    spawned.clear();
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || !e->hasGunPayload || e->info.role != ms::Role::Aircraft || s >= states.size()) continue;
        const std::uint64_t prevRev = e->ms.massRevision();
        e->ms.collectShedMass();
        if (e->ms.massRevision() != prevRev) applyStoreMasses(*e);
        bursts.clear();
        e->ms.takeBursts(bursts);
        if (bursts.empty()) continue;

        const sim::VehicleState& st = states[s];
        if (st.crashed || st.diverged) continue;
        double carrierVel[3];
        ms::geom::velocityEcef(st, carrierVel);
        constexpr double kMuzzleOffsetM = 2.5;
        const double noseBody[3] = {kMuzzleOffsetM, 0.0, 0.0};
        double noseEcef[3];
        ms::geom::toEcef(st, noseBody, noseEcef);
        constexpr double kPi = 3.14159265358979323846;

        for (const ms::GunBurst& b : bursts) {
            if (b.rounds <= 0 || !(b.muzzleMs > 0.0) || !(b.projectileKg > 0.0)) continue;
            const double areaM2 = 0.25 * kPi * b.calibreM * b.calibreM;
            {
                const double fwdBody[3] = {1.0, 0.0, 0.0};
                double fwdEcef[3];
                ms::geom::toEcef(st, fwdBody, fwdEcef);
                ipc::CombatVfxEventWireV1 muzzle{};
                muzzle.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::MuzzleFlash);
                muzzle.sourceVehicleId = e->info.id;
                for (int k = 0; k < 3; ++k) {
                    muzzle.positionEcef[k] = st.positionEcef[k] + noseEcef[k];
                    muzzle.velocityEcef[k] = carrierVel[k];
                    muzzle.dirEcef[k] = static_cast<float>(fwdEcef[k]);
                }
                muzzle.magnitude = static_cast<float>(b.calibreM);
                muzzle.param = static_cast<float>(b.rounds);
                pushCombatVfxEvent(muzzle);
            }
            for (int r = 0; r < b.rounds; ++r) {
                const double dAz = gunRng_.normal() * b.dispersionRad;
                const double dEl = gunRng_.normal() * b.dispersionRad;
                const double el = b.elevationRad + dEl;
                const double ce = std::cos(el);
                const double muzzleBody[3] = {
                    b.muzzleMs * ce * std::cos(dAz),
                    b.muzzleMs * ce * std::sin(dAz),
                    -b.muzzleMs * std::sin(el)
                };
                double muzzleEcef[3];
                ms::geom::toEcef(st, muzzleBody, muzzleEcef);
                GunProjectile proj;
                proj.id = nextGunProjectileId_++;
                if (proj.id == 0u) proj.id = nextGunProjectileId_++;
                proj.shooter = e->info.id;
                proj.shooterGeneration = e->info.generation;
                for (int k = 0; k < 3; ++k) {
                    proj.positionEcef[k] = st.positionEcef[k] + noseEcef[k];
                    proj.velocityEcef[k] = carrierVel[k] + muzzleEcef[k];
                }
                proj.massKg = b.projectileKg;
                proj.areaM2 = areaM2;
                proj.calibreM = b.calibreM;
                proj.explosiveKg = b.explosiveKg;
                proj.dragK = b.dragK;
                proj.ageS = 0.0;
                proj.maxAgeS = (std::isfinite(b.maxFlightTimeS) && b.maxFlightTimeS > 0.0) ? b.maxFlightTimeS : 6.0;
                proj.tracer = ((gunRoundsFiredCount_++ % 3ull) == 0ull);
                const double subDt = dt * (1.0 - (static_cast<double>(r) + 0.5) / static_cast<double>(b.rounds));
                spawned.emplace_back(proj, std::max(subDt, 1e-4));
            }
            // Newton's 3rd Law cannon recoil impulse with propellant gas jet blowdown factor
            // (US Army Ballistics / GDOTS GAU-8/A ~44 kN & M61A1 ~15 kN datasheets: K_gas ~= 1.55).
            constexpr double kPropellantGasRecoilFactor = 1.55;
            const double totalImpulseNs =
                static_cast<double>(b.rounds) * kPropellantGasRecoilFactor * b.projectileKg * b.muzzleMs;
            if (totalImpulseNs > 0.0 && std::isfinite(totalImpulseNs)) {
                const double ceRec = std::cos(b.elevationRad);
                const double seRec = std::sin(b.elevationRad);
                const double recoilBodyNs[3] = {
                    -totalImpulseNs * ceRec,
                    0.0,
                    totalImpulseNs * seRec};
                const double zeroMoment[3] = {0.0, 0.0, 0.0};
                pool_->vehicle(s).applyImpulse(recoilBodyNs, zeroMoment);
            }
            // Propellant gun-gas ingestion into turbine engine inlets (A-10 / F-14A / F-86 phenomenon):
            // ~0.55 kg hot oxygen-depleted propellant gas per kg of projectile mass.
            if (e->turbineStall.spec().enabled && !st.onGround) {
                const double propKg = static_cast<double>(b.rounds) * 0.55 * b.projectileKg;
                const double airRho = 1.225 * ms::geom::densityRatio(std::max(0.0, st.altitudeMslM));
                e->turbineStall.injectGunGas(propKg, airRho, st.airspeedTrueMs);
            }
        }
    }

    if (gunProjectiles_.empty() && spawned.empty()) return;

    // Helper: exact WGS-84 ECEF -> geodetic (lat, lon, altM) and local up unit vector.
    auto ecefToGeodetic = [](const double p[3], double& lat, double& lon, double& altM, double up[3]) noexcept {
        constexpr double a = 6378137.0;
        constexpr double f = 1.0 / 298.257223563;
        constexpr double e2 = f * (2.0 - f);
        constexpr double b = a * (1.0 - f);
        constexpr double ep2 = (a * a - b * b) / (b * b);
        const double x = p[0], y = p[1], z = p[2];
        const double r = std::hypot(x, y);
        lon = std::atan2(y, x);
        if (r < 1e-6) {
            lat = z >= 0.0 ? 1.5707963267948966 : -1.5707963267948966;
            altM = std::abs(z) - b;
        } else {
            const double th = std::atan2(z * a, r * b);
            const double st = std::sin(th), ct = std::cos(th);
            lat = std::atan2(z + ep2 * b * st * st * st, r - e2 * a * ct * ct * ct);
            const double slat = std::sin(lat), clat = std::cos(lat);
            const double N = a / std::sqrt(1.0 - e2 * slat * slat);
            altM = (std::abs(clat) > 1e-6) ? (r / clat - N) : (std::abs(z) / std::abs(slat) - N * (1.0 - e2));
        }
        const double cl = std::cos(lat);
        up[0] = cl * std::cos(lon);
        up[1] = cl * std::sin(lon);
        up[2] = std::sin(lat);
    };

    // Integrate and test one projectile over `stepDt` using sub-stepped RK4,
    // altitude-stratified wind (coupled to shooter's WindShearProfile when present),
    // ICAO ISA speed of sound/density, published BRL/McCoy G7 Mach-dependent drag Cd(M),
    // WGS-84 Somigliana latitude+altitude gravity, and rotating-ECEF Coriolis acceleration
    // -2 * Omega_E x v (NATO STANAG 4355 / WGS-84).
    const double envWindFromRad = units::degreesToRadians(environment_.windDirectionDeg);
    const double envWindNorthMs = -environment_.windSpeedMs * std::cos(envWindFromRad);
    const double envWindEastMs = -environment_.windSpeedMs * std::sin(envWindFromRad);
    const double tSeaLevelK = (std::isfinite(environment_.temperatureSeaLevelK) && environment_.temperatureSeaLevelK > 150.0)
                                  ? environment_.temperatureSeaLevelK
                                  : 288.15;
    const double pSeaLevelPa = (std::isfinite(environment_.pressureSeaLevelPa) && environment_.pressureSeaLevelPa > 10000.0)
                                   ? environment_.pressureSeaLevelPa
                                   : 101325.0;

    // Resolve optional active WindShearProfile attached to a shooter so high-altitude cannon
    // projectiles experience the exact same Ekman boundary layer + Gaussian jet stream wind field.
    auto advanceOne = [&](GunProjectile& proj, double stepDt) -> bool {
        if (proj.ageS >= proj.maxAgeS) return false;
        double lat = 0.0, lon = 0.0, altM = 0.0, up[3] = {0.0, 0.0, 1.0};
        ecefToGeodetic(proj.positionEcef, lat, lon, altM, up);

        // Local NED -> ECEF wind velocity at projectile position (including WindShearProfile if active).
        double windNorthMs = envWindNorthMs, windEastMs = envWindEastMs;
        if (const auto* ws = findWindShearProfile(proj.shooter)) {
            sampleLocalWindNed(ws, lat, lon, altM, windNorthMs, windEastMs);
        }
        const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
        const double windEcef[3] = {
            -sl * co * windNorthMs - so * windEastMs,
            -sl * so * windNorthMs + co * windEastMs,
            cl * windNorthMs};

        // WGS-84 Somigliana normal gravity at geodetic latitude (includes Earth centrifugal term).
        constexpr double kGeEq = 9.7803253359;              // m/s^2 equatorial normal gravity (NGA STND 0036)
        constexpr double kSomiglianaK = 0.00193185265241;   // WGS-84 Somigliana constant
        constexpr double kWgs84E2 = 0.0066943799901413165;  // WGS-84 first eccentricity squared
        constexpr double kMeanEarthRadiusM = 6371008.8;     // IUGG mean Earth radius (m)
        constexpr double kTwoEarthOmega = 2.0 * 7.292115e-5; // 2 * Omega_Earth (rad/s, WGS-84 / STANAG 4355)
        constexpr double kGammaR = 1.4 * 287.05287;          // Dry air gamma * R (m^2 / (s^2 K))
        const double sin2Lat = sl * sl;
        const double gSurface = kGeEq * (1.0 + kSomiglianaK * sin2Lat) / std::sqrt(1.0 - kWgs84E2 * sin2Lat);

        auto accelAt = [&](const double p[3], const double v[3], double aOut[3]) noexcept {
            // Altitude perturbation along local up vector for accurate non-standard ISA density/Mach & free-air gravity
            const double dh = (p[0] - proj.positionEcef[0]) * up[0] +
                              (p[1] - proj.positionEcef[1]) * up[1] +
                              (p[2] - proj.positionEcef[2]) * up[2];
            const double h = std::max(0.0, altM + dh);
            const double rhoRatio = ms::countermeasure::isaAirDensityKgM3(h, tSeaLevelK, pSeaLevelPa) / 1.225;
            const double tempK = ms::countermeasure::isaTemperatureK(h, tSeaLevelK);
            const double soundMs = std::sqrt(kGammaR * tempK);
            const double vr[3] = {v[0] - windEcef[0], v[1] - windEcef[1], v[2] - windEcef[2]};
            const double vRel = ms::geom::norm3(vr);
            const double mach = vRel / std::max(soundMs, 100.0);
            // Scale card's calibrated supersonic dragK by BRL/McCoy G7 Cd(M) / 0.30
            const double kMach = proj.dragK * (ms::gun::g7DragCoefficient(mach) / 0.30);
            const double rScale = kMeanEarthRadiusM / (kMeanEarthRadiusM + h);
            const double gLocal = gSurface * rScale * rScale;
            // Rotating-ECEF Coriolis acceleration: -2 * (0, 0, Omega_E) x v = (+2*Omega_E*vy, -2*Omega_E*vx, 0).
            aOut[0] = -kMach * rhoRatio * vRel * vr[0] - gLocal * up[0] + kTwoEarthOmega * v[1];
            aOut[1] = -kMach * rhoRatio * vRel * vr[1] - gLocal * up[1] - kTwoEarthOmega * v[0];
            aOut[2] = -kMach * rhoRatio * vRel * vr[2] - gLocal * up[2];
        };

        double p0[3], p1[3], v1[3];
        for (int k = 0; k < 3; ++k) {
            p0[k] = proj.positionEcef[k];
            p1[k] = p0[k];
            v1[k] = proj.velocityEcef[k];
        }
        const int subSteps = std::max(1, static_cast<int>(std::ceil(stepDt / 0.01)));
        const double hStep = stepDt / static_cast<double>(subSteps);
        for (int ss = 0; ss < subSteps; ++ss) {
            double a1[3], a2[3], a3[3], a4[3];
            double pTmp[3], vTmp[3];
            accelAt(p1, v1, a1);
            for (int k = 0; k < 3; ++k) {
                pTmp[k] = p1[k] + 0.5 * hStep * v1[k];
                vTmp[k] = v1[k] + 0.5 * hStep * a1[k];
            }
            accelAt(pTmp, vTmp, a2);
            double v2[3] = {vTmp[0], vTmp[1], vTmp[2]};
            for (int k = 0; k < 3; ++k) {
                pTmp[k] = p1[k] + 0.5 * hStep * v2[k];
                vTmp[k] = v1[k] + 0.5 * hStep * a2[k];
            }
            accelAt(pTmp, vTmp, a3);
            double v3[3] = {vTmp[0], vTmp[1], vTmp[2]};
            for (int k = 0; k < 3; ++k) {
                pTmp[k] = p1[k] + hStep * v3[k];
                vTmp[k] = v1[k] + hStep * a3[k];
            }
            accelAt(pTmp, vTmp, a4);
            double v4[3] = {vTmp[0], vTmp[1], vTmp[2]};
            for (int k = 0; k < 3; ++k) {
                p1[k] += (hStep / 6.0) * (v1[k] + 2.0 * v2[k] + 2.0 * v3[k] + v4[k]);
                v1[k] += (hStep / 6.0) * (a1[k] + 2.0 * a2[k] + 2.0 * a3[k] + a4[k]);
            }
        }
        proj.ageS += stepDt;

        // Check swept intersection against alive aircraft (excluding the shooter).
        const double fracStart = std::clamp(1.0 - stepDt / dt, 0.0, 1.0);
        for (std::size_t s = 0; s < entries_.size(); ++s) {
            Entry* v = entries_[s].get();
            if (!v || v->info.id == proj.shooter || v->info.role != ms::Role::Aircraft || s >= states.size()) continue;
            if (v->destruction.hullRetired) continue;
            const sim::VehicleState& stNow = states[s];
            const sim::VehicleState& stPrev = (s < stepStates_.size()) ? stepStates_[s] : stNow;

            // Broad-phase distance from target centre to segment p0 -> p1 (60 m clears 56.4 m B-52H wingtips + frame motion).
            double dSeg[3], toTgt[3];
            for (int k = 0; k < 3; ++k) {
                dSeg[k] = p1[k] - p0[k];
                toTgt[k] = stNow.positionEcef[k] - p0[k];
            }
            const double segLen2 = ms::geom::dot3(dSeg, dSeg);
            const double tProj = segLen2 > 1e-9 ? std::clamp(ms::geom::dot3(toTgt, dSeg) / segLen2, 0.0, 1.0) : 0.0;
            double closest[3];
            for (int k = 0; k < 3; ++k) closest[k] = (p0[k] + dSeg[k] * tProj) - stNow.positionEcef[k];
            if (ms::geom::dot3(closest, closest) > 60.0 * 60.0) continue;

            // Ground surface air-defense batteries (SurfaceUnitModel) have no aircraft .damage.json;
            // evaluate exact 3-D swept segment vs oriented bounding box intersection and apply physical
            // kinetic + HEI structural damage directly to the surface hull.
            if (v->info.type.rfind("surface:", 0) == 0) {
                auto* surf = dynamic_cast<sim::SurfaceUnitModel*>(&pool_->vehicle(v->slot));
                if (!surf) continue;
                const auto& sp = surf->spec();
                const double* R = stNow.rotationBodyToEcef;
                double b0[3], b1[3];
                const double rel0[3] = {
                    p0[0] - stNow.positionEcef[0],
                    p0[1] - stNow.positionEcef[1],
                    p0[2] - stNow.positionEcef[2],
                };
                const double rel1[3] = {
                    p1[0] - stNow.positionEcef[0],
                    p1[1] - stNow.positionEcef[1],
                    p1[2] - stNow.positionEcef[2],
                };
                for (int k = 0; k < 3; ++k) {
                    b0[k] = R[k] * rel0[0] + R[3 + k] * rel0[1] + R[6 + k] * rel0[2];
                    b1[k] = R[k] * rel1[0] + R[3 + k] * rel1[1] + R[6 + k] * rel1[2];
                }
                const double halfExt[3] = {0.5 * sp.lengthM, 0.5 * sp.beamM, 0.5 * sp.heightM};
                double tMin = 0.0, tMax = 1.0;
                bool hitObb = true;
                for (int axis = 0; axis < 3; ++axis) {
                    const double dir = b1[axis] - b0[axis];
                    if (std::abs(dir) < 1e-9) {
                        if (b0[axis] < -halfExt[axis] || b0[axis] > halfExt[axis]) {
                            hitObb = false;
                            break;
                        }
                    } else {
                        double tA = (-halfExt[axis] - b0[axis]) / dir;
                        double tB = ( halfExt[axis] - b0[axis]) / dir;
                        if (tA > tB) std::swap(tA, tB);
                        tMin = std::max(tMin, tA);
                        tMax = std::min(tMax, tB);
                        if (tMin > tMax) {
                            hitObb = false;
                            break;
                        }
                    }
                }
                if (!hitObb) continue;

                double vVel[3];
                ms::geom::velocityEcef(stNow, vVel);
                const double vImpact[3] = {
                    proj.velocityEcef[0] + tMin * (v1[0] - proj.velocityEcef[0]),
                    proj.velocityEcef[1] + tMin * (v1[1] - proj.velocityEcef[1]),
                    proj.velocityEcef[2] + tMin * (v1[2] - proj.velocityEcef[2]),
                };
                const double rvx = vImpact[0] - vVel[0];
                const double rvy = vImpact[1] - vVel[1];
                const double rvz = vImpact[2] - vVel[2];
                const double relSpd2 = rvx * rvx + rvy * rvy + rvz * rvz;
                const double keJ = 0.5 * proj.massKg * relSpd2;
                const double heiJ = std::max(0.0, proj.explosiveKg) * 4.184e6;
                const double directKillJ = std::max(sp.hullTntKillKg, 10.0) * 1.2e5;
                const double deltaDamage = std::clamp((keJ + heiJ) / directKillJ, 0.005, 0.35);
                const double hitPosEcef[3] = {
                    p0[0] + tMin * (p1[0] - p0[0]),
                    p0[1] + tMin * (p1[1] - p0[1]),
                    p0[2] + tMin * (p1[2] - p0[2]),
                };
                const bool alreadyDestroyed = surf->damageState().destroyed;
                const bool ignitesFire = !alreadyDestroyed && (surf->damageState().hullIntegrity - deltaDamage <= 0.55);
                const bool newlyKilled = !alreadyDestroyed && surf->applyHullDamage(deltaDamage, false, ignitesFire);
                if (!alreadyDestroyed) {
                    pool_->refreshState(v->slot);
                    v->destruction.overallDamage = std::max(v->destruction.overallDamage, 1.0 - surf->damageState().hullIntegrity);
                    v->destruction.scorchIntensity = std::clamp(v->destruction.overallDamage * 1.2, 0.0, 1.0);
                    const Entry* shooterEntry = entry(proj.shooter);
                    auto hitEv = engagementEvent(*v, ipc::EngagementKind::Hit, "gun");
                    hitEv.target = shooterEntry ? static_cast<std::uint32_t>(shooterEntry->slot) + 1u : 0u;
                    hitEv.index = 1u;
                    engage(hitEv);
                    if (ignitesFire && v->wreckFireUntilS < simTime_ + 10.0) {
                        auto fireEv = engagementEvent(*v, ipc::EngagementKind::Fire, "radar_generator");
                        fireEv.amountKg = 60.0;
                        fireEv.rateKgS = 2.0;
                        for (int k = 0; k < 3; ++k) {
                            fireEv.positionEcef[k] = hitPosEcef[k];
                            fireEv.velocityEcef[k] = vVel[k];
                        }
                        engage(fireEv);
                        v->wreckFireUntilS = std::max(v->wreckFireUntilS, simTime_ + 45.0);
                        v->wreckFireName = "sam_fire";
                    }
                    if (newlyKilled) {
                        v->destruction.tier = ms::damage::DestructionTier::CatastrophicKill;
                        v->destruction.grade = ms::damage::DamageGrade::CatastrophicKill;
                        CatastrophicSpawn spawn;
                        spawn.ownerVehicleId = v->info.id;
                        for (int k = 0; k < 3; ++k) spawn.positionEcef[k] = hitPosEcef[k];
                        std::copy_n(stNow.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
                        spawn.airframeMassKg = sp.massKg;
                        spawn.remainingFuelKg = sp.fuelCapacityKg;
                        spawn.explosionTntKg = 30.0;
                        spawn.radiusM = 8.0;
                        spawn.sizeScale = 1.25;
                        spawn.massScale = 1.2;
                        spawn.availableSectionsMask = 0;
                        debrisField_.spawnCatastrophicKill(spawn, debrisRng_);
                    }
                    if (shooterEntry) {
                        recordEngagement("damage", *shooterEntry, v->info.id, newlyKilled ? "sam_destroyed" : "gun", newlyKilled);
                    } else {
                        recordEngagement("damage", *v, v->info.id, newlyKilled ? "sam_destroyed" : "gun", newlyKilled);
                    }
                }
                ipc::CombatVfxEventWireV1 hitVfx{};
                hitVfx.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::BulletAirframeHit);
                hitVfx.sourceVehicleId = v->info.id;
                const double spd = std::max(ms::geom::norm3(vImpact), 1e-3);
                for (int k = 0; k < 3; ++k) {
                    hitVfx.positionEcef[k] = hitPosEcef[k];
                    hitVfx.velocityEcef[k] = vVel[k];
                    hitVfx.dirEcef[k] = static_cast<float>(vImpact[k] / spd);
                }
                hitVfx.magnitude = static_cast<float>(keJ);
                hitVfx.param = static_cast<float>(proj.explosiveKg);
                pushCombatVfxEvent(hitVfx);
                return false; // projectile consumed on surface unit hull impact
            }

            if (!ensureDamage(*v) || !v->damage) continue;
            double cg[3] = {0.0, 0.0, 0.0};
            auto& vModel = pool_->vehicle(v->slot);
            if (!vModel.cgFromOriginBodyM(cg)) continue;

            const double* R = stNow.rotationBodyToEcef;
            double cgEcef[3];
            ms::geom::toEcef(stNow, cg, cgEcef);
            double vStartPos[3], vEndPos[3];
            for (int k = 0; k < 3; ++k) {
                vStartPos[k] = stPrev.positionEcef[k] + fracStart * (stNow.positionEcef[k] - stPrev.positionEcef[k]) - cgEcef[k];
                vEndPos[k] = stNow.positionEcef[k] - cgEcef[k];
            }
            double vVel[3];
            ms::geom::velocityEcef(stNow, vVel);

            ms::damage::Target target;
            for (std::size_t k = 0; k < 3; ++k) target.bodyToEcef[k] = {R[k], R[3 + k], R[6 + k]};
            target.at = {vEndPos[0], vEndPos[1], vEndPos[2]};
            target.velocity = {vVel[0], vVel[1], vVel[2]};
            const double hTgt = std::max(0.0, stNow.altitudeMslM);
            const double rhoTgt = ms::countermeasure::isaAirDensityKgM3(hTgt, tSeaLevelK, pSeaLevelPa);
            const double tempTgt = ms::countermeasure::isaTemperatureK(hTgt, tSeaLevelK);
            target.airDensity = rhoTgt;
            target.airTemperatureK = tempTgt;
            target.airPressurePa = rhoTgt * 287.05287 * tempTgt;

            const double vImpact[3] = {
                proj.velocityEcef[0] + tProj * (v1[0] - proj.velocityEcef[0]),
                proj.velocityEcef[1] + tProj * (v1[1] - proj.velocityEcef[1]),
                proj.velocityEcef[2] + tProj * (v1[2] - proj.velocityEcef[2]),
            };
            const ms::damage::V3 startRel = {p0[0] - vStartPos[0], p0[1] - vStartPos[1], p0[2] - vStartPos[2]};
            const ms::damage::V3 endRel = {p1[0] - vEndPos[0], p1[1] - vEndPos[1], p1[2] - vEndPos[2]};
            const ms::damage::V3 relVel = {vImpact[0] - vVel[0], vImpact[1] - vVel[1], vImpact[2] - vVel[2]};

            const ms::damage::Impact impact = ms::damage::assessProjectileSegment(
                v->damage->attachedGeometry(), target, startRel, endRel, relVel,
                proj.massKg, proj.areaM2, proj.explosiveKg);
            if (impact.fragmentsStriking > 0) {
                Detonation det;
                det.store = "gun";
                det.weapon = proj.shooter;
                for (int k = 0; k < 3; ++k) {
                    det.positionEcef[k] = p1[k];
                    det.velocityEcef[k] = vImpact[k];
                }
                const Entry* shooterEntry = entry(proj.shooter);
                const std::optional<std::uint32_t> sourceSlot =
                    shooterEntry ? std::optional<std::uint32_t>{static_cast<std::uint32_t>(shooterEntry->slot)} : std::nullopt;
                auto events = applyDamagePreparedV1(*v, det, impact, stNow, cg, target.airPressurePa, {},
                                                    sourceSlot, proj.shooterGeneration, false, false, nullptr);
                for (const auto& ev : events) engage(ev);
                if (shooterEntry) {
                    recordEngagement("damage", *shooterEntry, v->info.id, "gun", v->crewLost);
                } else {
                    recordEngagement("damage", *v, v->info.id, "gun", v->crewLost);
                }
                {
                    // Place BulletAirframeHit at the exact struck airframe skin/component coordinate rather than
                    // segment endpoint p1 (which can overshoot 10-25 m past the nose during a 0.02 s step!).
                    ms::damage::V3 hitPosSum{};
                    double hitWeight = 0.0;
                    const auto& af = v->damage->airframe();
                    for (const auto& ph : impact.panels) {
                        if (ph.hits > 0 && ph.panel >= 0 && static_cast<std::size_t>(ph.panel) < af.panels.size()) {
                            const double w = static_cast<double>(ph.hits) * 2.0;
                            hitPosSum += af.panels[static_cast<std::size_t>(ph.panel)].middle() * w;
                            hitWeight += w;
                        }
                    }
                    for (const auto& ch : impact.components) {
                        if (ch.hits > 0 && ch.component >= 0 && static_cast<std::size_t>(ch.component) < af.components.size()) {
                            const double w = static_cast<double>(ch.hits);
                            hitPosSum += af.components[static_cast<std::size_t>(ch.component)].centre * w;
                            hitWeight += w;
                        }
                    }
                    double impactEcef[3] = {p0[0] + dSeg[0] * tProj, p0[1] + dSeg[1] * tProj, p0[2] + dSeg[2] * tProj};
                    if (hitWeight > 0.0) {
                        const ms::damage::V3 hitBody = hitPosSum * (1.0 / hitWeight);
                        const double relBody[3] = {hitBody.x - cg[0], hitBody.y - cg[1], hitBody.z - cg[2]};
                        double relEcef[3] = {};
                        ms::geom::toEcef(stNow, relBody, relEcef);
                        for (int k = 0; k < 3; ++k) impactEcef[k] = stNow.positionEcef[k] + relEcef[k];
                    }
                    ipc::CombatVfxEventWireV1 hitEv{};
                    hitEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::BulletAirframeHit);
                    hitEv.sourceVehicleId = v->info.id;
                    const double spd = std::max(ms::geom::norm3(vImpact), 1e-3);
                    const double relSpd2 = relVel.x * relVel.x + relVel.y * relVel.y + relVel.z * relVel.z;
                    for (int k = 0; k < 3; ++k) {
                        hitEv.positionEcef[k] = impactEcef[k];
                        hitEv.velocityEcef[k] = vVel[k];
                        hitEv.dirEcef[k] = static_cast<float>(vImpact[k] / spd);
                    }
                    hitEv.magnitude = static_cast<float>(0.5 * proj.massKg * relSpd2);
                    hitEv.param = static_cast<float>(proj.explosiveKg);
                    pushCombatVfxEvent(hitEv);
                }
                return false; // projectile consumed on impact
            }
        }

        // Commit updated projectile state and check ground/range expiry.
        for (int k = 0; k < 3; ++k) {
            proj.positionEcef[k] = p1[k];
            proj.velocityEcef[k] = v1[k];
        }
        ecefToGeodetic(proj.positionEcef, lat, lon, altM, up);
        const double groundM = ground_ ? ground_->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
        if (altM <= groundM) {
            ipc::CombatVfxEventWireV1 surfEv{};
            surfEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::BulletSurfaceImpact);
            surfEv.sourceVehicleId = proj.shooter;
            const double spd = ms::geom::norm3(proj.velocityEcef);
            for (int k = 0; k < 3; ++k) {
                surfEv.positionEcef[k] = proj.positionEcef[k] + up[k] * std::max(0.0, groundM - altM);
                surfEv.velocityEcef[k] = 0.0;
                surfEv.dirEcef[k] = static_cast<float>(up[k]);
            }
            surfEv.magnitude = static_cast<float>(0.5 * proj.massKg * spd * spd);
            surfEv.param = static_cast<float>(proj.explosiveKg);
            const auto sk = detectImpactSurfaceAt(lat, lon);
            surfEv.flags = static_cast<std::uint8_t>(sk);
            pushCombatVfxEvent(surfEv);
            return false;
        }
        if (proj.ageS >= proj.maxAgeS || ms::geom::norm3(proj.velocityEcef) < 50.0) {
            return false;
        }
        return true;
    };

    // Advance existing projectiles by full `dt`.
    std::size_t writeIdx = 0;
    for (std::size_t i = 0; i < gunProjectiles_.size(); ++i) {
        if (advanceOne(gunProjectiles_[i], dt)) {
            if (writeIdx != i) gunProjectiles_[writeIdx] = gunProjectiles_[i];
            ++writeIdx;
        }
    }
    gunProjectiles_.resize(writeIdx);

    // Advance newly spawned projectiles by their staggered sub-step and retain surviving ones.
    for (auto& [proj, subDt] : spawned) {
        if (advanceOne(proj, subDt)) {
            gunProjectiles_.push_back(proj);
        }
    }
}

const effects::WindShearProfile* World::findWindShearProfile(std::uint32_t vehicleId) const noexcept {
    if (vehicleId == 0u) return nullptr;
    for (const auto& entry : entries_) {
        if (!entry || entry->info.id != vehicleId) continue;
        for (const auto& fx : entry->effects) {
            if (!fx || !fx->enabled) continue;
            if (const auto* ws = dynamic_cast<const effects::WindShearProfile*>(fx.get())) {
                return ws;
            }
        }
        break;
    }
    return nullptr;
}

void World::sampleLocalWindNed(const effects::WindShearProfile* ws, double latRad, double lonRad,
                               double altMslM, double& wNorthOut, double& wEastOut) const noexcept {
    const double envWindFromRad = units::degreesToRadians(environment_.windDirectionDeg);
    const double envWindNorthMs = -environment_.windSpeedMs * std::cos(envWindFromRad);
    const double envWindEastMs = -environment_.windSpeedMs * std::sin(envWindFromRad);
    if (!ws) {
        wNorthOut = envWindNorthMs;
        wEastOut = envWindEastMs;
        return;
    }
    const double groundH = ground_ ? ground_->pointHeightAboveEllipsoidM(latRad, lonRad) : 0.0;
    const double altMsl = std::max(0.0, altMslM);
    const double altAgl = std::max(0.0, altMslM - (std::isfinite(groundH) ? groundH : 0.0));
    double wNorth = 0.0, wEast = 0.0;
    if (ws->surfaceWindMs > 0.0) {
        const double z0 = std::clamp(ws->surfaceRoughnessM, 1e-4, 2.0);
        const double zEff = std::clamp(altAgl, std::max(1.0, z0 * 2.0), 1000.0);
        const double logScale = std::log(zEff / z0) / std::max(std::log(10.0 / z0), 0.2);
        const double speed = ws->surfaceWindMs * std::clamp(logScale, 0.25, 2.2);
        const double hemiSign = (latRad < 0.0) ? -1.0 : 1.0;
        const double ekmanFrac = std::clamp(altAgl / 1000.0, 0.0, 1.0);
        const double fromRad = (ws->surfaceFromDeg + hemiSign * ws->ekmanVeerDeg * ekmanFrac) * units::kDegreesToRadians;
        wNorth += -speed * std::cos(fromRad);
        wEast += -speed * std::sin(fromRad);
    } else {
        wNorth += envWindNorthMs;
        wEast += envWindEastMs;
    }
    if (ws->jetSpeedMs > 0.0 && ws->jetHalfWidthM > 10.0) {
        const double dz = (altMsl - ws->jetAltitudeM) / ws->jetHalfWidthM;
        const double jetFrac = std::exp(-0.5 * dz * dz);
        const double aglMask = std::clamp(altAgl / 500.0, 0.0, 1.0);
        const double speed = ws->jetSpeedMs * jetFrac * aglMask;
        const double fromRad = ws->jetFromDeg * units::kDegreesToRadians;
        wNorth += -speed * std::cos(fromRad);
        wEast += -speed * std::sin(fromRad);
    }
    wNorthOut = wNorth;
    wEastOut = wEast;
}

} // namespace fsim::session
