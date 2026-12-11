// Section separation, terrain/water impacts, multi-tier destruction state machine, debris retirement & wreck slides.
#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldDamageInternal.h"
#include "simulation/runtime/world/WorldLiquidMaterials.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/mission_systems/damage/Debris.h"
#include "simulation/mission_systems/damage/Impact.h"
#include "foundation/core/Log.h"
#include "foundation/core/Units.h"
#include "foundation/io/AssetResolver.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>

namespace fsim::session {

using namespace damage_detail;

bool World::ensureDamage(Entry& e) {
    if (e.damage) return true;
    const auto af = airframes_.find(e.info.aircraft);
    if (af == airframes_.end() || (e.info.role!=ms::Role::Aircraft&&
        !(e.info.role==ms::Role::Debris&&e.damageOwnedSection))) return false;
    auto& model = pool_->vehicle(e.slot);
    e.damage=e.damageOwnedSection?std::make_unique<ms::damage::VehicleDamage>(af->second,*e.damageOwnedSection):
        std::make_unique<ms::damage::VehicleDamage>(af->second);
    if(e.damageOwnedSection)for(const auto& tank:af->second->sections[static_cast<std::size_t>(*e.damageOwnedSection)].tanks)
        e.damage->setDetachedFuelKg(tank.index,0); // Native physical reset restores the empty piece model.
    e.damageRng = Rng::forVehicle(options_.seed, kDamageStream, e.info.id);
    e.destructionRng = Rng::forVehicle(options_.seed, 0x4453'5452ull, e.info.id); // "DSTR": independent stream
    auto& r = e.damageReads;
    const char* axes[3] = {"x", "y", "z"};
    for (std::size_t k = 0; k < 3; ++k) {
        r.aero[k] = model.property(std::string("forces/fb") + axes[k] + "-aero-lbs");
        r.total[k] = model.property(std::string("forces/fb") + axes[k] + "-total-lbs");
    }
    r.weight = model.property("inertia/weight-lbs");
    r.qbar = model.property("aero/qbar-psf");
    int tanks = 0; // (its tanks: as many as it lists - the first's name has no index)
    for (const auto& [name, value] : model.properties("propulsion")) { // (names below the prefix)
        (void)value;
        if (name == "tank/contents-lbs") tanks = std::max(tanks, 1);
        const auto close = name.find(']');
        if (name.rfind("tank[", 0) == 0 && close != std::string::npos && name.compare(close, std::string::npos, "]/contents-lbs") == 0)
            tanks = std::max(tanks, std::stoi(name.substr(5, close - 5)) + 1);
    }
    for (int k = 0; k < tanks; ++k) r.tanks.push_back(model.property("propulsion/tank[" + std::to_string(k) + "]/contents-lbs"));
    return true;
}

void World::separated(Entry& e, int section, const sim::VehicleState* as, const Thrown* thrown) {
    separatedAt(e,section,as,thrown,nullptr);
}

void World::separatedAt(Entry& e, int section, const sim::VehicleState* as, const Thrown* thrown,
                         std::vector<ipc::EngagementEvent>* events, bool forceBurning) {
    const auto& a = e.damage->airframe();
    const auto& sec = a.sections[static_cast<std::size_t>(section)];
    auto& model = pool_->vehicle(e.slot);
    // the aircraft as it was, and where its CG is from its model's origin (the section's place is from that)
    Parting part;
    if (as) part.before=*as;
    else model.state(part.before);
    model.cgFromOriginBodyM(part.cgFromOrigin);
    // Copy accumulated holes, fire and component state before clearing parent
    // tank contents. The piece's empty native origin is this section's CG.
    auto inherited=e.damage->detachedState(section,sec.cg);
    // what leaves with it: its structure, its tanks' fuel, its stations' stores - off the aircraft at once, so its CG,
    // its inertia and its state move to what is left (FlightModel::endMassChange)
    model.beginMassChange();
    double at[3];
    structural(a, sec.cg, at);
    model.removeMass(sec.massKg, at);
    for (const auto& t : sec.tanks)
        if (t.index >= 0 && static_cast<std::size_t>(t.index) < e.damageReads.tanks.size()) {
            auto& contents = e.damageReads.tanks[static_cast<std::size_t>(t.index)];
            const double kg=contents.get()*kLbsToKg;part.fuelKg+=kg;
            if(inherited)inherited->setDetachedFuelKg(t.index,kg);
            contents.set(0.0);
        }
    double storesKg = 0.0;
    for (const int station : sec.stations) {
        const double stKg = e.ms.loseStation(station, simTime_);
        part.stations.emplace_back(station, stKg);
        storesKg += stKg;
    }
    applyStoreMasses(e);
    model.endMassChange(sec.inertia.data(), nullptr);

    const auto emit=[&](ipc::EngagementEvent event){ if (events) events->push_back(event); else engage(event); };
    bool sectionBurning = forceBurning;
    if (inherited) {
        for (const auto& [tank, state] : inherited->tanks())
            if (state.burning) sectionBurning = true;
    }

    // Build shared breakup geometry for DebrisField (used in both LightweightDebris and passive shard emission).
    const double partTotalKg = std::max(sec.massKg + part.fuelKg + storesKg, 1.0);
    const ms::damage::V3 relCg = sec.cg - v3(part.cgFromOrigin);
    const ms::damage::V3 relRoot = sec.root - v3(part.cgFromOrigin);
    const ms::damage::V3 secPosEcef = v3(part.before.positionEcef) + rotate(part.before, relCg);
    const ms::damage::V3 rootPosEcef = v3(part.before.positionEcef) + rotate(part.before, relRoot);
    ms::damage::V3 pushBody = ms::damage::normalized(sec.cg - sec.root) * kSeparationMs;
    if (thrown) {
        const auto referenceCg = thrown->sharedCgFromOriginBodyM.value_or(v3(part.cgFromOrigin));
        auto extra = v3(thrown->impulseBody) * (1.0 / partTotalKg) - v3(thrown->sharedBody) -
                     ms::damage::cross(v3(thrown->sharedAngularBody), sec.cg - referenceCg);
        if (const double speed = ms::damage::length(extra); speed > kThrownMostMs) extra = extra * (kThrownMostMs / speed);
        pushBody += extra;
    }
    const ms::damage::V3 secVelEcef =
        rotate(part.before, v3(part.before.velocityBodyMs) + ms::damage::cross(v3(part.before.angularRateBodyRadS), relCg) + pushBody);

    SectionBreakupSpawn debrisSpawn;
    debrisSpawn.ownerVehicleId = e.info.id;
    if (sec.name == "nose") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionNose;
    else if (sec.name == "centre") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionCentre;
    else if (sec.name == "left wing") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionLeftWing;
    else if (sec.name == "right wing") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionRightWing;
    else if (sec.name == "tail") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionTail;
    debrisSpawn.rootPositionEcef[0] = rootPosEcef.x; debrisSpawn.rootPositionEcef[1] = rootPosEcef.y; debrisSpawn.rootPositionEcef[2] = rootPosEcef.z;
    debrisSpawn.sectionPositionEcef[0] = secPosEcef.x; debrisSpawn.sectionPositionEcef[1] = secPosEcef.y; debrisSpawn.sectionPositionEcef[2] = secPosEcef.z;
    debrisSpawn.sectionVelocityEcef[0] = secVelEcef.x; debrisSpawn.sectionVelocityEcef[1] = secVelEcef.y; debrisSpawn.sectionVelocityEcef[2] = secVelEcef.z;
    std::copy_n(part.before.rotationBodyToEcef, 9, debrisSpawn.rotationBodyToEcef);
    std::copy_n(part.before.angularRateBodyRadS, 3, debrisSpawn.angularRateBodyRadS);
    const AirframeScale sepScale = computeAirframeScale(&a, model, model.energy().massKg);
    debrisSpawn.sectionMassKg = partTotalKg;
    debrisSpawn.fuelKg = part.fuelKg;
    debrisSpawn.spanM = std::max(ms::damage::length(sec.cg - sec.root) * 2.0, 0.35 * sepScale.sizeScale);
    debrisSpawn.sizeScale = sepScale.sizeScale;
    debrisSpawn.surface = e.destruction.surface;
    debrisSpawn.isWing = sec.name.find("wing") != std::string::npos || sec.name.find("tail") != std::string::npos;
    debrisSpawn.burning = sectionBurning;

    if (destructionMode_ == DestructionModeV1::LightweightDebris) {
        // VIS-M11: Zero jsbsim:<piece> child vehicles spawned! Equal/opposite separation impulse is
        // applied directly to the remaining parent airframe and the departing section + ragged shards
        // enter the lightweight 6-DOF DebrisField.
        if (inherited) {
            for (const auto& [tank, state] : inherited->tanks()) {
                if (!state.burning) continue;
                const auto component = static_cast<std::size_t>(std::max(state.component, 0));
                if (component < a.components.size()) emit(engagementEvent(e, ipc::EngagementKind::Fire, a.components[component].name));
                e.fireRates[tank] = 0.0;
            }
        }
        sim::VehicleState restState;
        model.state(restState);
        const auto impulseEcef = rotate(part.before, pushBody * partTotalKg);
        const auto restImpulse = unrotate(restState, impulseEcef * (-1.0));
        const auto restArm = unrotate(restState, secPosEcef - v3(restState.positionEcef));
        const auto restAngular = ms::damage::cross(restArm, restImpulse);
        const double restNs[] = {restImpulse.x, restImpulse.y, restImpulse.z};
        const double restNms[] = {restAngular.x, restAngular.y, restAngular.z};
        model.applyImpulse(restNs, restNms);
        debrisSpawn.spawnPrimaryChunk = true;
        debrisField_.spawnSectionBreakup(debrisSpawn, debrisRng_);
        // Localized fiery snap at the torn root if fuel/fire was present in the sheared section (Grade 3 visual punch).
        if (!e.destruction.hullRetired && (part.fuelKg > 10.0 || sectionBurning)) {
            ipc::EngagementEvent rootFlash = engagementEvent(e, ipc::EngagementKind::Fire, sec.name);
            rootFlash.positionEcef[0] = rootPosEcef.x;
            rootFlash.positionEcef[1] = rootPosEcef.y;
            rootFlash.positionEcef[2] = rootPosEcef.z;
            rootFlash.velocityEcef[0] = secVelEcef.x;
            rootFlash.velocityEcef[1] = secVelEcef.y;
            rootFlash.velocityEcef[2] = secVelEcef.z;
            rootFlash.amountKg = std::clamp(part.fuelKg * 0.14, 7.0, 24.0);
            rootFlash.rateKgS = 0.0;
            rootFlash.massKg = 0.0;
            emit(rootFlash);
        }
    } else {
        // LegacyCompatible mode: retain jsbsim:<piece> child vehicles & MaterialOwnerHandoff for SIM-M02/M03 tests,
        // while also populating passive fracture shards in DebrisField.
        const auto pieceId=launchPiece(e,section,part);
        if(auto* piece=entry(pieceId);piece&&inherited) {
            piece->damageOwnedSection=section;
            piece->damage=std::move(inherited);piece->damageRng=Rng::forVehicle(options_.seed,kDamageStream,pieceId);
            if(damageContinuation_&&!damageContinuation_->pending.empty()) {
                ms::damage::MaterialOwnerHandoff handoff;
                handoff.from=e.info.id;handoff.fromGeneration=e.info.generation;
                handoff.to=piece->info.id;handoff.toGeneration=piece->info.generation;
                if(!ms::damage::prepareMaterialOwnerHandoffV3(handoff,a,piece->damage->attachedGeometry()))
                    throw std::runtime_error("material contact ownership preparation refused");
                damageContinuation_->materialHandoffsV3.push_back(std::move(handoff));
            }
            piece->liquidMaterials=e.liquidMaterials;
            piece->liquidOriginShiftBodyM=e.liquidOriginShiftBodyM+sec.cg;
            piece->crewLost=piece->damage->crewLost();
            airframes_[piece->info.aircraft]=std::make_shared<ms::damage::Airframe>(piece->damage->airframe());
            auto& pieceModel=pool_->vehicle(piece->slot);auto& reads=piece->damageReads;
            const char* axes[]={"x","y","z"};
            for(std::size_t i=0;i<3;++i) {
                reads.aero[i]=pieceModel.property(std::string("forces/fb")+axes[i]+"-aero-lbs");
                reads.total[i]=pieceModel.property(std::string("forces/fb")+axes[i]+"-total-lbs");
            }
            reads.weight=pieceModel.property("inertia/weight-lbs");reads.qbar=pieceModel.property("aero/qbar-psf");
            synchronizeDetachedFuel(pieceModel,*piece->damage);
            for(const auto& [tank,state]:piece->damage->tanks())if(state.burning) {
                const auto component=static_cast<std::size_t>(std::max(state.component,0));
                if(component<a.components.size()) emit(engagementEvent(e,ipc::EngagementKind::Fire,a.components[component].name));
                e.fireRates[tank]=0;
            }
        }
        if (const auto* piece=entry(pieceId)) {
            auto& pieceModel=pool_->vehicle(piece->slot);
            auto& restModel=pool_->vehicle(e.slot);
            sim::VehicleState pieceState,restState;
            pieceModel.state(pieceState); restModel.state(restState);
            const double partKg=pieceModel.energy().massKg;
            if (std::isfinite(partKg) && partKg>0) {
                const auto loadedArm=unrotate(part.before,v3(pieceState.positionEcef)-v3(part.before.positionEcef));
                const auto loadedCg=v3(part.cgFromOrigin)+loadedArm;
                ms::damage::V3 push=ms::damage::normalized(sec.cg-sec.root)*kSeparationMs;
                if (thrown) {
                    const auto referenceCg=thrown->sharedCgFromOriginBodyM.value_or(v3(part.cgFromOrigin));
                    auto extra=v3(thrown->impulseBody)*(1/partKg)-v3(thrown->sharedBody)-
                        ms::damage::cross(v3(thrown->sharedAngularBody),loadedCg-referenceCg);
                    if (const double speed=ms::damage::length(extra); speed>kThrownMostMs) extra=extra*(kThrownMostMs/speed);
                    push+=extra;
                }
                const auto impulseEcef=rotate(part.before,push*partKg);
                const auto pieceImpulse=unrotate(pieceState,impulseEcef);
                const auto restImpulse=unrotate(restState,impulseEcef*(-1));
                const auto restArm=unrotate(restState,v3(pieceState.positionEcef)-v3(restState.positionEcef));
                const auto restAngular=ms::damage::cross(restArm,restImpulse);
                const double pieceNs[]={pieceImpulse.x,pieceImpulse.y,pieceImpulse.z};
                const double restNs[]={restImpulse.x,restImpulse.y,restImpulse.z};
                const double restNms[]={restAngular.x,restAngular.y,restAngular.z};
                pieceModel.applyImpulse(pieceNs,nullptr);
                restModel.applyImpulse(restNs,restNms);
                pool_->refreshState(piece->slot);
            } else LOG_WARN("session") << e.info.name << ": departing section mass unavailable for its internal impulse";
        }
        debrisSpawn.spawnPrimaryChunk = false;
        debrisField_.spawnSectionBreakup(debrisSpawn, debrisRng_);
    }

    for (const auto& change : e.damage->detachComponents(section)) {
        const auto& component=a.components[static_cast<std::size_t>(change.component)];
        using K=ms::damage::Change::Kind;
        if (change.kind==K::CrewLost) {
            e.crewLost=true; emit(engagementEvent(e,ipc::EngagementKind::CrewLost,component.name));
        } else if (change.kind==K::EngineOut) {
            model.seizeEngine(change.engine); emit(engagementEvent(e,ipc::EngagementKind::EngineOut,component.name));
        } else if (change.kind==K::ControlLost) {
            model.failChannel(change.channel); emit(engagementEvent(e,ipc::EngagementKind::ControlLost,change.channel));
        }
    }
    emit(engagementEvent(e, ipc::EngagementKind::Separated, sec.name));
    if (e.destruction.tier < ms::damage::DestructionTier::StructuralBreakup)
        e.destruction.tier = ms::damage::DestructionTier::StructuralBreakup;
    pool_->refreshState(e.slot);
    LOG_INFO("session") << e.info.name << ": its " << sec.name << " failed at its root and left";
}

bool World::separateSection(std::uint32_t id, const std::string& section) {
    Entry* e = entry(id);
    if (!e || !ensureDamage(*e)) return false;
    const int s = e->damage->airframe().section(section);
    if (s < 0 || !e->damage->separate(s)) return false;
    separated(*e, s);
    return true;
}

std::uint32_t World::launchPiece(Entry& from, int section, const Parting& part) {
    const auto& a = from.damage->airframe();
    const auto& sec = a.sections[static_cast<std::size_t>(section)];
    const auto dir = aircraftDirs_.find(from.info.aircraft);
    std::string slug = sec.name;
    for (char& c : slug)
        if (c == ' ') c = '-';
    const std::string piece = from.info.aircraft + "-" + slug;
    if (dir == aircraftDirs_.end() || !std::filesystem::is_regular_file(dir->second / "pieces" / piece / (piece + ".xml"))) {
        // (it has left all the same - its mass, fuel and stores off the aircraft - flown by nothing)
        LOG_WARN("session") << from.info.name << ": no flight model for its " << sec.name << " (hangar's pieces/" << piece << ")";
        return 0;
    }
    const sim::VehicleState& s = part.before;
    const double* R = s.rotationBodyToEcef;
    auto toEcef = [&](const ms::damage::V3& b) {
        return ms::damage::V3{R[0] * b.x + R[1] * b.y + R[2] * b.z, R[3] * b.x + R[4] * b.y + R[5] * b.z, R[6] * b.x + R[7] * b.y + R[8] * b.z};
    };
    // where its centre was (from the aircraft's CG, which the state is at: the section's place is from the model's
    // origin), as it moved there (the aircraft's velocity and its rotation's), pushed off its root
    const ms::damage::V3 r = sec.cg - v3(part.cgFromOrigin);
    const ms::damage::V3 at = v3(s.positionEcef) + toEcef(r);
    const ms::damage::V3 rate = v3(s.angularRateBodyRadS);
    const ms::damage::V3 dv = toEcef(ms::damage::cross(rate, r) + v3(part.pushBody));
    const auto* coordinateSource=dynamic_cast<const sim::NativePositionSourceV1*>(&pool_->vehicle(from.slot));
    sim::NativePositionV1 position;
    const double ecef[]={at.x,at.y,at.z};
    if (!coordinateSource || !coordinateSource->nativePositionV1(ecef,position)) {
        LOG_WARN("session") << from.info.name << ": native position conversion unavailable for its " << sec.name;
        return 0;
    }
    const double lat=position.latitudeRad,lon=position.longitudeRad;
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const ms::damage::V3 north{-sl * co, -sl * so, cl}, east{-so, co, 0.0}, down{-cl * co, -cl * so, -sl};
    VehicleSpec spec;
    spec.name = from.info.name + " " + sec.name;
    spec.type = "jsbsim:" + piece;
    spec.aircraftDir = dir->second / "pieces";
    spec.model = from.info.model;
    spec.initial.latitudeDeg = units::radiansToDegrees(lat);
    spec.initial.longitudeDeg = units::radiansToDegrees(lon);
    spec.initial.altitudeMslM=position.altitudeMslM;
    // Local NED axes change at the piece's position. Preserve the inherited
    // inertial attitude and velocity instead of copying the old local values.
    const ms::damage::V3 bx{R[0],R[3],R[6]},by{R[1],R[4],R[7]},bz{R[2],R[5],R[8]};
    spec.initial.rollDeg=units::radiansToDegrees(std::atan2(ms::damage::dot(down,by),ms::damage::dot(down,bz)));
    spec.initial.pitchDeg=units::radiansToDegrees(std::asin(std::clamp(-ms::damage::dot(down,bx),-1.,1.)));
    spec.initial.headingDeg=units::radiansToDegrees(std::atan2(ms::damage::dot(east,bx),ms::damage::dot(north,bx)));
    const auto velocityEcef=toEcef(v3(s.velocityBodyMs))+dv;
    spec.initial.velocityNedMs[0]=ms::damage::dot(velocityEcef,north);
    spec.initial.velocityNedMs[1]=ms::damage::dot(velocityEcef,east);
    spec.initial.velocityNedMs[2]=ms::damage::dot(velocityEcef,down);
    spec.initial.airspeedTrueMs = s.airspeedTrueMs;
    for (int k = 0; k < 3; ++k) spec.initial.bodyRatesRadS[k] = s.angularRateBodyRadS[k];
    const std::uint32_t id = createVehicle(spec);
    Entry* p = entry(id);
    if (!p) return 0;
    p->info.role = ms::Role::Debris;
    p->info.launcher = from.info.id;
    p->info.launchTimeS = simTime_;
    for (std::size_t c = 0; c < p->catalog->size(); ++c)
        p->host.setAvailability(c, control::Availability::Unavailable, control::Reason::Restricted);
    p->inputs = sim::ControlInputs{};
    poolInputs_[p->slot] = p->inputs;
    // what it took with it: its tanks' fuel (at their middle), each station's stores (at its place) - its own CG and
    // state then moved to all of it, as the aircraft's were (each part moving as its point of the aircraft did)
    auto& model = pool_->vehicle(p->slot);
    model.beginMassChange();
    model.property("inertia/pointmass-weight-lbs").set(part.fuelKg / kLbsToKg); // ("fuel")
    double storesKg = 0.0;
    for (std::size_t k = 0; k < part.stations.size(); ++k) {
        model.property("inertia/pointmass-weight-lbs[" + std::to_string(k + 1) + "]").set(part.stations[k].second / kLbsToKg);
        storesKg += part.stations[k].second;
    }
    model.endMassChange(nullptr, nullptr);
    // drawn as its aircraft's model, its section alone: the model's origin from the piece's CG (its structure's
    // centre and what it carries)
    double shift[3];
    model.cgFromOriginBodyM(shift);
    char offset[96];
    std::snprintf(offset, sizeof offset, ":%.4f,%.4f,%.4f", -(sec.cg.x + shift[0]), -(sec.cg.y + shift[1]), -(sec.cg.z + shift[2]));
    p->info.type = "debris:" + from.info.aircraft + ":" + sec.name + offset;
    publishVehicle(*p); // (recorded, and its row told to a live viewer: its type is what it is drawn by)
    LOG_INFO("session") << "piece " << id << " '" << spec.name << "': " << sec.massKg + part.fuelKg + storesKg << " kg (" << part.fuelKg
                        << " of fuel, " << storesKg << " of stores)";
    return id;
}

void World::impacted(Entry& e, const sim::VehicleState& fallback, const sim::VehicleState& after,
                     const CarrierImpactOverride* carrierOverride) {
    namespace dmg = ms::damage;
    e.impactedHandled = true;
    auto& model = pool_->vehicle(e.slot);
    sim::VehicleState before = fallback;
    sim::TerrainStrikeSnapshotV1 incoming;
    const auto* source = dynamic_cast<const sim::TerrainStrikeSourceV1*>(&model);
    const bool captured = !carrierOverride && source && source->terrainStrikeSnapshotV1(incoming);
    if (captured) before = incoming.state;
    // the local axes there (ECEF), and the ground's or carrier steel structure's normal
    const double lat = after.latitudeRad, lon = after.longitudeRad;
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const dmg::V3 north{-sl * co, -sl * so, cl}, east{-so, co, 0.0}, down{-cl * co, -cl * so, -sl};

    bool isCarrierSteel = false;
    bool onCarrierDeck = false;
    effects::CarrierId hitCarrierId = effects::kNoCarrier;
    dmg::V3 surfaceVel{};
    dmg::V3 impactPosEcef = v3(after.positionEcef);
    dmg::V3 normal{};

    if (carrierOverride != nullptr) {
        isCarrierSteel = true;
        onCarrierDeck = carrierOverride->onCarrierDeck;
        hitCarrierId = carrierOverride->carrierId;
        normal = dmg::normalized(v3(carrierOverride->normalEcef));
        surfaceVel = v3(carrierOverride->surfaceVelocityEcef);
        impactPosEcef = v3(carrierOverride->contactEcef);
    } else if (carriers_ && carriers_->carrierCount() > 0 && std::isfinite(after.altitudeMslM)) {
        effects::DeckContactSample cs{};
        if (carriers_->sampleDeckContact(lat, lon, after.altitudeMslM, cs) &&
            cs.onDeckFootprint && std::abs(cs.heightAboveDeckM) <= 12.0) {
            isCarrierSteel = true;
            onCarrierDeck = true;
            hitCarrierId = cs.carrierId;
            normal = dmg::normalized(v3(cs.deckNormalEcef));
            surfaceVel = v3(cs.deckVelocityEcefMs);
        }
    }
    if (dmg::length(normal) < 0.5) {
        normal = terrainNormalAt(lat, lon);
    }

    // Incoming NED axes belong to that sample's position, not the stopped CG.
    const double bs = std::sin(before.latitudeRad), bc = std::cos(before.latitudeRad);
    const double bo = std::sin(before.longitudeRad), bco = std::cos(before.longitudeRad);
    const dmg::V3 beforeNorth{-bs * bco, -bs * bo, bc}, beforeEast{-bo, bco, 0.0}, beforeDown{-bc * bco, -bc * bo, -bs};
    auto ecef = [&](const double ned[3]) { return beforeNorth * ned[0] + beforeEast * ned[1] + beforeDown * ned[2]; };
    dmg::GroundStrike strike;
    // Relative impact velocity against the moving carrier deck/structure (or stationary terrain).
    strike.velocity = ecef(before.velocityNedMs) - surfaceVel;
    strike.normal = normal;
    const sim::EnergyOnBoard aboard = model.energy();
    const double impactMass = captured ? incoming.massKg : aboard.massKg;
    strike.massKg = std::isfinite(impactMass) ? impactMass : 0.0;
    // Fuel describes what remains when this native strike is applied. Fuel
    // already consumed/leaked during contact cannot burn a second time.
    strike.fuelKg = std::isfinite(aboard.fuelKg) ? std::max(aboard.fuelKg, 0.0) : 0.0;
    // a store that was released ends where it strikes (World removes it): nothing of it burns on. A tank's fuel is
    // stored in its axial fuel pointmasses (hangar's storemodels.py: 3 compartments for tanks, 0 for cargo/pods).
    const bool stays = e.info.role != ms::Role::Weapon;
    if (!stays) {
        int fuelCompartments = -1;
        for (const auto& kv : model.properties("fsim/store")) {
            if (kv.first == "fuel-compartments" && std::isfinite(kv.second)) {
                fuelCompartments = std::max(0, static_cast<int>(std::lround(kv.second)));
                break;
            }
        }
        if (fuelCompartments >= 0) {
            double fuelKg = 0.0;
            for (int c = 0; c < fuelCompartments; ++c) {
                const std::string prop = c == 0 ? "inertia/pointmass-weight-lbs"
                                                : ("inertia/pointmass-weight-lbs[" + std::to_string(c) + "]");
                if (const auto p = model.property(prop); p.valid()) fuelKg += std::max(p.get() * kLbsToKg, 0.0);
            }
            strike.fuelKg = fuelKg;
        } else {
            for (const auto& kv : model.properties("inertia")) {
                if (kv.first == "pointmass-weight-lbs" && std::isfinite(kv.second)) {
                    strike.fuelKg = std::max(kv.second * kLbsToKg, 0.0);
                    break;
                }
            }
        }
    }
    if (isCarrierSteel) {
        // HY-100 / HSLA-100 armored naval steel flight deck & superstructure: rigid hard-surface crush & metallic sparks.
        strike.surface = dmg::SurfaceKind::Rock;
    } else if (destructionMode_ == DestructionModeV1::LightweightDebris) {
        strike.surface = detectImpactSurface(after, &normal);
    }
    dmg::StrikeOutcome o = dmg::groundStrike(strike);
    const dmg::V3 worldAfter = o.after + surfaceVel;
    const dmg::ImpactRegime impactRegime =
        (stays && e.info.role == ms::Role::Aircraft && (destructionMode_ == DestructionModeV1::LightweightDebris || isCarrierSteel))
            ? dmg::classifyImpactRegime(o, strike.massKg)
            : dmg::ImpactRegime::HighEnergyBreakup;
    if (stays && e.info.role == ms::Role::Aircraft && destructionMode_ == DestructionModeV1::LightweightDebris) {
        if (impactRegime == dmg::ImpactRegime::DeformOnly) {
            // Low-speed / low-momentum crash: airframe crumples plastically without igniting fuel or exploding.
            o.fireballKg = 0.0;
            o.poolKg = 0.0;
            o.poolKgS = 0.0;
        } else if (impactRegime == dmg::ImpactRegime::HeavyDeformOrLocalFire) {
            // Medium-energy impact: heavy deformation + localized post-crash fire on dry ground/deck, no shock fireball.
            o.fireballKg = 0.0;
            if (o.surface == dmg::SurfaceKind::Water) {
                o.poolKg = 0.0;
                o.poolKgS = 0.0;
            } else {
                // Carrier JP-5 (MIL-DTL-5624, 60 deg C flashpoint) ignites on ruptured spray/hot turbine >= 22 m/s.
                const double localOnsetMs = isCarrierSteel ? 22.0 : 20.0;
                const double tLocal = std::clamp((o.severityMs - localOnsetMs) / 12.0, 0.0, 1.0);
                const double localShare = tLocal * tLocal * (3.0 - 2.0 * tLocal);
                o.poolKg *= localShare;
                o.poolKgS *= localShare;
            }
        }
    }
    const auto afScaleIt = airframes_.find(e.info.aircraft);
    const AirframeScale impactScale = computeAirframeScale(
        e.damage ? &e.damage->airframe() : (afScaleIt != airframes_.end() ? afScaleIt->second.get() : nullptr),
        model, strike.massKg);

    // its sections against the strike's load, as against a flight's: what an accelerometer read through the crush, in
    // its body axes as it struck - a root that cannot hold its section against that fails, and the section goes on
    // with what the strike left it (the wreck itself is stopped where it lies)
    int broke = 0;
    if (o.normalMs > 0.0 && e.info.role == ms::Role::Aircraft && ensureDamage(e)) {
        const double* R = before.rotationBodyToEcef; // (row-major, columns the body axes: its transpose turns ECEF to body)
        const dmg::V3 f = o.specificForce;
        dmg::Flight flight;
        flight.specificForceMs2 = {R[0] * f.x + R[3] * f.y + R[6] * f.z, R[1] * f.x + R[4] * f.y + R[7] * f.z, R[2] * f.x + R[5] * f.y + R[8] * f.z};
        flight.rateRadS = v3(before.angularRateBodyRadS);
        flight.tankKg.resize(e.damageReads.tanks.size());
        for (std::size_t t = 0; t < e.damageReads.tanks.size(); ++t) flight.tankKg[t] = e.damageReads.tanks[t].get() * kLbsToKg;
        // (thrown from where it lies, a little clear of the surface, as it flew in but with the post-strike world velocity)
        sim::VehicleState thrown = before;
        const double clear = 0.5 * o.crushM;
        for (int k = 0; k < 3; ++k) thrown.positionEcef[k] = (&impactPosEcef.x)[k] + (&normal.x)[k] * clear;
        thrown.latitudeRad = after.latitudeRad, thrown.longitudeRad = after.longitudeRad;
        thrown.velocityNedMs[0] = dmg::dot(worldAfter, north), thrown.velocityNedMs[1] = dmg::dot(worldAfter, east), thrown.velocityNedMs[2] = dmg::dot(worldAfter, down);
        // launchPiece consumes body velocity. Keep every representation of
        // this same post-impact vector consistent; retaining the incoming
        // body velocity discards the native rebound and immediately drives
        // detached pieces back into the terrain or carrier deck.
        for (int k = 0; k < 3; ++k)
            thrown.velocityBodyMs[k] = R[k] * worldAfter.x + R[3 + k] * worldAfter.y + R[6 + k] * worldAfter.z;
        thrown.airspeedTrueMs = dmg::length(worldAfter);
        for (const auto& c : e.damage->loads(flight)) {
            separated(e, c.section, &thrown);
            ++broke;
        }
    }

    const char* impactSurfaceName = isCarrierSteel ? "carrier"
                                                   : (o.surface == dmg::SurfaceKind::Water ? "water" : "ground");
    ipc::EngagementEvent ev = engagementEvent(e, ipc::EngagementKind::Impact, impactSurfaceName);
    for (int k = 0; k < 3; ++k) {
        ev.positionEcef[k] = (&impactPosEcef.x)[k];
        ev.velocityEcef[k] = (&strike.velocity.x)[k];
        ev.normalEcef[k] = (&normal.x)[k];
    }
    ev.massKg = strike.massKg;
    ev.energyJ = o.energyJ;
    ev.angleRad = o.angleRad;
    ev.loadG = o.decelMs2 / kG;
    ev.index = static_cast<std::uint32_t>(broke);
    ev.amountKg = o.fireballKg;
    ev.rateKgS = stays ? std::min(o.poolKgS, dmg::kBurnMostKgS) : 0.0;
    engage(ev);
    LOG_INFO("session") << e.info.name << " struck the " << impactSurfaceName
                        << " at " << o.speedMs << " m/s, " << o.angleRad * 57.29577951308232
                        << " deg below it: " << ev.loadG << " g across it, " << broke << " section(s) broke off, " << o.fireballKg
                        << " kg of fuel burnt at once, " << o.poolKg << " kg burns on";

    if (isCarrierSteel && hitCarrierId != effects::kNoCarrier && carriers_) {
        // Foul flight deck immediately activates LSO wave-off lights for recovering aircraft.
        carriers_->setFoulDeck(hitCarrierId, true);
    }

    if (stays && e.info.role == ms::Role::Aircraft) {
        const bool lw = (destructionMode_ == DestructionModeV1::LightweightDebris);
        const bool hadEngineFire = e.destruction.engineFireActive;
        dmg::applyGroundOrWaterDestruction(e.destruction, o, strike.fuelKg, lw, strike.massKg);
        if (o.surface == dmg::SurfaceKind::Water && hadEngineFire && !e.engineFireComponent.empty()) {
            engage(engagementEvent(e, ipc::EngagementKind::Fire, e.engineFireComponent));
        }
        // Populate directional per-section plastic deformation weighting from impact attitude (pitch/bank)
        // so nose-down strikes crush the nose heavily and banked strikes bend the low wing.
        if ((lw || isCarrierSteel) && !e.destruction.hullRetired) {
            const double pitchDown = std::clamp(-before.eulerRad[1] / 0.55, 0.0, 1.0);
            const double bank = std::clamp(before.eulerRad[0] / 0.65, -1.0, 1.0);
            const double baseD = std::clamp(e.destruction.overallDamage, 0.25, 0.95);
            if (e.destruction.sectionCount < 5) e.destruction.sectionCount = 5;
            e.destruction.sectionDamage[0] = std::clamp(baseD * (0.85 + 0.45 * pitchDown), 0.20, 1.0); // nose
            e.destruction.sectionDamage[1] = std::clamp(baseD * 0.95, 0.20, 1.0);                      // centre
            e.destruction.sectionDamage[2] = std::clamp(baseD * (0.72 + 0.45 * std::max(-bank, 0.0)), 0.15, 1.0); // left wing
            e.destruction.sectionDamage[3] = std::clamp(baseD * (0.72 + 0.45 * std::max(bank, 0.0)), 0.15, 1.0);  // right wing
            e.destruction.sectionDamage[4] = std::clamp(baseD * (0.60 + 0.30 * (1.0 - pitchDown)), 0.12, 1.0);    // tail
        }
        if (lw) {
            // B-54 fuel conservation: deduct immediate fireball fuel from actual JSBSim tanks now;
            // residual pool fuel burns down step-by-step in stepWreckSlidesAndFuel().
            if (o.fireballKg > 0.0 && ensureDamage(e)) {
                double rem = o.fireballKg;
                for (auto& tankProp : e.damageReads.tanks) {
                    if (!(rem > 0.0) || !tankProp.valid()) continue;
                    const double curKg = std::max(0.0, tankProp.get() * kLbsToKg);
                    const double take = std::min(curKg, rem);
                    tankProp.set((curKg - take) / kLbsToKg);
                    rem -= take;
                }
            }
            // High-energy shallow ground/deck crash: shear off one wing cleanly if no other airframe section already separated!
            if (impactRegime >= dmg::ImpactRegime::HeavyDeformOrLocalFire &&
                e.destruction.groundSliding && o.surface != dmg::SurfaceKind::Water && o.speedMs > 95.0 && ensureDamage(e)) {
                bool anySeparated = false;
                for (const auto& s : e.damage->sections())
                    if (s.separated) { anySeparated = true; break; }
                const int lwIdx = anySeparated ? -1 : e.damage->airframe().section("left wing");
                if (lwIdx >= 0 && static_cast<std::size_t>(lwIdx) < e.damage->sections().size() &&
                    !e.damage->sections()[static_cast<std::size_t>(lwIdx)].separated) {
                    if (e.damage->separate(lwIdx)) {
                        sim::VehicleState wingSrc = after;
                        const double* R = wingSrc.rotationBodyToEcef;
                        for (int k = 0; k < 3; ++k)
                            wingSrc.velocityBodyMs[k] = R[k] * worldAfter.x + R[3 + k] * worldAfter.y + R[6 + k] * worldAfter.z;
                        wingSrc.airspeedTrueMs = dmg::length(worldAfter);
                        separated(e, lwIdx, &wingSrc);
                        if (static_cast<std::size_t>(lwIdx) < e.destruction.sectionDamage.size())
                            e.destruction.sectionDamage[static_cast<std::size_t>(lwIdx)] = 1.0;
                    }
                }
            }
        }
        // Snapshot live carrier state once for deck-coupled wreck, debris, and scorch attachment.
        effects::CarrierState hitCarrierState{};
        const bool hasHitCarrierState =
            isCarrierSteel && hitCarrierId != effects::kNoCarrier && carriers_ &&
            carriers_->carrierState(hitCarrierId, hitCarrierState);

        // Moving 6-DOF carrier deck wreck coupling (both sliding AND resting crumpled hulls stay welded to the moving carrier!)
        if (!e.destruction.hullRetired && onCarrierDeck && hasHitCarrierState) {
            const auto& cs = hitCarrierState;
            const dmg::V3 tangVelRel = o.after - normal * dmg::dot(o.after, normal);
            const double relPosEcef[3] = {
                impactPosEcef.x - cs.positionEcef[0],
                impactPosEcef.y - cs.positionEcef[1],
                impactPosEcef.z - cs.positionEcef[2]
            };
            double localPos[3] = {};
            effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, relPosEcef, localPos);

            // Clamp stern-ramp carry-through or deck-level island strikes cleanly onto the flight deck outside island boxes.
            const double halfLen = std::max(0.5 * cs.geometry.lengthM - 2.0, 10.0);
            localPos[0] = std::clamp(localPos[0], -halfLen + 1.5, halfLen - 1.5);
            double yPort = -25.0, yStbd = 25.0;
            if (cs.geometry.deckEdgesAtX(localPos[0], yPort, yStbd)) {
                localPos[1] = std::clamp(localPos[1], yPort + 1.5, yStbd - 1.5);
            }
            const double deckZ = -cs.geometry.deckSurfaceHeightLocalM(localPos[0], localPos[1]);
            const double bellyClearM = std::max(impactScale.minBellyCgM, 0.35);
            std::array<effects::CarrierGeometry::CollisionBox, 4> islBoxes{};
            const std::size_t nIsl = cs.geometry.islandCollisionBoxes(islBoxes);
            const double islPad = std::clamp(impactScale.sizeScale * 1.8, 1.0, 3.5);
            for (std::size_t bi = 0; bi < nIsl; ++bi) {
                const auto& b = islBoxes[bi];
                if (deckZ - 0.5 < b.zMin || deckZ - 0.5 > b.zMax) continue;
                if (localPos[0] >= b.xMin - islPad && localPos[0] <= b.xMax + islPad &&
                    localPos[1] >= b.yMin - islPad && localPos[1] <= b.yMax + islPad) {
                    localPos[1] = b.yMin - islPad;
                }
            }
            localPos[2] = deckZ - bellyClearM;

            const double tangRelArr[3] = {tangVelRel.x, tangVelRel.y, tangVelRel.z};
            double localVel[3] = {};
            effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, tangRelArr, localVel);
            if (carrierOverride && carrierOverride->partKind == 3u && localVel[0] < 6.0) {
                // Ramp lip strike carrying onto deck retains forward slide momentum along deck plane.
                double inRelArr[3] = {strike.velocity.x, strike.velocity.y, strike.velocity.z};
                double inLoc[3] = {};
                effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, inRelArr, inLoc);
                localVel[0] = std::max(localVel[0], std::clamp(inLoc[0] * 0.55, 8.0, 55.0));
                localVel[1] = std::clamp(inLoc[1] * 0.55, -25.0, 25.0);
            }
            localVel[2] = 0.0;

            // Ship-local body orientation: R_body_to_ship = R_ship_to_ecef^T * R_body_to_ecef
            const double* Rs = cs.rotationShipToEcef;
            const double* Rb = after.rotationBodyToEcef;
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    e.wreckShipLocalRot[r * 3 + c] =
                        Rs[0 * 3 + r] * Rb[0 * 3 + c] +
                        Rs[1 * 3 + r] * Rb[1 * 3 + c] +
                        Rs[2 * 3 + r] * Rb[2 * 3 + c];
                }
            }
            double snappedEcef[3] = {};
            effects::carrier_math::shipLocalToEcef(cs, localPos, snappedEcef);
            e.wreckCarrierId = hitCarrierId;
            e.wreckOnCarrierDeck = true;
            e.wreckPlungedOverboard = false;
            std::copy_n(localPos, 3, e.wreckShipLocalPosM);
            std::copy_n(localVel, 3, e.wreckShipLocalVelMs);
            e.slidePoseActive = true;
            e.slideWreckBodyId = 0;
            e.slideState = after;
            e.slideMinBellyCgM = bellyClearM;
            e.slideSizeScale = impactScale.sizeScale;
            e.slideMassKg = std::max(strike.massKg, 0.02);
            const dmg::V3 liveWorldVel = tangVelRel + surfaceVel;
            for (int k = 0; k < 3; ++k) {
                e.slidePositionEcef[k] = snappedEcef[k];
                e.slideVelocityEcef[k] = (&liveWorldVel.x)[k];
                e.slideNormalEcef[k] = (&normal.x)[k];
                e.slideState.positionEcef[k] = snappedEcef[k];
            }
            e.slideState.fuelKg = std::max(0.0, strike.fuelKg - o.fireballKg);
            e.slideSparkAccumS = 0.0;
            e.destruction.groundSliding = (std::hypot(localVel[0], localVel[1]) > 1.5);
            e.destruction.slideSpeedMs = std::hypot(localVel[0], localVel[1]);
        } else if (!e.destruction.hullRetired && isCarrierSteel && !onCarrierDeck) {
            // Hull-side / lower transom / high-mast carrier strike rebounding off the ship into open air:
            // NEVER freeze in mid-air — hand off to Jolt 6-DOF ballistic plunge into ocean splash & fire quench!
            const dmg::V3 reboundVel = worldAfter;
            e.wreckCarrierId = effects::kNoCarrier;
            e.wreckOnCarrierDeck = false;
            e.wreckPlungedOverboard = true;
            e.destruction.groundSliding = true;
            e.destruction.slideSpeedMs = dmg::length(reboundVel);
            e.slidePoseActive = true;
            e.slideState = after;
            e.slideMinBellyCgM = impactScale.minBellyCgM;
            e.slideSizeScale = impactScale.sizeScale;
            e.slideMassKg = std::max(strike.massKg, 0.02);
            for (int k = 0; k < 3; ++k) {
                e.slidePositionEcef[k] = after.positionEcef[k];
                e.slideVelocityEcef[k] = (&reboundVel.x)[k];
                e.slideNormalEcef[k] = (&normal.x)[k];
            }
            GroundWreckSpawn gws;
            gws.ownerVehicleId = e.info.id;
            std::copy_n(after.positionEcef, 3, gws.positionEcef);
            gws.velocityEcef[0] = reboundVel.x; gws.velocityEcef[1] = reboundVel.y; gws.velocityEcef[2] = reboundVel.z;
            gws.normalEcef[0] = normal.x; gws.normalEcef[1] = normal.y; gws.normalEcef[2] = normal.z;
            std::copy_n(after.rotationBodyToEcef, 9, gws.rotationBodyToEcef);
            gws.halfExtentsM[0] = impactScale.wreckHalfM[0];
            gws.halfExtentsM[1] = impactScale.wreckHalfM[1];
            gws.halfExtentsM[2] = impactScale.wreckHalfM[2];
            gws.massKg = std::max(strike.massKg, 0.02);
            gws.bankKickDeg = 28.0;
            gws.surface = ms::damage::SurfaceKind::Water;
            e.slideWreckBodyId = debrisField_.spawnGroundWreck(gws, baseGround_.get(), debrisRng_);
            e.slideState.fuelKg = std::max(0.0, strike.fuelKg - o.fireballKg);
            e.slideSparkAccumS = 0.0;
        } else if (lw && e.destruction.groundSliding) {
            // B-54 post-impact belly slide along static terrain driven by real JoltPhysics 5.3 6-DOF rigid body!
            const dmg::V3 tangVel = o.after - normal * dmg::dot(o.after, normal);
            e.slidePoseActive = true;
            e.slideState = after;
            e.slideMinBellyCgM = impactScale.minBellyCgM;
            e.slideSizeScale = impactScale.sizeScale;
            e.slideMassKg = std::max(strike.massKg, 0.02);
            for (int k = 0; k < 3; ++k) {
                e.slidePositionEcef[k] = after.positionEcef[k];
                e.slideVelocityEcef[k] = (&tangVel.x)[k];
                e.slideNormalEcef[k] = (&normal.x)[k];
            }
            GroundWreckSpawn gws;
            gws.ownerVehicleId = e.info.id;
            std::copy_n(after.positionEcef, 3, gws.positionEcef);
            gws.velocityEcef[0] = tangVel.x; gws.velocityEcef[1] = tangVel.y; gws.velocityEcef[2] = tangVel.z;
            gws.normalEcef[0] = normal.x; gws.normalEcef[1] = normal.y; gws.normalEcef[2] = normal.z;
            std::copy_n(after.rotationBodyToEcef, 9, gws.rotationBodyToEcef);
            gws.halfExtentsM[0] = impactScale.wreckHalfM[0];
            gws.halfExtentsM[1] = impactScale.wreckHalfM[1];
            gws.halfExtentsM[2] = impactScale.wreckHalfM[2];
            gws.massKg = std::max(strike.massKg, 0.02);
            gws.bankKickDeg = 19.0;
            gws.surface = o.surface;
            e.slideWreckBodyId = debrisField_.spawnGroundWreck(gws, baseGround_.get(), debrisRng_);
            dmg::V3 liveVel = tangVel;
            if (e.slideWreckBodyId != 0) {
                double wp[3], wv[3], wr[9], we[3];
                if (debrisField_.queryGroundWreck(e.slideWreckBodyId, wp, wv, wr, we)) {
                    std::copy_n(wp, 3, e.slidePositionEcef);
                    std::copy_n(wp, 3, e.slideState.positionEcef);
                    std::copy_n(wv, 3, e.slideVelocityEcef);
                    std::copy_n(wr, 9, e.slideState.rotationBodyToEcef);
                    std::copy_n(we, 3, e.slideState.eulerRad);
                    liveVel = v3(wv);
                }
            }
            e.slideState.velocityNedMs[0] = dmg::dot(liveVel, north);
            e.slideState.velocityNedMs[1] = dmg::dot(liveVel, east);
            e.slideState.velocityNedMs[2] = dmg::dot(liveVel, down);
            const dmg::V3 bodyVel = unrotate(e.slideState, liveVel);
            e.slideState.velocityBodyMs[0] = bodyVel.x;
            e.slideState.velocityBodyMs[1] = bodyVel.y;
            e.slideState.velocityBodyMs[2] = bodyVel.z;
            e.slideState.airspeedTrueMs = dmg::length(liveVel);
            e.slideState.fuelKg = std::max(0.0, strike.fuelKg - o.fireballKg);
            e.slideSparkAccumS = 0.0;
        }
        // B-55 debris & water-splash cloud.
        if (o.normalMs > 2.0) {
            ImpactCloudSpawn cloud;
            cloud.ownerVehicleId = e.info.id;
            for (int k = 0; k < 3; ++k) {
                cloud.positionEcef[k] = (&impactPosEcef.x)[k];
                cloud.afterVelocityEcef[k] = (&worldAfter.x)[k];
                cloud.incomingVelocityEcef[k] = (&strike.velocity.x)[k];
                cloud.normalEcef[k] = (&normal.x)[k];
            }
            std::copy_n(after.rotationBodyToEcef, 9, cloud.rotationBodyToEcef);
            cloud.massKg = strike.massKg;
            cloud.fireballKg = o.fireballKg;
            cloud.poolKg = o.poolKg;
            cloud.sizeScale = impactScale.sizeScale;
            cloud.massScale = impactScale.massScale;
            cloud.availableSectionsMask = impactScale.availableSectionsMask;
            cloud.hasSectionOffsets = impactScale.hasSectionOffsets;
            cloud.hasSectionHalfExtents = impactScale.hasSectionHalfExtents;
            for (int si = 0; si < 5; ++si) {
                for (int k = 0; k < 3; ++k) {
                    cloud.sectionOffsetsBodyM[si][k] = impactScale.sectionOffsets[si][k];
                    cloud.sectionHalfExtentsM[si][k] = impactScale.sectionHalfExtents[si][k];
                }
            }
            cloud.surface = o.surface;
            cloud.carrier = hasHitCarrierState ? &hitCarrierState : nullptr;
            cloud.isSteelDeck = isCarrierSteel;
            cloud.hullDisintegrated = e.destruction.hullRetired;
            cloud.deformOnly = (impactRegime == dmg::ImpactRegime::DeformOnly);
            if (e.damage) {
                const auto& secs = e.damage->airframe().sections;
                const auto& stSecs = e.damage->sections();
                for (std::size_t si = 0; si < secs.size() && si < stSecs.size(); ++si) {
                    if (!stSecs[si].separated) continue;
                    if (secs[si].name == "nose") cloud.alreadySeparatedMask |= (1u << 0);
                    else if (secs[si].name == "centre") cloud.alreadySeparatedMask |= (1u << 1);
                    else if (secs[si].name == "left wing") cloud.alreadySeparatedMask |= (1u << 2);
                    else if (secs[si].name == "right wing") cloud.alreadySeparatedMask |= (1u << 3);
                    else if (secs[si].name == "tail") cloud.alreadySeparatedMask |= (1u << 4);
                }
            }
            debrisField_.spawnImpactCloud(cloud, debrisRng_);
        }
        // Aluminum-on-HY100-steel carrier impact sparks & high-energy impact shock flash for GPU VFX & .vfx sidecar.
        if (isCarrierSteel && o.normalMs > 4.0) {
            ipc::CombatVfxEventWireV1 spEv{};
            spEv.positionEcef[0] = impactPosEcef.x;
            spEv.positionEcef[1] = impactPosEcef.y;
            spEv.positionEcef[2] = impactPosEcef.z;
            spEv.velocityEcef[0] = worldAfter.x;
            spEv.velocityEcef[1] = worldAfter.y;
            spEv.velocityEcef[2] = worldAfter.z;
            spEv.dirEcef[0] = static_cast<float>(normal.x);
            spEv.dirEcef[1] = static_cast<float>(normal.y);
            spEv.dirEcef[2] = static_cast<float>(normal.z);
            spEv.magnitude = static_cast<float>(std::max(o.energyJ, 5000.0));
            spEv.param = static_cast<float>(o.speedMs);
            spEv.sourceVehicleId = e.info.id;
            spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
            spEv.flags = ipc::kScrapeFlagMidairCollision;
            pushCombatVfxEvent(spEv);

            if (o.fireballKg > 0.5 || o.normalMs >= 25.0) {
                ipc::CombatVfxEventWireV1 shock{};
                std::copy_n(spEv.positionEcef, 3, shock.positionEcef);
                std::copy_n(spEv.velocityEcef, 3, shock.velocityEcef);
                shock.dirEcef[0] = static_cast<float>(normal.x);
                shock.dirEcef[1] = static_cast<float>(normal.y);
                shock.dirEcef[2] = static_cast<float>(normal.z);
                const double tntEq = std::clamp(o.energyJ / 4.184e6 * 0.12 + o.fireballKg * 0.06, 3.0, 55.0);
                shock.magnitude = static_cast<float>(tntEq);
                shock.param = static_cast<float>(std::clamp(std::cbrt(tntEq) * 8.0, 10.0, 85.0));
                shock.sourceVehicleId = e.info.id;
                shock.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::DetonationShockwave);
                pushCombatVfxEvent(shock);
            }
        }
    }

    // its fuel's fire: the mist's fireball, moving as what left the strike does, and what burns on where it lies - from
    // a tank of its own where its damage data names one (the viewer hangs the flame there)
    const bool waterShattered = (destructionMode_ == DestructionModeV1::LightweightDebris && o.surface == dmg::SurfaceKind::Water &&
                                 e.destruction.hullRetired);
    if (o.fireballKg > 0.0 || ev.rateKgS > 0.0) {
        std::string component = "fuel";
        if (e.damage) {
            for (const auto& c : e.damage->airframe().components)
                if (c.kind == "fuel" && (c.section < 0 || !e.damage->sections()[static_cast<std::size_t>(c.section)].separated)) {
                    component = c.name;
                    break;
                }
        } else if (e.info.type.rfind("debris:", 0) == 0) {
            // a piece (debris:<aircraft>:<section>:<offset>): a tank of its section, as its aircraft's damage data has it
            const auto second = e.info.type.find(':', 7);
            const auto third = second == std::string::npos ? second : e.info.type.find(':', second + 1);
            const auto af = second == std::string::npos ? airframes_.end() : airframes_.find(e.info.type.substr(7, second - 7));
            if (af != airframes_.end() && third != std::string::npos) {
                const std::string section = e.info.type.substr(second + 1, third - second - 1);
                for (const auto& c : af->second->components)
                    if (c.kind == "fuel" && c.section >= 0 && af->second->sections[static_cast<std::size_t>(c.section)].name == section) {
                        component = c.name;
                        break;
                    }
            }
        }
        ipc::EngagementEvent fire = engagementEvent(e, ipc::EngagementKind::Fire, component);
        const bool steepLandDisintegrated = (destructionMode_ == DestructionModeV1::LightweightDebris &&
                                             o.surface != dmg::SurfaceKind::Water && e.destruction.hullRetired);
        for (int k = 0; k < 3; ++k) {
            fire.positionEcef[k] = (&impactPosEcef.x)[k];
            fire.velocityEcef[k] = waterShattered ? ((&worldAfter.x)[k] * 0.18)
                                                  : (steepLandDisintegrated ? ((&o.after.x)[k] * 0.40 + (&surfaceVel.x)[k])
                                                                            : (&worldAfter.x)[k]);
            fire.normalEcef[k] = (&normal.x)[k]; // (on the ground/deck: the viewer's fireball a hemisphere, rolling on along it)
        }
        // High-speed ocean crash produces a brief, water-quenched localized fuel flash scaled to aircraft mass
        // rising inside the towering white water spire — unmistakably calmer than a terrestrial crash fireball!
        const double maxWaterFlashKg = std::clamp(5.5 * impactScale.massScale, 0.4, 22.0);
        fire.amountKg = waterShattered ? std::min(o.fireballKg * 0.015, maxWaterFlashKg) : o.fireballKg;
        fire.rateKgS = waterShattered ? 0.0 : ev.rateKgS;
        fire.massKg = fire.rateKgS;
        engage(fire);
        if (fire.rateKgS > 0.0) {
            e.wreckFireName = component;
            e.wreckFireUntilS = simTime_ + o.poolKg / fire.rateKgS;
        }
    }
}

void World::engage(const ipc::EngagementEvent& event) {
    engagement_.push_back(event);
    if (publisher_) publisher_->publishEvent(event); // (a live viewer draws it as it happens)
    // (recorded as it happens: the reader gives it to the frame that follows - G7)
    if (recorder_.isOpen()) recorder_.writeEvent(event);
    if (event.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && event.amountKg > 0.0) {
        ipc::CombatVfxEventWireV1 sw{};
        sw.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::DetonationShockwave);
        sw.sourceVehicleId = event.slot;
        for (int k = 0; k < 3; ++k) {
            sw.positionEcef[k] = event.positionEcef[k];
            sw.velocityEcef[k] = event.velocityEcef[k];
        }
        sw.magnitude = static_cast<float>(event.amountKg);
        sw.param = static_cast<float>(std::clamp(14.0 * std::cbrt(event.amountKg), 12.0, 95.0));
        pushCombatVfxEvent(sw);
    }
}

std::vector<ipc::EngagementEvent> World::takeEngagementEvents() {
    std::vector<ipc::EngagementEvent> out;
    out.swap(engagement_);
    return out;
}

std::optional<std::uint32_t> World::vehicleStreamSlot(std::uint32_t id) const noexcept {
    const auto* e=entry(id);
    if(!e || !e->info.alive)return std::nullopt;
    return static_cast<std::uint32_t>(e->slot);
}

const ms::damage::VehicleDamage* World::damage(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->damage.get() : nullptr;
}

const ms::damage::VehicleDestructionState* World::destructionState(std::uint32_t id) const noexcept {
    if (const Entry* e = entry(id)) return &e->destruction;
    const auto it = retiredDestruction_.find(id);
    return it != retiredDestruction_.end() ? &it->second.state : nullptr;
}

ms::damage::V3 World::terrainNormalAt(double latRad, double lonRad) const noexcept {
    const double sl = std::sin(latRad), cl = std::cos(latRad), so = std::sin(lonRad), co = std::cos(lonRad);
    const ms::damage::V3 north{-sl * co, -sl * so, cl};
    const ms::damage::V3 east{-so, co, 0.0};
    const ms::damage::V3 up{cl * co, cl * so, sl};
    if (ground_ && std::isfinite(ground_->resolutionM())) {
        const double h = std::clamp(ground_->resolutionM(), 5.0, 60.0);
        const double dn = h / 6371000.0;
        const double de = h / (6371000.0 * std::max(cl, 1e-6));
        const double slopeN = (ground_->pointHeightAboveEllipsoidM(latRad + dn, lonRad) -
                               ground_->pointHeightAboveEllipsoidM(latRad - dn, lonRad)) /
                              (2.0 * h);
        const double slopeE = (ground_->pointHeightAboveEllipsoidM(latRad, lonRad + de) -
                               ground_->pointHeightAboveEllipsoidM(latRad, lonRad - de)) /
                              (2.0 * h);
        if (std::isfinite(slopeN) && std::isfinite(slopeE)) {
            const ms::damage::V3 n = ms::damage::normalized(north * (-slopeN) + east * (-slopeE) + up);
            if (ms::damage::length(n) > 0.5) return n;
        }
    }
    return up;
}

ms::damage::SurfaceKind World::detectImpactSurfaceAt(double latRad, double lonRad,
                                                     const ms::damage::V3* normalEcef) const noexcept {
    if (impactSurfaceOverride_) return *impactSurfaceOverride_;
    double groundH = 0.0;
    bool haveGround = false;
    if (ground_) {
        // Terrain DEM stores WGS-84 ellipsoidal height (not EGM96 MSL); open-ocean tiles sit at <= 0.25 m.
        groundH = ground_->pointHeightAboveEllipsoidM(latRad, lonRad);
        haveGround = std::isfinite(groundH);
        if (terrain_ && haveGround && groundH <= 0.25) return ms::damage::SurfaceKind::Water;
    }
    const double sl = std::sin(latRad), cl = std::cos(latRad);
    const double so = std::sin(lonRad), co = std::cos(lonRad);
    const ms::damage::V3 up{cl * co, cl * so, sl};
    const ms::damage::V3 n = (normalEcef && ms::damage::length(*normalEcef) > 0.5)
                                 ? ms::damage::normalized(*normalEcef)
                                 : terrainNormalAt(latRad, lonRad);
    const double cosSlope = std::clamp(ms::damage::dot(n, up), 0.0, 1.0);
    // Steep mountain faces (>= 22 deg) and alpine ridges (>= 1800 m ellipsoid and >= 12 deg) are exposed rock.
    if (cosSlope <= 0.92718385 || (haveGround && groundH >= 1800.0 && cosSlope <= 0.9781476)) {
        return ms::damage::SurfaceKind::Rock;
    }
    return ms::damage::SurfaceKind::Soil;
}

ms::damage::SurfaceKind World::detectImpactSurface(const sim::VehicleState& state,
                                                   const ms::damage::V3* normalEcef) const noexcept {
    return detectImpactSurfaceAt(state.latitudeRad, state.longitudeRad, normalEcef);
}

void World::evaluateUnsectionedDetonationTargets(const Detonation& d, const ms::damage::Warhead& warhead,
                                                 const ms::damage::V3& burstAt,
                                                 const std::vector<sim::VehicleState>& states,
                                                 const Entry* weapon, std::vector<ipc::EngagementEvent>& out) {
    // 1. Native ground air-defense batteries (active in all destruction modes).
    for (std::size_t slot = 0; slot < states.size() && slot < entries_.size(); ++slot) {
        Entry* e = entries_[slot].get();
        if (!e || !e->info.alive || e == weapon || e->info.role != ms::Role::Aircraft) continue;
        auto* surf = dynamic_cast<sim::SurfaceUnitModel*>(&pool_->vehicle(slot));
        if (!surf) continue;

        const sim::VehicleState& s = states[slot];
        const auto& sp = surf->spec();
        const ms::damage::V3 relEcef = burstAt - v3(s.positionEcef);
        // Transform burst offset into ground site body frame for exact OBB distance.
        const double* R = s.rotationBodyToEcef;
        const double bx = R[0] * relEcef.x + R[3] * relEcef.y + R[6] * relEcef.z;
        const double by = R[1] * relEcef.x + R[4] * relEcef.y + R[7] * relEcef.z;
        const double bz = R[2] * relEcef.x + R[5] * relEcef.y + R[8] * relEcef.z;
        const double halfL = 0.5 * sp.lengthM;
        const double halfB = 0.5 * sp.beamM;
        const double halfH = 0.5 * sp.heightM;
        const double cx = std::clamp(bx, -halfL, halfL);
        const double cy = std::clamp(by, -halfB, halfB);
        const double cz = std::clamp(bz, -halfH, halfH);
        const double obbDistM = std::sqrt((bx - cx) * (bx - cx) + (by - cy) * (by - cy) + (bz - cz) * (bz - cz));
        const double reachM = std::max(kDamageReachM, sp.lengthM * 0.75 + 120.0);
        if (!std::isfinite(obbDistM) || obbDistM > reachM) continue;

        // Full 5-layer U.S. Standard Atmosphere 1976 / ICAO Doc 7488 anchored to live sea-level T/P
        // (0-11 km -6.5 K/km, 11-20 km isothermal, 20-32 km +1.0 K/km, 32-47 km +2.8 K/km).
        const double alt = std::clamp(std::isfinite(s.altitudeMslM) ? s.altitudeMslM : 0.0, 0.0, 47000.0);
        const double t0 = (std::isfinite(environment_.temperatureSeaLevelK) && environment_.temperatureSeaLevelK > 180.0 &&
                           environment_.temperatureSeaLevelK < 340.0)
                              ? environment_.temperatureSeaLevelK
                              : 288.15;
        const double p0 = (std::isfinite(environment_.pressureSeaLevelPa) && environment_.pressureSeaLevelPa > 50000.0 &&
                           environment_.pressureSeaLevelPa < 120000.0)
                              ? environment_.pressureSeaLevelPa
                              : 101325.0;
        auto isa5At = [](double h, double tSlIn, double pSlIn, double& tOut, double& pOut) noexcept {
            constexpr double kG = 9.80665;
            constexpr double kR = 287.05287;
            auto layer = [](double h0, double h1, double ti, double pi, double lapse, double& to, double& po) noexcept {
                const double dh = std::max(0.0, h1 - h0);
                if (std::abs(lapse) < 1e-9) {
                    to = ti;
                    po = pi * std::exp(-kG * dh / (kR * std::max(ti, 150.0)));
                } else {
                    to = std::max(150.0, ti + lapse * dh);
                    po = pi * std::pow(to / std::max(ti, 150.0), -kG / (lapse * kR));
                }
            };
            double tc = std::max(180.0, tSlIn);
            double pc = pSlIn;
            if (h <= 11000.0) {
                layer(0.0, h, tc, pc, -0.0065, tc, pc);
            } else {
                layer(0.0, 11000.0, tc, pc, -0.0065, tc, pc);
                if (h <= 20000.0) {
                    layer(11000.0, h, tc, pc, 0.0, tc, pc);
                } else {
                    layer(11000.0, 20000.0, tc, pc, 0.0, tc, pc);
                    const double t20 = std::max(180.0, 216.65 + (tSlIn - 288.15) * 0.25);
                    if (h <= 32000.0) {
                        layer(20000.0, h, t20, pc, +0.0010, tc, pc);
                    } else {
                        layer(20000.0, 32000.0, t20, pc, +0.0010, tc, pc);
                        layer(32000.0, h, tc, pc, +0.0028, tc, pc);
                    }
                }
            }
            tOut = tc;
            pOut = std::max(pc, 10.0);
        };
        double ambientK = 288.15;
        double ambientPa = 101325.0;
        isa5At(alt, t0, p0, ambientK, ambientPa);
        const double effRange = std::max(obbDistM, 0.5);
        const auto blast = ms::damage::blastAt(std::max(warhead.tntKg, 0.0), effRange, ambientPa, ambientK);
        const double presentedAreaM2 = sp.lengthM * sp.heightM * 0.75;
        const double solidAngle = std::clamp(presentedAreaM2 / (4.0 * 3.14159265358979323846 * std::max(effRange * effRange, 1.0)), 0.0, 1.0);
        const double expectedFrags = static_cast<double>(std::max(warhead.fragments, 0)) * solidAngle;
        const int struckFrags = static_cast<int>(std::round(expectedFrags));

        // Physical structural damage from combined Hopkinson-Cranz blast impulse + fragment kinetic load.
        const double blastRatio = blast.overpressurePa / 38000.0;
        const double fragRatio = expectedFrags / 22.0;
        const double directEnergyRatio = (effRange <= 12.0)
                                             ? ((warhead.tntKg * 1.15) / std::max(sp.hullTntKillKg, 10.0))
                                             : 0.0;
        const double deltaDamage = std::clamp(std::max(directEnergyRatio, 0.55 * blastRatio + 0.45 * fragRatio), 0.0, 1.0);
        if (deltaDamage < 0.04 && struckFrags < 2) continue;

        const bool disablesRadar = (deltaDamage >= 0.35);
        const bool ignitesFire = (deltaDamage >= 0.18 || warhead.tntKg >= 40.0);
        const bool newlyKilled = surf->applyHullDamage(deltaDamage, disablesRadar, ignitesFire);

        auto hitEv = engagementEvent(*e, ipc::EngagementKind::Hit, d.store);
        hitEv.target = weapon ? static_cast<std::uint32_t>(weapon->slot) + 1u : 0u;
        hitEv.index = static_cast<std::uint32_t>(std::max(struckFrags, 1));
        out.push_back(hitEv);

        e->destruction.overallDamage = std::max(e->destruction.overallDamage, 1.0 - surf->damageState().hullIntegrity);
        e->destruction.scorchIntensity = std::clamp(e->destruction.overallDamage * 1.2, 0.0, 1.0);
        if (ignitesFire) {
            const ms::damage::V3 velEcef = rotate(s, v3(s.velocityBodyMs));
            const double burstArr[3] = {burstAt.x, burstAt.y, burstAt.z};
            auto fire = engagementEvent(*e, ipc::EngagementKind::Fire, "radar_generator");
            fire.amountKg = std::clamp(warhead.tntKg * 0.9, 30.0, 220.0);
            fire.rateKgS = 2.5;
            fire.massKg = 0.0;
            for (int k = 0; k < 3; ++k) {
                fire.positionEcef[k] = burstArr[k];
                fire.velocityEcef[k] = (&velEcef.x)[k];
            }
            out.push_back(fire);
            e->wreckFireUntilS = std::max(e->wreckFireUntilS, simTime_ + 45.0);
            e->wreckFireName = "sam_fire";
        }
        if (newlyKilled) {
            e->destruction.tier = ms::damage::DestructionTier::CatastrophicKill;
            e->destruction.grade = ms::damage::DamageGrade::CatastrophicKill;
            CatastrophicSpawn spawn;
            spawn.ownerVehicleId = e->info.id;
            spawn.positionEcef[0] = burstAt.x; spawn.positionEcef[1] = burstAt.y; spawn.positionEcef[2] = burstAt.z;
            std::copy_n(s.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
            spawn.airframeMassKg = sp.massKg;
            spawn.remainingFuelKg = sp.fuelCapacityKg;
            spawn.explosionTntKg = std::clamp(warhead.tntKg * 0.9, 15.0, 260.0);
            spawn.radiusM = 8.0;
            spawn.sizeScale = 1.3;
            spawn.massScale = 1.2;
            spawn.availableSectionsMask = 0;
            debrisField_.spawnCatastrophicKill(spawn, debrisRng_);
            recordEngagement("damage", *e, e->info.id, "sam_destroyed", true);
        } else {
            recordEngagement("damage", *e, e->info.id, "sam_damaged", false);
        }
        LOG_INFO("session") << e->info.name << " (" << sp.id << "): surface warhead hit at OBB dist " << obbDistM
                            << " m (" << blast.overpressurePa * 1e-3 << " kPa, " << struckFrags
                            << " frags), deltaDamage=" << deltaDamage
                            << ", hullIntegrity=" << surf->damageState().hullIntegrity
                            << ", radarDisabled=" << surf->damageState().radarDisabled;
    }

    if (destructionMode_ != DestructionModeV1::LightweightDebris) return;
    for (std::size_t slot = 0; slot < states.size() && slot < entries_.size(); ++slot) {
        Entry* e = entries_[slot].get();
        if (!e || !e->info.alive || e == weapon || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
        if (airframes_.find(e->info.aircraft) != airframes_.end()) continue;

        const sim::VehicleState& s = states[slot];
        const ms::damage::V3 pos = v3(s.positionEcef);
        const double miss = ms::damage::length(burstAt - pos);
        if (!std::isfinite(miss) || miss > kDamageReachM) continue;

        auto& model = pool_->vehicle(slot);
        const sim::EnergyOnBoard aboard = model.energy();
        const double massKg = (std::isfinite(aboard.massKg) && aboard.massKg > 0.005) ? aboard.massKg : 1.0;
        const double fuelKg = std::isfinite(aboard.fuelKg) ? std::max(aboard.fuelKg, 0.0) : 0.0;
        const AirframeScale scale = computeAirframeScale(nullptr, model, massKg);

        double ambientPa = 101325.0;
        double ambientK = 288.15;
        if (const auto matter = captureMatter(*e, model)) {
            ambientPa = matter->pressurePa;
            ambientK = matter->temperatureK;
        } else {
            const double alt = std::clamp(std::isfinite(s.altitudeMslM) ? s.altitudeMslM : 0.0, 0.0, 47000.0);
            const double t0 = (std::isfinite(environment_.temperatureSeaLevelK) && environment_.temperatureSeaLevelK > 180.0 &&
                               environment_.temperatureSeaLevelK < 340.0)
                                  ? environment_.temperatureSeaLevelK
                                  : 288.15;
            const double p0 = (std::isfinite(environment_.pressureSeaLevelPa) && environment_.pressureSeaLevelPa > 50000.0 &&
                               environment_.pressureSeaLevelPa < 120000.0)
                                  ? environment_.pressureSeaLevelPa
                                  : 101325.0;
            constexpr double kG = 9.80665;
            constexpr double kR = 287.05287;
            auto layer = [](double h0, double h1, double ti, double pi, double lapse, double& to, double& po) noexcept {
                const double dh = std::max(0.0, h1 - h0);
                if (std::abs(lapse) < 1e-9) {
                    to = ti;
                    po = pi * std::exp(-kG * dh / (kR * std::max(ti, 150.0)));
                } else {
                    to = std::max(150.0, ti + lapse * dh);
                    po = pi * std::pow(to / std::max(ti, 150.0), -kG / (lapse * kR));
                }
            };
            double tc = std::max(180.0, t0);
            double pc = p0;
            if (alt <= 11000.0) {
                layer(0.0, alt, tc, pc, -0.0065, tc, pc);
            } else {
                layer(0.0, 11000.0, tc, pc, -0.0065, tc, pc);
                if (alt <= 20000.0) {
                    layer(11000.0, alt, tc, pc, 0.0, tc, pc);
                } else {
                    layer(11000.0, 20000.0, tc, pc, 0.0, tc, pc);
                    const double t20 = std::max(180.0, 216.65 + (t0 - 288.15) * 0.25);
                    if (alt <= 32000.0) {
                        layer(20000.0, alt, t20, pc, +0.0010, tc, pc);
                    } else {
                        layer(20000.0, 32000.0, t20, pc, +0.0010, tc, pc);
                        layer(32000.0, alt, tc, pc, +0.0028, tc, pc);
                    }
                }
            }
            ambientK = tc;
            ambientPa = std::max(pc, 10.0);
        }

        const double effRange = std::max(miss - 0.45 * scale.hitRadiusM, 0.25);
        const auto blast = ms::damage::blastAt(std::max(warhead.tntKg, 0.0), effRange, ambientPa, ambientK);
        const double solidAngleShare =
            std::clamp((scale.hitRadiusM * scale.hitRadiusM) / (4.0 * std::max(miss, 0.35) * std::max(miss, 0.35)), 0.0, 1.0);
        const double expectedFrags = static_cast<double>(std::max(warhead.fragments, 0)) * solidAngleShare;
        const int struckFrags = static_cast<int>(std::round(expectedFrags));

        const bool microDrone = (massKg < 50.0);
        const bool killed = microDrone
                                ? (blast.overpressurePa >= 18000.0 || expectedFrags >= 1.0 ||
                                   (warhead.tntKg >= 0.5 && miss <= std::max(scale.hitRadiusM * 3.5, 3.0)))
                                : (blast.overpressurePa >= 85000.0 || expectedFrags >= 5.0 ||
                                   (blast.overpressurePa >= 40000.0 && expectedFrags >= 2.0));
        const bool damaged = !killed && (blast.overpressurePa >= (microDrone ? 8000.0 : 25000.0) || expectedFrags >= 1.0);
        if (!killed && !damaged) continue;

        auto hitEv = engagementEvent(*e, ipc::EngagementKind::Hit, d.store);
        hitEv.target = weapon ? static_cast<std::uint32_t>(weapon->slot) + 1u : 0u;
        hitEv.index = static_cast<std::uint32_t>(std::max(struckFrags, 1));
        out.push_back(hitEv);

        const ms::damage::V3 velEcef = rotate(s, v3(s.velocityBodyMs));
        if (killed) {
            e->destruction.tier = ms::damage::DestructionTier::CatastrophicKill;
            e->destruction.grade = ms::damage::DamageGrade::CatastrophicKill;
            e->destruction.cause = (fuelKg > 10.0) ? ms::damage::CatastrophicCause::UllageOverpressure
                                                   : ms::damage::CatastrophicCause::StructuralCollapse;
            e->destruction.hullRetired = true;
            e->destruction.overallDamage = 1.0;
            e->destruction.scorchIntensity = 1.0;

            if (fuelKg > 0.5) {
                auto fire = engagementEvent(*e, ipc::EngagementKind::Fire, "fuel");
                fire.amountKg = std::min(fuelKg * 0.45, std::clamp(220.0 * scale.massScale, 15.0, 350.0));
                fire.rateKgS = 0.0;
                fire.massKg = 0.0;
                for (int k = 0; k < 3; ++k) {
                    fire.positionEcef[k] = s.positionEcef[k];
                    fire.velocityEcef[k] = (&velEcef.x)[k];
                }
                out.push_back(fire);
            }

            CatastrophicSpawn spawn;
            spawn.ownerVehicleId = e->info.id;
            std::copy_n(s.positionEcef, 3, spawn.positionEcef);
            spawn.velocityEcef[0] = velEcef.x; spawn.velocityEcef[1] = velEcef.y; spawn.velocityEcef[2] = velEcef.z;
            std::copy_n(s.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
            std::copy_n(s.angularRateBodyRadS, 3, spawn.angularRateBodyRadS);
            spawn.airframeMassKg = massKg;
            spawn.remainingFuelKg = fuelKg;
            spawn.explosionTntKg = microDrone ? std::clamp(warhead.tntKg * 0.12, 0.05, 1.5)
                                              : std::clamp(warhead.tntKg * 0.6 + fuelKg * 0.004, 2.0, 18.0);
            spawn.radiusM = std::clamp(scale.hitRadiusM, 0.12, 24.0);
            spawn.sizeScale = scale.sizeScale;
            spawn.massScale = scale.massScale;
            spawn.availableSectionsMask = 0;
            debrisField_.spawnCatastrophicKill(spawn, debrisRng_);

            // Unsectioned aircraft (rotorcraft, multirotors, stock stand-ins) have no authored ejection-seat
            // metadata in damage.json, so no fighter ejection sequence is fabricated here.

            for (int eng = 0; eng < std::max(s.engineCount, 1); ++eng) model.seizeEngine(eng);
            if (!microDrone && !e->crewLost) {
                e->crewLost = true;
                out.push_back(engagementEvent(*e, ipc::EngagementKind::CrewLost, "crew"));
            }
            recordEngagement("damage", *e, e->info.id, microDrone ? "catastrophic_breakup" : "ullage_explosion", true);
            LOG_INFO("session") << e->info.name << " (unsectioned, " << massKg << " kg, " << fuelKg
                                << " kg fuel): catastrophic mid-air kill at " << miss << " m ("
                                << blast.overpressurePa * 1e-3 << " kPa, ~" << struckFrags << " frags)";
        } else {
            if (e->destruction.tier < ms::damage::DestructionTier::Damaged)
                e->destruction.tier = ms::damage::DestructionTier::Damaged;
            e->destruction.grade = std::max(e->destruction.grade, ms::damage::DamageGrade::FireAndStall);
            e->destruction.overallDamage = std::max(e->destruction.overallDamage, 0.65);
            e->destruction.scorchIntensity = std::max(e->destruction.scorchIntensity, 0.70);

            HitBurstSpawn hb;
            hb.ownerVehicleId = e->info.id;
            std::copy_n(s.positionEcef, 3, hb.positionEcef);
            hb.velocityEcef[0] = velEcef.x; hb.velocityEcef[1] = velEcef.y; hb.velocityEcef[2] = velEcef.z;
            const ms::damage::V3 exitDir = ms::damage::normalized(pos - burstAt);
            hb.exitDirEcef[0] = exitDir.x; hb.exitDirEcef[1] = exitDir.y; hb.exitDirEcef[2] = exitDir.z;
            hb.sizeScale = scale.sizeScale;
            hb.fragmentsStriking = std::max(struckFrags, 2);
            hb.panelsTorn = 1;
            hb.grade = ms::damage::DamageGrade::FireAndStall;
            hb.fiery = (fuelKg > 5.0);
            debrisField_.spawnHitBurst(hb, debrisRng_);

            if (s.engineCount > 0) model.seizeEngine(0);
            if (fuelKg > 5.0) {
                auto fire = engagementEvent(*e, ipc::EngagementKind::Fire, "fuel");
                fire.amountKg = 0.0;
                fire.rateKgS = 0.65;
                fire.massKg = 0.65;
                out.push_back(fire);
            }
        }
    }
}

void World::applySlidePose(std::size_t slot, sim::VehicleState& state) const noexcept {
    if (slot >= entries_.size()) return;
    const Entry* e = entries_[slot].get();
    if (!e || !e->slidePoseActive) return;
    state = e->slideState;
}

ipc::DebrisFrameV1 World::collectDebrisFrame() const {
    ipc::DebrisFrameV1 frame;
    frame.simTime = simTime_;
    debrisField_.fillWire(frame.bodies);
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive) continue;
        if (e->destruction.tier == ms::damage::DestructionTier::Intact && !e->destruction.hullRetired &&
            e->destruction.overallDamage <= 0.0 && e->destruction.scorchIntensity <= 0.0)
            continue;
        double liveFuel = e->destruction.wreckFuelKg;
        if (e->slidePoseActive) {
            liveFuel = e->slideState.fuelKg;
        } else if (pool_ && s < pool_->states().size()) {
            liveFuel = pool_->states()[s].fuelKg;
        }
        frame.vehicles.push_back(ms::damage::toWire(e->destruction, static_cast<std::uint32_t>(s), e->info.id, e->info.generation, liveFuel));
    }
    for (const auto& [id, rec] : retiredDestruction_) {
        frame.vehicles.push_back(ms::damage::toWire(rec.state, rec.slot, id, rec.generation, 0.0));
    }
    return frame;
}

void World::retireDestroyedVehicles() {
    if (destructionMode_ != DestructionModeV1::LightweightDebris) return;
    std::vector<std::uint32_t> doomed;
    for (const auto& up : entries_) {
        if (up && up->info.alive && up->destruction.hullRetired) doomed.push_back(up->info.id);
    }
    for (const std::uint32_t id : doomed) {
        if (const Entry* e = entry(id)) {
            retiredDestruction_[id] = RetiredDestructionRecord{static_cast<std::uint32_t>(e->slot), e->info.generation, e->destruction};
        }
        removeVehicle(id);
    }
}

void World::evaluateEntryDestruction(Entry& e, const ms::damage::Impact* impact, double pressurePa, int newlySeparated,
                                     double dtS, std::vector<ipc::EngagementEvent>* events) {
    if (!e.damage || e.info.role != ms::Role::Aircraft) return;
    const auto& a = e.damage->airframe();
    auto& model = pool_->vehicle(e.slot);
    ms::damage::DestructionStepInput stepIn;
    stepIn.damage = e.damage.get();
    stepIn.airPressurePa = std::isfinite(pressurePa) && pressurePa > 0.0 ? pressurePa : 101325.0;
    stepIn.newlySeparatedCount = newlySeparated;
    stepIn.dtS = dtS;
    stepIn.engineFireActive = e.destruction.engineFireActive;
    stepIn.engineFireSection = e.destruction.engineFireSection;
    stepIn.engineFireRateKgS = e.destruction.engineFireRateKgS;
    if (impact) {
        stepIn.fragmentsStriking = impact->fragmentsStriking;
        stepIn.hitFromBody = impact->fromBody;
        stepIn.hasHitDirection = ms::damage::length(impact->fromBody) > 1e-6;
    }

    // Max blast overpressure across struck panels and per-section hit energy.
    std::vector<double> sectionBlastPa(a.sections.size(), 0.0);
    std::vector<double> sectionBlastWeightedSum(a.sections.size(), 0.0);
    std::vector<double> sectionBlastAreaSum(a.sections.size(), 0.0);
    std::vector<double> sectionEnergyJ(a.sections.size(), 0.0);
    if (impact) {
        for (const auto& p : impact->panels) {
            stepIn.maxBlastOverpressurePa = std::max(stepIn.maxBlastOverpressurePa, p.overpressurePa);
            if (p.panel >= 0 && static_cast<std::size_t>(p.panel) < a.panels.size()) {
                const auto& panel = a.panels[static_cast<std::size_t>(p.panel)];
                const int sec = panel.section;
                if (sec >= 0 && static_cast<std::size_t>(sec) < sectionBlastPa.size()) {
                    const double area = std::max(panel.areaM2, 0.25);
                    sectionBlastWeightedSum[static_cast<std::size_t>(sec)] += p.overpressurePa * area;
                    sectionBlastAreaSum[static_cast<std::size_t>(sec)] += area;
                    sectionBlastPa[static_cast<std::size_t>(sec)] = std::max(sectionBlastPa[static_cast<std::size_t>(sec)], p.overpressurePa);
                }
            }
        }
        stepIn.hasSectionBlast = true;
        for (std::size_t s = 0; s < sectionBlastPa.size() && s < stepIn.sectionBlastPa.size(); ++s) {
            // For non-root centre fuselage collapse, use area-weighted mean blast across struck centre panels
            // so a localized blast on one outer wing-root strake corner does not crush the entire fuselage box.
            const bool isCentre = !a.sections[s].hasRoot;
            stepIn.sectionBlastPa[s] = (isCentre && sectionBlastAreaSum[s] > 0.0)
                                           ? (sectionBlastWeightedSum[s] / sectionBlastAreaSum[s])
                                           : sectionBlastPa[s];
        }
        for (const auto& c : impact->components) {
            if (c.component >= 0 && static_cast<std::size_t>(c.component) < a.components.size()) {
                const int sec = a.components[static_cast<std::size_t>(c.component)].section;
                if (sec >= 0 && static_cast<std::size_t>(sec) < sectionEnergyJ.size())
                    sectionEnergyJ[static_cast<std::size_t>(sec)] += c.energyJ;
            }
        }
    }

    // Populate actual fuel-tank ullage state (B-58 / VIS-M11b: aggregate multi-box tanks by physical tank index
    // with true section tank capacity, separating centre fuselage main tanks from outboard wet wing fuel cells).
    std::map<int, double> trueTankCapacityKg;
    for (const auto& sec : a.sections) {
        for (const auto& st : sec.tanks) {
            if (st.index >= 0 && st.capacityKg > 0.0) trueTankCapacityKg[st.index] = st.capacityKg;
        }
    }
    double totalFuelKg = 0.0;
    std::set<int> burningSections;
    double activeFuelFireRateKgS = 0.0;
    for (const auto& [tankIdx, tankState] : e.damage->tanks()) {
        if (tankState.burning && tankState.component >= 0 && static_cast<std::size_t>(tankState.component) < a.components.size()) {
            burningSections.insert(a.components[static_cast<std::size_t>(tankState.component)].section);
            if (const auto fr = e.fireRates.find(tankIdx); fr != e.fireRates.end()) {
                activeFuelFireRateKgS += std::min(fr->second, ms::damage::kBurnMostKgS);
            }
        }
    }
    stepIn.activeFuelFireRateKgS = activeFuelFireRateKgS;
    std::map<int, std::size_t> tankSlotByIndex;
    for (std::size_t compIdx = 0; compIdx < a.components.size(); ++compIdx) {
        const auto& comp = a.components[compIdx];
        if (comp.kind != "fuel" || comp.tank < 0) continue;
        if (comp.section >= 0 && static_cast<std::size_t>(comp.section) < e.damage->sections().size() &&
            e.damage->sections()[static_cast<std::size_t>(comp.section)].separated)
            continue;
        auto [itSlot, inserted] = tankSlotByIndex.emplace(comp.tank, stepIn.tanks.size());
        if (inserted) {
            ms::damage::TankUllageInput ti;
            ti.tankIndex = comp.tank;
            ti.section = comp.section;
            ti.isCentreSection = (comp.section < 0 || static_cast<std::size_t>(comp.section) >= a.sections.size() ||
                                  !a.sections[static_cast<std::size_t>(comp.section)].hasRoot);
            const auto capIt = trueTankCapacityKg.find(comp.tank);
            ti.capacityKg = (capIt != trueTankCapacityKg.end()) ? capIt->second : comp.fuelKg;
            if (static_cast<std::size_t>(comp.tank) < e.damageReads.tanks.size() && e.damageReads.tanks[static_cast<std::size_t>(comp.tank)].valid())
                ti.fuelKg = std::max(0.0, e.damageReads.tanks[static_cast<std::size_t>(comp.tank)].get() * kLbsToKg);
            else
                ti.fuelKg = 0.5 * ti.capacityKg;
            if (ti.capacityKg < ti.fuelKg) ti.capacityKg = ti.fuelKg;
            totalFuelKg += ti.fuelKg;
            const auto tankIt = e.damage->tanks().find(comp.tank);
            ti.burning = tankIt != e.damage->tanks().end() && tankIt->second.burning;
            stepIn.tanks.push_back(ti);
        }
        auto& ti = stepIn.tanks[itSlot->second];
        if (impact) {
            // Compute local blast overpressure at THIS tank box's own 3D position from adjacent struck panels,
            // accounting for structural fuselage skin attenuation for internal baffled centre tanks vs wet wing cells.
            double localBlastPa = 0.0;
            bool adjacentTorn = false;
            const double searchRadiusM = ti.isCentreSection ? 1.85 : 2.10;
            for (const auto& p : impact->panels) {
                if (p.panel < 0 || static_cast<std::size_t>(p.panel) >= a.panels.size()) continue;
                const auto& panel = a.panels[static_cast<std::size_t>(p.panel)];
                if (panel.section != comp.section) continue;
                const double dist = ms::damage::length(panel.middle() - comp.centre);
                if (dist <= searchRadiusM) {
                    const double w = 1.0 / (1.0 + 0.35 * dist * dist);
                    localBlastPa = std::max(localBlastPa, p.overpressurePa * w);
                    if (e.damage->panelTorn(p.panel)) adjacentTorn = true;
                }
            }
            if (localBlastPa <= 0.0 && comp.section >= 0 && static_cast<std::size_t>(comp.section) < sectionBlastPa.size()) {
                localBlastPa = sectionBlastPa[static_cast<std::size_t>(comp.section)] * (ti.isCentreSection ? 0.35 : 0.65);
            }
            // Internal fuselage tanks sit behind outer skin + frames + equipment bays unless adjacent panels tear open.
            const double boxBlast = (ti.isCentreSection && !adjacentTorn) ? (localBlastPa * 0.45) : localBlastPa;
            ti.blastOverpressurePa = std::max(ti.blastOverpressurePa, boxBlast);
            for (const auto& ch : impact->components) {
                if (ch.component == static_cast<int>(compIdx)) {
                    ti.hitCount += std::max(ch.hits, ch.energyJ > 0.0 ? 1 : 0);
                    ti.hitEnergyJ += ch.energyJ;
                    ti.fastestFragmentMs = std::max(ti.fastestFragmentMs, ch.fastestMs);
                }
            }
        }
    }
    if (totalFuelKg <= 0.0) {
        const double aboardFuel = model.energy().fuelKg;
        if (std::isfinite(aboardFuel) && aboardFuel > 0.0) totalFuelKg = aboardFuel;
    }
    stepIn.totalRemainingFuelKg = totalFuelKg;

    // Populate actual carried HE ordnance & gun HEI ammunition for sympathetic cook-off (B-58).
    if (!storeCards_.empty()) {
        for (const auto& st : e.ms.stores()) {
            if (st.status != ms::StoreStatus::Loaded || !st.store || !st.store[0]) continue;
            const auto cardIt = storeCards_.find(std::string(st.store));
            if (cardIt == storeCards_.end() || !cardIt->second) continue;
            const auto wh = ms::damage::warheadOf(*cardIt->second);
            if (!wh || !(wh->explosiveKg > 0.01)) continue;
            int sec = -1;
            for (std::size_t si = 0; si < a.sections.size(); ++si) {
                if (std::find(a.sections[si].stations.begin(), a.sections[si].stations.end(), st.station) != a.sections[si].stations.end()) {
                    sec = static_cast<int>(si);
                    break;
                }
            }
            ms::damage::CarriedOrdnanceInput ord;
            ord.section = sec;
            ord.explosiveKg = wh->explosiveKg;
            ord.onFireSection = (sec >= 0 && burningSections.count(sec) > 0) || !burningSections.empty();
            if (sec >= 0 && static_cast<std::size_t>(sec) < sectionBlastPa.size()) {
                ord.blastOverpressurePa = sectionBlastPa[static_cast<std::size_t>(sec)];
                ord.hitEnergyJ = sectionEnergyJ[static_cast<std::size_t>(sec)];
            } else {
                ord.blastOverpressurePa = stepIn.maxBlastOverpressurePa;
            }
            stepIn.ordnance.push_back(ord);
        }
    }

    const bool allowCatastrophic = (destructionMode_ == DestructionModeV1::LightweightDebris);
    const auto outcome = ms::damage::evaluateDestruction(e.destruction, stepIn, allowCatastrophic, e.destructionRng);

    // Apply progressive thermal root weakening from active bay fires (LightweightDebris mode only).
    if (allowCatastrophic) {
        for (std::size_t s = 0; s < a.sections.size() && s < outcome.thermalStrengthDelta.size(); ++s) {
            if (outcome.thermalStrengthDelta[s] > 0.0) {
                e.damage->weakenSectionThermal(static_cast<int>(s), outcome.thermalStrengthDelta[s]);
            }
        }
    }

    // Localized outboard wing-tank ullage blow-off -> shears THAT wing cleanly into Grade 3 StructuralBreakup!
    if (allowCatastrophic && !outcome.catastrophicTriggered && outcome.rupturedWingSection >= 0 &&
        static_cast<std::size_t>(outcome.rupturedWingSection) < a.sections.size() &&
        !e.damage->sections()[static_cast<std::size_t>(outcome.rupturedWingSection)].separated) {
        if (e.damage->separate(outcome.rupturedWingSection)) {
            separatedAt(e, outcome.rupturedWingSection, nullptr, nullptr, events, true);
            if (static_cast<std::size_t>(outcome.rupturedWingSection) < e.destruction.sectionDamage.size())
                e.destruction.sectionDamage[static_cast<std::size_t>(outcome.rupturedWingSection)] = 1.0;
            e.destruction.tier = ms::damage::DestructionTier::StructuralBreakup;
            e.destruction.grade = std::max(e.destruction.grade, ms::damage::DamageGrade::StructuralBreakup);
            LOG_INFO("session") << e.info.name << ": wing fuel-cell ullage rupture sheared "
                                << a.sections[static_cast<std::size_t>(outcome.rupturedWingSection)].name
                                << " (Grade 3 StructuralBreakup)";
        }
    }
    if (allowCatastrophic && impact && impact->fragmentsStriking > 0 && !outcome.catastrophicTriggered) {
        int holedTanks = 0, burningTanks = 0;
        for (const auto& [tiIdx, tState] : e.damage->tanks()) {
            (void)tiIdx;
            if (tState.holeM2 > 0.0) ++holedTanks;
            if (tState.burning) ++burningTanks;
        }
        LOG_INFO("session") << e.info.name << ": damage grade=" << static_cast<int>(e.destruction.grade)
                            << " aspect=" << static_cast<int>(e.destruction.hitAspect)
                            << " frags=" << impact->fragmentsStriking
                            << " engineFire=" << (e.destruction.engineFireActive ? 1 : 0)
                            << " holedTanks=" << holedTanks << " burningTanks=" << burningTanks
                            << " engineOut=" << (e.damage->anyEngineOut() ? 1 : 0);
    }
    if (!outcome.catastrophicTriggered) return;

    // --- Catastrophic mid-air disintegration (Tier 3 / Grade 4, B-58) ---
    sim::VehicleState st;
    model.state(st);
    const double massKg = std::isfinite(model.energy().massKg) && model.energy().massKg > 0.01 ? model.energy().massKg : 8000.0;
    const AirframeScale catScale = computeAirframeScale(&a, model, massKg);
    const ms::damage::V3 velEcef = rotate(st, v3(st.velocityBodyMs));

    const auto emit = [&](const ipc::EngagementEvent& ev) {
        if (events) events->push_back(ev);
        else engage(ev);
    };
    if (outcome.explosionTntKg > 0.1) {
        auto det = engagementEvent(e, ipc::EngagementKind::Detonation,
                                   outcome.cause == ms::damage::CatastrophicCause::SympatheticCookoff ? "cookoff" : "ullage");
        det.amountKg = outcome.explosionTntKg;
        det.massKg = outcome.explosionTntKg * 2.0;
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k];
            det.velocityEcef[k] = (&velEcef.x)[k];
        }
        emit(det);
    }
    if (outcome.fireballFuelKg > 0.5) {
        auto fire = engagementEvent(e, ipc::EngagementKind::Fire, "fuel");
        // Immediate aerosolised vapour fireball mass scaled to aircraft size; the remainder burns on tumbling chunks in DebrisField.
        const double maxMidairFbKg = std::clamp(220.0 * catScale.massScale, 15.0, 950.0);
        fire.amountKg = std::min(outcome.fireballFuelKg, maxMidairFbKg);
        fire.rateKgS = 0.0;
        fire.massKg = 0.0;
        for (int k = 0; k < 3; ++k) {
            fire.positionEcef[k] = st.positionEcef[k];
            fire.velocityEcef[k] = (&velEcef.x)[k];
        }
        emit(fire);
    }

    CatastrophicSpawn spawn;
    spawn.ownerVehicleId = e.info.id;
    std::copy_n(st.positionEcef, 3, spawn.positionEcef);
    spawn.velocityEcef[0] = velEcef.x; spawn.velocityEcef[1] = velEcef.y; spawn.velocityEcef[2] = velEcef.z;
    std::copy_n(st.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
    std::copy_n(st.angularRateBodyRadS, 3, spawn.angularRateBodyRadS);
    spawn.airframeMassKg = massKg;
    spawn.remainingFuelKg = totalFuelKg;
    spawn.explosionTntKg = std::max(outcome.explosionTntKg, 3.0 * std::clamp(catScale.massScale, 0.15, 2.5));
    spawn.radiusM = std::clamp(0.5 * std::max(catScale.lengthM, catScale.spanM), 0.15, 28.0);
    spawn.sizeScale = catScale.sizeScale;
    spawn.massScale = catScale.massScale;
    spawn.availableSectionsMask = catScale.availableSectionsMask;
    spawn.hasSectionOffsets = catScale.hasSectionOffsets;
    spawn.hasSectionHalfExtents = catScale.hasSectionHalfExtents;
    for (int si = 0; si < 5; ++si) {
        for (int k = 0; k < 3; ++k) {
            spawn.sectionOffsetsBodyM[si][k] = catScale.sectionOffsets[si][k];
            spawn.sectionHalfExtentsM[si][k] = catScale.sectionHalfExtents[si][k];
        }
    }
    if (e.damage) {
        static constexpr const char* kNames[5] = {"nose", "centre", "left wing", "right wing", "tail"};
        for (int si = 0; si < 5; ++si) {
            const int idx = e.damage->airframe().section(kNames[si]);
            if (idx >= 0 && static_cast<std::size_t>(idx) < e.damage->sections().size() &&
                e.damage->sections()[static_cast<std::size_t>(idx)].separated) {
                spawn.alreadySeparatedMask |= static_cast<std::uint8_t>(1u << si);
            }
        }
    }
    // Data-driven pilot ejection eligibility (zero hard-coded aircraft names):
    // requires an authored "crew" component in damage.json AND ejection-seat fit (explicit damage.json
    // "ejection_seat" flag when present, or tactical load-factor fallback nLimit[1] >= 6.0 for legacy files).
    const ms::damage::Airframe::Component* crewComp = nullptr;
    bool hasEjectionSeat = false;
    if (e.damage) {
        const auto& af = e.damage->airframe();
        for (const auto& comp : af.components) {
            if (comp.kind == "crew") {
                crewComp = &comp;
                break;
            }
        }
        if (crewComp != nullptr) {
            hasEjectionSeat = af.ejectionSeat.has_value() ? *af.ejectionSeat : (af.nLimit[1] >= 6.0);
        }
    }
    const bool willEject = hasEjectionSeat && e.info.role == ms::Role::Aircraft && !e.crewLost && !e.crewEjected &&
                           std::isfinite(st.altitudeAglM) && st.altitudeAglM >= 25.0;
    constexpr double kEjectedSystemMassKg = 45.0 + 95.0 + 92.0; // canopy + rocket seat + pilot/chute
    if (willEject) {
        spawn.airframeMassKg = std::max(spawn.airframeMassKg - kEjectedSystemMassKg, 100.0);
    }
    debrisField_.spawnCatastrophicKill(spawn, debrisRng_);

    if (willEject) {
        PilotEjectionSpawn ej;
        ej.ownerVehicleId = e.info.id;
        std::copy_n(st.positionEcef, 3, ej.positionEcef);
        ej.velocityEcef[0] = velEcef.x; ej.velocityEcef[1] = velEcef.y; ej.velocityEcef[2] = velEcef.z;
        std::copy_n(st.rotationBodyToEcef, 9, ej.rotationBodyToEcef);
        if (crewComp != nullptr) {
            ej.cockpitOffsetBodyM[0] = crewComp->centre.x;
            ej.cockpitOffsetBodyM[1] = crewComp->centre.y;
            ej.cockpitOffsetBodyM[2] = crewComp->centre.z;
        }
        debrisField_.spawnPilotEjection(ej, debrisRng_);
        e.crewEjected = true;
    }

    // Drain remaining fuel tanks, seize engines, mark crew lost, and record native kill event.
    // The destroyed simulation instance is then retired cleanly via retireDestroyedVehicles() once all events publish.
    for (auto& tankProp : e.damageReads.tanks)
        if (tankProp.valid()) tankProp.set(0.0);
    for (int eng = 0; eng < std::max(st.engineCount, 1); ++eng) model.seizeEngine(eng);
    if (!e.crewLost) {
        e.crewLost = true;
        emit(engagementEvent(e, ipc::EngagementKind::CrewLost, "crew"));
    }
    const char* reason = outcome.cause == ms::damage::CatastrophicCause::SympatheticCookoff
                             ? "cookoff"
                             : (outcome.cause == ms::damage::CatastrophicCause::UllageOverpressure ? "ullage_explosion"
                                                                                                  : "catastrophic_breakup");
    recordEngagement("damage", e, e.info.id, reason, true);
    LOG_INFO("session") << e.info.name << ": catastrophic mid-air kill (" << reason << ", " << outcome.explosionTntKg
                        << " kg TNT eq, " << outcome.fireballFuelKg << " kg fireball fuel, " << debrisField_.activeCount()
                        << " active debris bodies)";
}

void World::stepWreckSlidesAndFuel(double dt) {
    if (!(dt > 0.0)) return;
    const bool lw = (destructionMode_ == DestructionModeV1::LightweightDebris);
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || !e->info.alive) continue;
        auto& dst = e->destruction;
        if (!lw && !e->wreckOnCarrierDeck) continue;
        // 1. B-54 fuel burn-down on burning ground/water/deck wrecks.
        if (dst.wreckBurnRateKgS > 0.0 && dst.wreckFuelKg > 0.0) {
            const double burnKg = std::min(dst.wreckFuelKg, dst.wreckBurnRateKgS * dt);
            dst.wreckFuelKg -= burnKg;
            dst.totalFuelBurnedKg += burnKg;
            if (e->damage && !e->damageReads.tanks.empty()) {
                double rem = burnKg;
                for (auto& tankProp : e->damageReads.tanks) {
                    if (!(rem > 0.0) || !tankProp.valid()) continue;
                    const double curKg = std::max(0.0, tankProp.get() * kLbsToKg);
                    const double take = std::min(curKg, rem);
                    tankProp.set((curKg - take) / kLbsToKg);
                    rem -= take;
                }
            }
            if (e->slidePoseActive) e->slideState.fuelKg = std::max(0.0, e->slideState.fuelKg - burnKg);
            if (dst.wreckFuelKg <= 1e-6) {
                dst.wreckFuelKg = 0.0;
                dst.wreckBurnRateKgS = 0.0;
                if (e->wreckFireUntilS > 0.0) {
                    engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->wreckFireName));
                    e->wreckFireUntilS = 0.0;
                }
            }
        }
        // 1b. Moving 6-DOF aircraft carrier deck wreck kinematics (sliding AND resting wrecks stay coupled to the ship!).
        if (e->wreckOnCarrierDeck && e->slidePoseActive && carriers_) {
            effects::CarrierState cs{};
            if (carriers_->carrierState(e->wreckCarrierId, cs)) {
                double vx = e->wreckShipLocalVelMs[0];
                double vy = e->wreckShipLocalVelMs[1];
                const double speed0 = std::hypot(vx, vy);
                const double mu = (environment_.precipitation > 0.25) ? 0.32 : 0.48; // Aluminum belly on nonskid steel
                const double decel = mu * kG * dt;
                double nextLocalSpeed = 0.0;
                if (speed0 > decel + 1e-6) {
                    const double scale = (speed0 - decel) / speed0;
                    vx *= scale;
                    vy *= scale;
                    nextLocalSpeed = speed0 - decel;
                } else {
                    vx = 0.0;
                    vy = 0.0;
                    nextLocalSpeed = 0.0;
                }
                e->wreckShipLocalPosM[0] += vx * dt;
                e->wreckShipLocalPosM[1] += vy * dt;

                // Stop/deflect sliding wreck cleanly against the carrier's starboard island superstructure boxes.
                std::array<effects::CarrierGeometry::CollisionBox, 4> islBoxes{};
                const std::size_t nIsl = cs.geometry.islandCollisionBoxes(islBoxes);
                const double zTest = -cs.geometry.deckSurfaceHeightLocalM(e->wreckShipLocalPosM[0], e->wreckShipLocalPosM[1]) - 0.5;
                for (std::size_t bi = 0; bi < nIsl; ++bi) {
                    const auto& b = islBoxes[bi];
                    if (zTest < b.zMin || zTest > b.zMax) continue;
                    const double pad = std::clamp(e->slideSizeScale * 1.8, 1.0, 3.5);
                    if (e->wreckShipLocalPosM[0] >= b.xMin - pad && e->wreckShipLocalPosM[0] <= b.xMax + pad &&
                        e->wreckShipLocalPosM[1] >= b.yMin - pad && e->wreckShipLocalPosM[1] <= b.yMax + pad) {
                        const double dXLo = e->wreckShipLocalPosM[0] - (b.xMin - pad);
                        const double dXHi = (b.xMax + pad) - e->wreckShipLocalPosM[0];
                        const double dYLo = e->wreckShipLocalPosM[1] - (b.yMin - pad);
                        const double dYHi = (b.yMax + pad) - e->wreckShipLocalPosM[1];
                        const double mD = std::min({dXLo, dXHi, dYLo, dYHi});
                        if (mD == dYLo) { e->wreckShipLocalPosM[1] = b.yMin - pad; vy = std::min(vy, 0.0) * -0.15; }
                        else if (mD == dYHi) { e->wreckShipLocalPosM[1] = b.yMax + pad; vy = std::max(vy, 0.0) * -0.15; }
                        else if (mD == dXLo) { e->wreckShipLocalPosM[0] = b.xMin - pad; vx = std::min(vx, 0.0) * -0.15; }
                        else { e->wreckShipLocalPosM[0] = b.xMax + pad; vx = std::max(vx, 0.0) * -0.15; }
                        nextLocalSpeed = std::hypot(vx, vy);
                    }
                }
                e->wreckShipLocalVelMs[0] = vx;
                e->wreckShipLocalVelMs[1] = vy;
                e->wreckShipLocalVelMs[2] = 0.0;

                const double xL = e->wreckShipLocalPosM[0];
                const double yL = e->wreckShipLocalPosM[1];
                const bool stillOnDeck = cs.geometry.isPointOnDeck(xL, yL);
                const double deckZ = -cs.geometry.deckSurfaceHeightLocalM(xL, yL);
                e->wreckShipLocalPosM[2] = deckZ - std::max(e->slideMinBellyCgM, 0.35);

                double posEcefArr[3] = {};
                effects::carrier_math::shipLocalToEcef(cs, e->wreckShipLocalPosM, posEcefArr);
                double rotVelShip[3] = {};
                effects::carrier_math::cross3(cs.angularRateShipRadS, e->wreckShipLocalPosM, rotVelShip);
                const double totVelShip[3] = {
                    rotVelShip[0] + vx,
                    rotVelShip[1] + vy,
                    rotVelShip[2]
                };
                double velOffEcef[3] = {};
                effects::carrier_math::mulMat3Vec(cs.rotationShipToEcef, totVelShip, velOffEcef);
                const ms::damage::V3 worldVel{
                    cs.velocityEcefMs[0] + velOffEcef[0],
                    cs.velocityEcefMs[1] + velOffEcef[1],
                    cs.velocityEcefMs[2] + velOffEcef[2]
                };
                const double slp = cs.geometry.deckSurfaceSlopePitchRad(xL, yL);
                const double nLoc[3] = {-std::sin(slp), 0.0, -std::cos(slp)};
                double nEcefArr[3] = {};
                effects::carrier_math::mulMat3Vec(cs.rotationShipToEcef, nLoc, nEcefArr);
                const ms::damage::V3 normal = ms::damage::normalized(v3(nEcefArr));

                double Rworld[9] = {};
                effects::carrier_math::mulMat3(cs.rotationShipToEcef, e->wreckShipLocalRot, Rworld);
                std::copy_n(Rworld, 9, e->slideState.rotationBodyToEcef);

                double lat = 0.0, lon = 0.0, h = 0.0;
                ms::damage::geodetic(v3(posEcefArr), lat, lon, h);
                const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
                const ms::damage::V3 north{-sl * co, -sl * so, cl};
                const ms::damage::V3 east{-so, co, 0.0};
                const ms::damage::V3 down{-cl * co, -cl * so, -sl};
                const ms::damage::V3 bx{Rworld[0], Rworld[3], Rworld[6]};
                const ms::damage::V3 by{Rworld[1], Rworld[4], Rworld[7]};
                const ms::damage::V3 bz{Rworld[2], Rworld[5], Rworld[8]};
                e->slideState.eulerRad[0] = std::atan2(ms::damage::dot(down, by), ms::damage::dot(down, bz));
                e->slideState.eulerRad[1] = std::asin(std::clamp(-ms::damage::dot(down, bx), -1.0, 1.0));
                e->slideState.eulerRad[2] = std::atan2(ms::damage::dot(east, bx), ms::damage::dot(north, bx));

                for (int k = 0; k < 3; ++k) {
                    e->slidePositionEcef[k] = posEcefArr[k];
                    e->slideVelocityEcef[k] = (&worldVel.x)[k];
                    e->slideNormalEcef[k] = (&normal.x)[k];
                    e->slideState.positionEcef[k] = posEcefArr[k];
                }
                e->slideState.latitudeRad = lat;
                e->slideState.longitudeRad = lon;
                e->slideState.altitudeMslM = h;
                e->slideState.altitudeAglM = std::max(0.0, e->slideMinBellyCgM);
                e->slideState.velocityNedMs[0] = ms::damage::dot(worldVel, north);
                e->slideState.velocityNedMs[1] = ms::damage::dot(worldVel, east);
                e->slideState.velocityNedMs[2] = ms::damage::dot(worldVel, down);
                const ms::damage::V3 bodyVel = unrotate(e->slideState, worldVel);
                e->slideState.velocityBodyMs[0] = bodyVel.x;
                e->slideState.velocityBodyMs[1] = bodyVel.y;
                e->slideState.velocityBodyMs[2] = bodyVel.z;
                e->slideState.airspeedTrueMs = ms::damage::length(worldVel);
                e->slideState.simTime = simTime_;
                dst.groundSliding = (nextLocalSpeed > 1.5);
                dst.slideSpeedMs = nextLocalSpeed;

                if (stillOnDeck) {
                    if (nextLocalSpeed > 8.0) {
                        e->slideSparkAccumS += dt;
                        if (e->slideSparkAccumS >= 0.055) {
                            e->slideSparkAccumS = 0.0;
                            SlideSparkSpawn sp;
                            sp.ownerVehicleId = e->info.id;
                            std::copy_n(posEcefArr, 3, sp.positionEcef);
                            std::copy_n(e->slideVelocityEcef, 3, sp.velocityEcef);
                            std::copy_n(e->slideNormalEcef, 3, sp.normalEcef);
                            sp.sizeScale = e->slideSizeScale;
                            sp.massKg = e->slideMassKg;
                            sp.surface = ms::damage::SurfaceKind::Rock; // steel deck sparks
                            sp.carrier = &cs;
                            sp.isSteelDeck = true;
                            sp.suppressSparks = false;
                            sp.burning = (dst.wreckBurnRateKgS > 0.0 && dst.wreckFuelKg > 0.0);
                            debrisField_.spawnSlideSparks(sp, debrisRng_);
                        }
                    }
                    continue;
                }
                // Slid off the flight-deck edge: detach from carrier and hand off to JoltPhysics 6-DOF plunge into the ocean!
                e->wreckOnCarrierDeck = false;
                e->wreckCarrierId = effects::kNoCarrier;
                e->wreckPlungedOverboard = true;
                dst.groundSliding = true;
                if (e->slideWreckBodyId == 0) {
                    GroundWreckSpawn gws;
                    gws.ownerVehicleId = e->info.id;
                    std::copy_n(posEcefArr, 3, gws.positionEcef);
                    gws.velocityEcef[0] = worldVel.x; gws.velocityEcef[1] = worldVel.y; gws.velocityEcef[2] = worldVel.z;
                    gws.normalEcef[0] = normal.x; gws.normalEcef[1] = normal.y; gws.normalEcef[2] = normal.z;
                    std::copy_n(Rworld, 9, gws.rotationBodyToEcef);
                    gws.halfExtentsM[0] = std::max(e->slideSizeScale * 4.5, 1.0);
                    gws.halfExtentsM[1] = std::max(e->slideSizeScale * 3.0, 0.8);
                    gws.halfExtentsM[2] = std::max(e->slideMinBellyCgM, 0.4);
                    gws.massKg = std::max(e->slideMassKg, 0.02);
                    gws.bankKickDeg = 28.0;
                    gws.surface = ms::damage::SurfaceKind::Water;
                    e->slideWreckBodyId = debrisField_.spawnGroundWreck(gws, baseGround_.get(), debrisRng_);
                }
            }
        }
        // 2. B-54 JoltPhysics 6-DOF ground-wreck belly-slide / overboard plunge deceleration along real ocean/DEM heightfield
        // (hullRetired vehicles are removed cleanly by retireDestroyedVehicles(); only intact sliding/plunging wrecks remain here).
        if ((!lw && !e->wreckPlungedOverboard) || !e->slidePoseActive || !dst.groundSliding) continue;
        ms::damage::V3 pos = v3(e->slidePositionEcef);
        ms::damage::V3 vel = v3(e->slideVelocityEcef);
        ms::damage::V3 normal = ms::damage::normalized(v3(e->slideNormalEcef));
        double nextSpeed = 0.0;
        double liveAglM = 0.0;
        if (e->slideWreckBodyId != 0) {
            double wp[3], wv[3], wr[9], we[3];
            if (debrisField_.queryGroundWreck(e->slideWreckBodyId, wp, wv, wr, we)) {
                pos = v3(wp);
                vel = v3(wv);
                nextSpeed = ms::damage::length(vel);
                double lat = 0.0, lon = 0.0, h = 0.0;
                ms::damage::geodetic(pos, lat, lon, h);
                const sim::GroundProvider* terrainProv = baseGround_ ? baseGround_.get() : ground_.get();
                const double groundH = terrainProv ? terrainProv->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
                const ms::damage::V3 up{cl * co, cl * so, sl};
                const ms::damage::V3 north{-sl * co, -sl * so, cl}, east{-so, co, 0.0}, down = up * (-1.0);
                normal = terrainNormalAt(lat, lon);
                const double cosSlope = std::clamp(ms::damage::dot(normal, up), 0.35, 1.0);
                // Per-aircraft belly clearance projected along the local mountain/ground slope normal!
                const double minBellyCgM = std::max(e->slideMinBellyCgM, 0.04) / cosSlope;
                if (h < groundH + minBellyCgM) {
                    pos += up * (groundH + minBellyCgM - h);
                    h = groundH + minBellyCgM;
                }
                liveAglM = std::max(0.0, h - groundH);

                // Overboard carrier wreck hitting the ocean surface: genuine hydrodynamic water splash + instant fire quench!
                if (e->wreckPlungedOverboard && groundH <= 0.25 && liveAglM <= minBellyCgM + 0.65) {
                    e->wreckPlungedOverboard = false;
                    dst.surface = ms::damage::SurfaceKind::Water;
                    dst.tier = ms::damage::DestructionTier::WaterImpact;
                    dst.wreckFuelKg = 0.0;
                    dst.wreckBurnRateKgS = 0.0;
                    if (e->wreckFireUntilS > 0.0) {
                        engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->wreckFireName));
                        e->wreckFireUntilS = 0.0;
                    }
                    const double splPos[3] = {pos.x, pos.y, pos.z};
                    const double splVel[3] = {vel.x, vel.y, vel.z};
                    debrisField_.spawnWaterPlungeSplash(e->info.id, splPos, splVel, e->slideMassKg, e->slideSizeScale, debrisRng_);
                }
                std::copy_n(wr, 9, e->slideState.rotationBodyToEcef);
                std::copy_n(we, 3, e->slideState.eulerRad);
                for (int k = 0; k < 3; ++k) {
                    e->slidePositionEcef[k] = (&pos.x)[k];
                    e->slideVelocityEcef[k] = (&vel.x)[k];
                    e->slideNormalEcef[k] = (&normal.x)[k];
                    e->slideState.positionEcef[k] = (&pos.x)[k];
                }
                e->slideState.latitudeRad = lat;
                e->slideState.longitudeRad = lon;
                e->slideState.altitudeMslM = h;
                e->slideState.altitudeAglM = liveAglM;
                e->slideState.velocityNedMs[0] = ms::damage::dot(vel, north);
                e->slideState.velocityNedMs[1] = ms::damage::dot(vel, east);
                e->slideState.velocityNedMs[2] = ms::damage::dot(vel, down);
                // Keep velocityBodyMs strictly synchronized so Flow fire-sweep reads real sliding motion (no polka-dot beads!).
                const ms::damage::V3 bodyVel = unrotate(e->slideState, vel);
                e->slideState.velocityBodyMs[0] = bodyVel.x;
                e->slideState.velocityBodyMs[1] = bodyVel.y;
                e->slideState.velocityBodyMs[2] = bodyVel.z;
                e->slideState.airspeedTrueMs = nextSpeed;
                e->slideState.simTime = simTime_;
                dst.slideSpeedMs = nextSpeed;
            }
        }
        const bool inContactWithSurface = !e->wreckPlungedOverboard && (liveAglM <= e->slideMinBellyCgM + 1.2);
        if (nextSpeed > 4.0) {
            if (inContactWithSurface) {
                e->slideSparkAccumS += dt;
                if (e->slideSparkAccumS >= 0.055) {
                    e->slideSparkAccumS = 0.0;
                    SlideSparkSpawn sp;
                    sp.ownerVehicleId = e->info.id;
                    std::copy_n(e->slidePositionEcef, 3, sp.positionEcef);
                    std::copy_n(e->slideVelocityEcef, 3, sp.velocityEcef);
                    sp.normalEcef[0] = normal.x; sp.normalEcef[1] = normal.y; sp.normalEcef[2] = normal.z;
                    const bool isBurningWreck = (dst.wreckBurnRateKgS > 0.0 && dst.wreckFuelKg > 0.0);
                    sp.sizeScale = e->slideSizeScale;
                    sp.massKg = e->slideMassKg;
                    sp.surface = dst.surface;
                    // Low-energy non-burning belly slide on soil kicks up dirt dust without incandescent fireworks.
                    sp.suppressSparks = (nextSpeed < 24.0) || (!isBurningWreck && dst.surface == ms::damage::SurfaceKind::Soil && nextSpeed < 85.0);
                    sp.burning = isBurningWreck;
                    debrisField_.spawnSlideSparks(sp, debrisRng_);
                }
            }
        } else if (!e->wreckPlungedOverboard) {
            for (int k = 0; k < 3; ++k) {
                e->slideVelocityEcef[k] = 0.0;
                e->slideState.velocityNedMs[k] = 0.0;
                e->slideState.velocityBodyMs[k] = 0.0;
            }
            e->slideState.airspeedTrueMs = 0.0;
            dst.groundSliding = false;
            dst.slideSpeedMs = 0.0;
        }
    }
}

} // namespace fsim::session
