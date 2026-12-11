#include "World.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/pnt/PntReceiver.h"
#include "simulation/mission_systems/rf/Path.h"
#include "simulation/mission_systems/weapon/TrackKinematics.h"
#include "simulation/runtime/services/AgentRules.h"
#include "simulation/mission_systems/weapon/NavigationConfigurationV2.h"
#include "simulation/flight/JsbsimModel.h"
#include "foundation/core/Geodesy.h"
#include <algorithm>
#include <array>
#include <stdexcept>
#include <atomic>
#include <cmath>

namespace fsim::session {
namespace {
ms::weapon::NavigationStrapdownInputV2 nativeNavigationInputV2(const sim::VehicleState& state,double time,bool gnss) {
    using V=ms::weapon::V3;
    ms::weapon::NavigationStrapdownInputV2 in;in.timeS=time;in.gnssAvailable=gnss;
    in.position={state.positionEcef[0],state.positionEcef[1],state.positionEcef[2]};
    double velocity[3];ms::geom::velocityEcef(state,velocity);in.velocity={velocity[0],velocity[1],velocity[2]};
    const auto* c=state.rotationBodyToEcef;
    in.bodyToEcef={V{c[0],c[3],c[6]},V{c[1],c[4],c[7]},V{c[2],c[5],c[8]}};
    const auto* w=state.angularRateBodyRadS;const auto* v=state.velocityBodyMs;const auto* a=state.accelerationBodyMs2;
    in.angularRateBodyRelativeEcefRadS={w[0],w[1],w[2]};
    // GetUVWdot is the derivative of ECEF-relative velocity RESOLVED in
    // rotating body axes. Resolve du/dt + omega_body/ECEF x u to ECEF.
    const double body[3]={a[0]+w[1]*v[2]-w[2]*v[1],a[1]+w[2]*v[0]-w[0]*v[2],a[2]+w[0]*v[1]-w[1]*v[0]};
    in.acceleration={c[0]*body[0]+c[1]*body[1]+c[2]*body[2],
        c[3]*body[0]+c[4]*body[1]+c[5]*body[2],c[6]*body[0]+c[7]*body[1]+c[8]*body[2]};
    return in;
}
ms::weapon::NavigationStrapdownInputV2 nativeNavigationInputV2(const sim::JsbsimModel::NavigationReadV2& state,double time,bool gnss) noexcept {
    using V=ms::weapon::V3;
    ms::weapon::NavigationStrapdownInputV2 in;in.timeS=time;in.gnssAvailable=gnss;
    in.position={state.positionEcef[0],state.positionEcef[1],state.positionEcef[2]};
    const auto* c=state.rotationBodyToEcef;const auto* v=state.velocityBodyMs;
    in.velocity={c[0]*v[0]+c[1]*v[1]+c[2]*v[2],c[3]*v[0]+c[4]*v[1]+c[5]*v[2],c[6]*v[0]+c[7]*v[1]+c[8]*v[2]};
    in.bodyToEcef={V{c[0],c[3],c[6]},V{c[1],c[4],c[7]},V{c[2],c[5],c[8]}};
    const auto* w=state.angularRateBodyRadS;const auto* a=state.accelerationBodyMs2;
    in.angularRateBodyRelativeEcefRadS={w[0],w[1],w[2]};
    const double body[3]={a[0]+w[1]*v[2]-w[2]*v[1],a[1]+w[2]*v[0]-w[0]*v[2],a[2]+w[0]*v[1]-w[1]*v[0]};
    in.acceleration={c[0]*body[0]+c[1]*body[1]+c[2]*body[2],
        c[3]*body[0]+c[4]*body[1]+c[5]*body[2],c[6]*body[0]+c[7]*body[1]+c[8]*body[2]};
    return in;
}
bool estimate(const ms::FusedEntityV1& entity,double now,sim::VehicleState& state) {
    if(entity.state==ms::FusionStateV1::Lost||now>entity.validUntilS||entity.timeS>now)return false;
    const auto dt=now-entity.timeS;
    for(int k=0;k<3;++k)state.positionEcef[k]=entity.stateEcef[2*k]+dt*entity.stateEcef[2*k+1];
    const double x=state.positionEcef[0],y=state.positionEcef[1],z=state.positionEcef[2];
    constexpr double a=6378137.,e2=.0066943799901413165;
    const double lon=std::atan2(y,x),p=std::hypot(x,y);
    double lat=std::atan2(z,p*(1.-e2));
    for(int k=0;k<6;++k){const double sl=std::sin(lat);const double n=a/std::sqrt(1.-e2*sl*sl);lat=std::atan2(z+e2*n*sl,p);}
    const double sl=std::sin(lat),cl=std::cos(lat),so=std::sin(lon),co=std::cos(lon);
    const double n=a/std::sqrt(1.-e2*sl*sl);
    const double height=p*cl+(z+e2*n*sl)*sl-n;
    state.latitudeRad=lat;state.longitudeRad=lon;state.altitudeMslM=height;
    const double vx=entity.stateEcef[1],vy=entity.stateEcef[3],vz=entity.stateEcef[5];
    state.velocityNedMs[0]=-sl*co*vx-sl*so*vy+cl*vz;
    state.velocityNedMs[1]=-so*vx+co*vy;state.velocityNedMs[2]=-cl*co*vx-cl*so*vy-sl*vz;
    state.eulerRad[2]=std::atan2(state.velocityNedMs[1],state.velocityNedMs[0]);
    state.eulerRad[1]=std::atan2(-state.velocityNedMs[2],std::hypot(state.velocityNedMs[0],state.velocityNedMs[1]));
    state.airspeedTrueMs=std::hypot(std::hypot(vx,vy),vz);
    return ms::weapon::completeTrackKinematics(state);
}
}
std::shared_ptr<WeaponLinkAccess> World::weaponLinkAccessV1() {
    if(!weaponLinkAccess_) {
        static std::atomic<std::uint64_t> next{1};
        weaponLinkAccess_=std::make_shared<WeaponLinkAccess>();weaponLinkAccess_->world=this;
        if(!weaponLinkInstance_)weaponLinkInstance_=next.fetch_add(1);
    }
    return weaponLinkAccess_;
}
std::optional<ms::FusedEntityV1> World::fusedWeaponInputV1(std::uint32_t owner,std::uint32_t target) const {
    const auto* d=designation(target);if(!d||d->owner!=owner||d->retiredV1)return std::nullopt;
    for(const auto& entity:fusedTracksV1(owner)) {
        if(d->fusedEntityV1&&entity.id==d->fusedEntityV1)return entity;
        if(!d->fusedEntityV1)for(const auto& source:entity.sources)
            if(source.payload==d->payload&&source.track==d->track&&
               ((d->source==comm::kNoSystem&&source.kind==ms::FusionSourceKindV1::LocalRadar)||
                (d->source!=comm::kNoSystem&&source.kind==ms::FusionSourceKindV1::DeliveredLink&&source.system==d->source)))return entity;
    }
    return std::nullopt;
}
std::uint32_t World::designateFusedV1(std::uint32_t owner,std::uint64_t instance,std::uint64_t entityId) {
    if(instance!=weaponLinkInstance_||!entry(owner)||designations_.size()>=4096)return 0;
    for(const auto& entity:fusedTracksV1(owner))if(entity.id==entityId) {
        sim::VehicleState state{};if(!estimate(entity,simTime_,state))return 0;
        Designation d;d.id=kDesignations+static_cast<std::uint32_t>(designations_.size())+1;
        d.owner=owner;d.fusedEntityV1=entityId;d.valid=true;d.estimate=state;designations_.push_back(d);return d.id;
    }
    return 0;
}
bool World::resolveFusedWeaponTargetV1(std::uint32_t owner,std::uint32_t target,sim::VehicleState& out)const {
    const auto input=fusedWeaponInputV1(owner,target);return input&&estimate(*input,simTime_,out);
}
std::vector<ms::FusedDesignationV1> World::fusedDesignationsV1(std::uint32_t owner)const {
    std::vector<ms::FusedDesignationV1> out;
    for(const auto& d:designations_)if(d.owner==owner&&d.fusedEntityV1)out.push_back({d.id,d.fusedEntityV1,d.valid});
    return out;
}
void World::bindWeaponLinkV1(Entry& weapon,const Entry& launcher,const ms::StoreCard& card,const ms::weapon::Spec& spec) {
    weaponLinkAccessV1();
    ms::WeaponLinkProfileV1 profile;
    profile.directionSource="No modeled radio fitted/energized for this released store; no return capability inferred";
    const bool energized=weapon.guidance&&!weapon.origin.jettisoned;
    if(energized&&(spec.launcherUpdates||(card.storeClass=="sam"&&spec.seeker=="active_radar"))) {
        profile.direction=ms::WeaponLinkDirectionV1::Uplink;
        profile.directionSource=spec.launcherUpdates
            ? "Engineering receive fit: authored guidance_capabilities.launcher_updates; return capability unknown"
            : "Surface-to-air midcourse RF uplink: SAM battery radar-to-interceptor datalink";
    }
    // Exact variants and integrations only. Sources establish direction, not
    // proprietary payload fields, frequencies, rates or fitted performance.
    const auto& type=launcher.info.type;
    if(energized&&card.id=="aim-120d"&&type=="jsbsim:f16c") {
        profile.direction=ms::WeaponLinkDirectionV1::TwoWay;
        profile.directionSource="AIM-120D direction: DoD FY2026 Weapons.pdf; F-16 integration: AFMC 2012-02-13 Edwards Red Flag (F-16 M6.1+); payload/timing are engineering assumptions";
    }
    if(energized&&card.id=="meteor"&&type=="jsbsim:gripen") {
        profile.direction=ms::WeaponLinkDirectionV1::TwoWay;
        profile.directionSource="Meteor/Gripen C-D two-way direction: Saab 2010 future-missile-system-for-gripen; repository gripen XML identifies JAS39C; payload/timing are engineering assumptions";
    }
    WeaponBinding b;b.owner=launcher.info.id;b.activity=weapon.origin.activity;b.target=weapon.origin.target;b.generation=weapon.info.generation;
    if(const auto* a=launcher.ms.activity(b.activity))b.controller=a->controller;
    b.channel=std::make_unique<ms::weapon::WeaponChannelV1>(profile,Rng::forVehicle(options_.seed,0x574C4E4Bull,weapon.info.id).next());
    if(weapon.guidance) {
        std::optional<ms::weapon::NavigationStrapdownConfigV2> selected;std::string error;
        if(!ms::weapon::navigationConfigurationV2(card,selected,error))throw std::runtime_error(error);
        const auto seed=Rng::forVehicle(options_.seed,0x574E4156ull,weapon.info.id).next();
        const auto& own=pool_->states()[weapon.slot];
        const bool releaseGnss=launcher.sensed.gnssValid;
        if(selected) {
            b.strapdownNavigation=std::make_unique<ms::weapon::NavigationStrapdownV2>(*selected,seed);
            if(!b.strapdownNavigation->initialize(nativeNavigationInputV2(own,simTime_,releaseGnss)))
                throw std::runtime_error("Own strapdown navigation initialization refused native release pose");
            b.navigationCapturesV2.reset(nativeNavigationInputV2(own,simTime_,releaseGnss));
        } else {
            ms::weapon::NavigationConfigV1 navigationConfig;
            navigationConfig.gnssAiding = (card.id == "aim-120d" || card.seeker == "ins_gps");
            b.navigation=std::make_unique<ms::weapon::NavigationV1>(navigationConfig,seed);
            const auto input=nativeNavigationInputV2(own,simTime_,releaseGnss);
            ms::weapon::NavigationInputV1 legacy;legacy.timeS=input.timeS;legacy.position=input.position;legacy.velocity=input.velocity;legacy.gnssAvailable=releaseGnss;
            b.navigation->initialize(legacy);
        }
        b.navigationVelocity=nativeNavigationInputV2(own,simTime_,releaseGnss).velocity;b.navigationTimeS=simTime_;
    }
    weaponLinksV1_.emplace(weapon.info.id,std::move(b));
}
ms::weapon::WeaponLinkPathV1 World::weaponLinkPathV1(const Entry& a,const Entry& b,const ms::WeaponLinkProfileV1& profile)const {
    const auto states=pool_->states();
    const auto& x=states[a.slot];const auto& y=states[b.slot];
    const double d[3]={y.positionEcef[0]-x.positionEcef[0],y.positionEcef[1]-x.positionEcef[1],y.positionEcef[2]-x.positionEcef[2]};
    const double slantRangeM=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
    // A crashed/destroyed launching platform cannot transmit midcourse datalink guidance or receive weapon feedback.
    if((a.info.role!=ms::Role::Weapon&&(x.crashed||x.diverged))||
       (b.info.role!=ms::Role::Weapon&&(y.crashed||y.diverged))) {
        return {slantRangeM,false};
    }
    const double rangeClamped=std::max(1.0,slantRangeM);
    const double freeSpaceDb=20.0*std::log10(4.0*3.14159265358979323846*rangeClamped*profile.frequencyHz/299792458.0);
    const bool forward=a.info.id<b.info.id;
    const PathKey key{forward?a.info.id:b.info.id,forward?b.info.id:a.info.id,profile.frequencyHz};
    bool cached=false;
    double excessDb=0.0;
    bool masked=false;
    if(const PathExcess* hit=pathExcess_.find(key);hit&&simTime_-hit->timeS<0.25) {
        cached=true;excessDb=hit->excessDb;masked=hit->terrainMasked;
    }
    bool clear=false;
    double totalDb=freeSpaceDb+excessDb;
    if(!cached) {
        ms::rf::PathOptions options;options.frequencyHz=profile.frequencyHz;options.ground=ground_.get();options.skipLossIfMasked=true;
        applyEnvironmentRain(options);
        const ms::rf::Terminal tA{x.latitudeRad,x.longitudeRad,x.altitudeMslM};
        const ms::rf::Terminal tB{y.latitudeRad,y.longitudeRad,y.altitudeMslM};
        const auto path=forward?ms::rf::computePath(tA,tB,options):ms::rf::computePath(tB,tA,options);
        masked=path.terrainMasked||path.mode!=ms::rf::PathMode::LineOfSight||!std::isfinite(path.totalDb);
        excessDb=masked?0.0:std::max(0.0,path.totalDb-path.freeSpaceDb);
        totalDb=freeSpaceDb+excessDb;
        clear=!masked&&std::isfinite(path.slantRangeM);
        pathExcess_.put(key,{simTime_,excessDb,masked,!masked});
    } else {
        clear=!masked&&std::isfinite(slantRangeM);
    }
    if(clear&&std::isfinite(totalDb)) {
        // Complete weapon midcourse datalink RF link budget (Torrieri / Poisel / ITU-R P.528/P.676/P.838-3):
        //   - Always evaluates thermal receiver noise floor N_th = k_B * T0 * F * R_b against full
        //     FSPL + atmospheric gas/rain/diffraction loss `totalDb` (even when unjammed).
        //   - Models physical missile aft-hemisphere flush tail-cone datalink patch antenna pattern
        //     (0 dBi in aft hemisphere toward launching aircraft, smooth roll-off to -14 dBi in forward
        //     hemisphere shielded by the metallic rocket motor / warhead / seeker bulkhead).
        //   - Combines thermal noise and post-despreading spread-spectrum jammer power linearly for true SINR.
        auto weaponAftAntennaGainDbi=[](const sim::VehicleState& st,const double dirToOther[3]) noexcept -> double {
            const bool isDefaultUnsetAttitude=
                (st.eulerRad[0]==0.0&&st.eulerRad[1]==0.0&&st.eulerRad[2]==0.0&&
                 st.rotationBodyToEcef[0]==1.0&&st.rotationBodyToEcef[4]==1.0&&st.rotationBodyToEcef[8]==1.0&&
                 st.rotationBodyToEcef[1]==0.0&&st.rotationBodyToEcef[2]==0.0&&st.rotationBodyToEcef[3]==0.0&&
                 st.rotationBodyToEcef[5]==0.0&&st.rotationBodyToEcef[6]==0.0&&st.rotationBodyToEcef[7]==0.0);
            if(isDefaultUnsetAttitude)return 0.0;
            const double fx=st.rotationBodyToEcef[0],fy=st.rotationBodyToEcef[3],fz=st.rotationBodyToEcef[6];
            const double fn=std::sqrt(fx*fx+fy*fy+fz*fz);
            if(!(fn>1e-6))return 0.0;
            const double cosAft=std::clamp(-(fx*dirToOther[0]+fy*dirToOther[1]+fz*dirToOther[2])/fn,-1.0,1.0);
            if(cosAft>=0.0)return 0.0;
            return -14.0*std::pow(-cosAft,1.5);
        };
        constexpr double kLinkTxPowerW=50.0;       // Weapon datalink transmitter power (W)
        constexpr double kLinkTxGainDbi=3.0;       // Launch platform / weapon antenna nominal gain (dBi)
        constexpr double kLinkRxGainDbi=0.0;       // Nominal receive antenna gain (dBi)
        constexpr double kProcessingGainDb=15.0;   // Spread-spectrum / coding anti-jam processing gain (dB)
        constexpr double kRequiredSinrDb=10.0;     // Minimum post-processing Eb/(N0+J0) for packet decode (dB)
        constexpr double kThermalKt0Dbw=-203.9772348283416; // 10*log10(k_B * 290 K)
        constexpr double kRxNoiseFigureDb=6.0;     // Tactical airborne/missile datalink front-end NF (dB)

        const double invSlant=1.0/rangeClamped;
        const double dirAToB[3]={d[0]*invSlant,d[1]*invSlant,d[2]*invSlant};
        const double dirBToA[3]={-dirAToB[0],-dirAToB[1],-dirAToB[2]};
        const double txAftGainDbi=(a.info.role==ms::Role::Weapon)?weaponAftAntennaGainDbi(x,dirAToB):0.0;
        const double rxAftGainDbi=(b.info.role==ms::Role::Weapon)?weaponAftAntennaGainDbi(y,dirBToA):0.0;
        const double sigDbw=10.0*std::log10(kLinkTxPowerW)+kLinkTxGainDbi+txAftGainDbi+kLinkRxGainDbi+rxAftGainDbi-totalDb;
        const double infoRateHz=std::max(2400.0,profile.dataRateBps);
        const double thermalNoiseDbw=kThermalKt0Dbw+kRxNoiseFigureDb+10.0*std::log10(infoRateHz);
        const double thermalNoiseW=std::pow(10.0,thermalNoiseDbw/10.0);

        double totalEffJamW=0.0;
        const std::vector<ms::Emission>* jammersPtr=&noiseJammers_;
        if(emissions_.empty()) {
            gatherActiveEaEmissions(states,eaGatherBuf_);
            jammersPtr=&eaGatherBuf_;
        }
        if(!jammersPtr->empty()) {
            // Spread-spectrum bandwidth W_ss = B_ch * 10^(G_p/10); post-despreading effective jammer power in B_ch is
            // J_eff = P_rx_in_spread / G_p = P_rx_in_spread * (B_ch / W_ss), avoiding barrage double-discounting.
            const double rxBwHz=std::max(1.0e6,profile.dataRateBps*2.0);
            const double gpLin=std::pow(10.0,kProcessingGainDb/10.0);
            const double spreadBwHz=rxBwHz*gpLin;
            const double ssLo=profile.frequencyHz-0.5*spreadBwHz;
            const double ssHi=profile.frequencyHz+0.5*spreadBwHz;
            for(const ms::Emission& em:*jammersPtr) {
                if(em.mode!=ms::EmitterMode::Jammer||!em.state||em.deceptionMode!=ms::EaDeceptionModeV1::Noise)continue;
                if(em.entity==a.info.id||em.entity==b.info.id)continue;
                const double jBwHz=std::max(1.0,em.bandwidthHz);
                const double jLo=em.frequencyHz-0.5*jBwHz;
                const double jHi=em.frequencyHz+0.5*jBwHz;
                const double ovSpreadHz=std::min(jHi,ssHi)-std::max(jLo,ssLo);
                if(!(ovSpreadHz>0.0))continue;
                const double jdx=y.positionEcef[0]-em.state->positionEcef[0];
                const double jdy=y.positionEcef[1]-em.state->positionEcef[1];
                const double jdz=y.positionEcef[2]-em.state->positionEcef[2];
                const double jRange=std::max(1.0,std::sqrt(jdx*jdx+jdy*jdy+jdz*jdz));
                const double jFspl=20.0*std::log10(4.0*3.14159265358979323846*jRange*profile.frequencyHz/299792458.0);
                const bool jFwd=em.entity<b.info.id;
                const PathKey jKey{jFwd?em.entity:b.info.id,jFwd?b.info.id:em.entity,profile.frequencyHz};
                bool jHit=false,jMasked=false;
                double jExcess=0.0;
                if(const PathExcess* hit=pathExcess_.find(jKey);hit&&simTime_-hit->timeS<0.25) {
                    jHit=true;jExcess=hit->excessDb;jMasked=hit->terrainMasked;
                }
                if(!jHit) {
                    ms::rf::PathOptions options;options.frequencyHz=profile.frequencyHz;options.ground=ground_.get();options.skipLossIfMasked=true;
                    applyEnvironmentRain(options);
                    const ms::rf::Terminal jA{em.state->latitudeRad,em.state->longitudeRad,em.state->altitudeMslM};
                    const ms::rf::Terminal jB{y.latitudeRad,y.longitudeRad,y.altitudeMslM};
                    const auto jPath=jFwd?ms::rf::computePath(jA,jB,options):ms::rf::computePath(jB,jA,options);
                    jMasked=jPath.terrainMasked||!std::isfinite(jPath.totalDb);
                    jExcess=jMasked?0.0:std::max(0.0,jPath.totalDb-jPath.freeSpaceDb);
                    pathExcess_.put(jKey,{simTime_,jExcess,jMasked,!jMasked});
                }
                if(jMasked)continue;
                const double txGainDbi=em.gainTowardsDbi(y.positionEcef);
                const double dirBToJam[3]={-jdx/jRange,-jdy/jRange,-jdz/jRange};
                const double jRxGainDbi=kLinkRxGainDbi+((b.info.role==ms::Role::Weapon)?weaponAftAntennaGainDbi(y,dirBToJam):0.0);
                const double rxTotalW=em.powerW*std::pow(10.0,(txGainDbi+jRxGainDbi-(jFspl+jExcess))/10.0);
                const double rxInSpreadW=rxTotalW*std::clamp(ovSpreadHz/jBwHz,0.0,1.0);
                if(rxInSpreadW>0.0&&std::isfinite(rxInSpreadW))totalEffJamW+=rxInSpreadW/gpLin;
            }
        }
        const double totalNoiseAndJamDbw=10.0*std::log10(std::max(thermalNoiseW+totalEffJamW,1e-30));
        if(sigDbw-totalNoiseAndJamDbw<kRequiredSinrDb)clear=false;
    }
    return {slantRangeM,clear};
}
void World::evaluateWeaponGnssJamming() {
    if(weaponLinksV1_.empty())return;
    const auto states=pool_->states();
    bool anyLiveWeapon=false;
    for(const auto& pair:weaponLinksV1_) {
        const Entry* w=entry(pair.first);
        if(w&&!w->weaponEnded&&w->slot<states.size()){anyLiveWeapon=true;break;}
    }
    if(!anyLiveWeapon)return;

    constexpr double kGpsL1Hz=1.57542e9;
    constexpr double kGpsL2Hz=1.22760e9;
    constexpr double kGpsBwHz=20.46e6;          // IS-GPS-200 P(Y)-code null-to-null bandwidth
    constexpr double kCarrierDbw=-160.0;        // IS-GPS-200 nominal military received carrier power (dBW)
    constexpr double kNoiseFigureDb=3.0;
    constexpr double kAntiJamDb=24.0;           // Military SAASM processing gain margin (Groves Eq. 8.35)
    constexpr double kLockThresholdDbHz=22.0;   // Code/carrier tracking lock threshold (dB-Hz)

    gatherActiveEaEmissions(states,eaGatherBuf_);
    std::array<const ms::Emission*,64> gnssJammers{};
    std::size_t gnssJammerCount=0;
    for(const ms::Emission& em:eaGatherBuf_) {
        if(gnssJammerCount>=gnssJammers.size())break;
        if(em.mode!=ms::EmitterMode::Jammer||!em.state||em.deceptionMode!=ms::EaDeceptionModeV1::Noise)continue;
        if(ms::ea::spectralOverlap(em.frequencyHz,em.bandwidthHz,kGpsL1Hz,kGpsBwHz)>0.0||
           ms::ea::spectralOverlap(em.frequencyHz,em.bandwidthHz,kGpsL2Hz,kGpsBwHz)>0.0) {
            gnssJammers[gnssJammerCount++]=&em;
        }
    }
    for(auto& pair:weaponLinksV1_) {
        Entry* w=entry(pair.first);
        if(!w||w->weaponEnded||w->slot>=states.size())continue;
        const auto& ws=states[w->slot];
        // RTCA DO-228 dorsal hemispherical GNSS antenna zenith & attitude sky-shadowing:
        // Body +Z is down, so dorsal antenna zenith is -body_z in ECEF = (-R[2], -R[5], -R[8]).
        const double sl=std::sin(ws.latitudeRad),cl=std::cos(ws.latitudeRad);
        const double so=std::sin(ws.longitudeRad),co=std::cos(ws.longitudeRad);
        const double earthUp[3]={cl*co,cl*so,sl};
        double dorsalUp[3]={-ws.rotationBodyToEcef[2],-ws.rotationBodyToEcef[5],-ws.rotationBodyToEcef[8]};
        const double duNorm=std::sqrt(dorsalUp[0]*dorsalUp[0]+dorsalUp[1]*dorsalUp[1]+dorsalUp[2]*dorsalUp[2]);
        const bool isDefaultUnsetAttitude=
            (ws.eulerRad[0]==0.0&&ws.eulerRad[1]==0.0&&ws.eulerRad[2]==0.0&&
             ws.rotationBodyToEcef[0]==1.0&&ws.rotationBodyToEcef[4]==1.0&&ws.rotationBodyToEcef[8]==1.0&&
             ws.rotationBodyToEcef[1]==0.0&&ws.rotationBodyToEcef[2]==0.0&&ws.rotationBodyToEcef[3]==0.0&&
             ws.rotationBodyToEcef[5]==0.0&&ws.rotationBodyToEcef[6]==0.0&&ws.rotationBodyToEcef[7]==0.0);
        if(!isDefaultUnsetAttitude&&duNorm>0.5&&std::isfinite(duNorm)) {
            dorsalUp[0]/=duNorm;dorsalUp[1]/=duNorm;dorsalUp[2]/=duNorm;
        } else {
            dorsalUp[0]=earthUp[0];dorsalUp[1]=earthUp[1];dorsalUp[2]=earthUp[2];
        }
        const double cosZenith=std::clamp(dorsalUp[0]*earthUp[0]+dorsalUp[1]*earthUp[1]+dorsalUp[2]*earthUp[2],-1.0,1.0);
        const double skyLossDb=ms::pnt::dorsalGnssSkyLossDb(cosZenith);

        double j0L1=0.0,j0L2=0.0;
        for(std::size_t ji=0;ji<gnssJammerCount;++ji) {
            const ms::Emission* em=gnssJammers[ji];
            if(em->entity==w->info.id)continue;
            const double ov1=ms::ea::spectralOverlap(em->frequencyHz,em->bandwidthHz,kGpsL1Hz,kGpsBwHz);
            const double ov2=ms::ea::spectralOverlap(em->frequencyHz,em->bandwidthHz,kGpsL2Hz,kGpsBwHz);
            const double txGain=em->gainTowardsDbi(ws.positionEcef);
            if(ov1>0.0||ov2>0.0) {
                const double dx=ws.positionEcef[0]-em->state->positionEcef[0];
                const double dy=ws.positionEcef[1]-em->state->positionEcef[1];
                const double dz=ws.positionEcef[2]-em->state->positionEcef[2];
                const double slant=std::max(1.0,std::sqrt(dx*dx+dy*dy+dz*dz));
                // Direction from weapon toward jammer: (-dx, -dy, -dz) / slant; elevation above weapon dorsal plane
                const double sinJamEl=std::clamp((-dx*dorsalUp[0]-dy*dorsalUp[1]-dz*dorsalUp[2])/slant,-1.0,1.0);
                const double rxGainDbi=ms::pnt::dorsalGnssAntennaGainDbi(std::asin(sinJamEl));
                const bool highAlt=(em->state->altitudeAglM>500.0&&ws.altitudeAglM>500.0);
                const std::uint32_t idLo=std::min(em->entity,w->info.id),idHi=std::max(em->entity,w->info.id);
                const double kTtlS=highAlt?0.25:0.0;
                bool hit1=false,hit2=false,masked1=false,masked2=false;
                double excess1=0.0,excess2=0.0;
                const PathKey key1{idLo,idHi,kGpsL1Hz},key2{idLo,idHi,kGpsL2Hz};
                if(kTtlS>0.0) {
                    if(ov1>0.0) {
                        if(const PathExcess* hit=pathExcess_.find(key1);hit&&simTime_-hit->timeS<kTtlS)
                            hit1=true,excess1=hit->excessDb,masked1=hit->terrainMasked;
                    }
                    if(ov2>0.0) {
                        if(const PathExcess* hit=pathExcess_.find(key2);hit&&simTime_-hit->timeS<kTtlS)
                            hit2=true,excess2=hit->excessDb,masked2=hit->terrainMasked;
                    }
                }
                const bool need1=(ov1>0.0&&!hit1),need2=(ov2>0.0&&!hit2);
                if(need1||need2) {
                    const ms::rf::Terminal txTerm{em->state->latitudeRad,em->state->longitudeRad,em->state->altitudeMslM};
                    const ms::rf::Terminal rxTerm{ws.latitudeRad,ws.longitudeRad,ws.altitudeMslM};
                    const double dGround=geo::distanceM(txTerm.latitudeRad,txTerm.longitudeRad,rxTerm.latitudeRad,rxTerm.longitudeRad);
                    double stackProf[2001];
                    const double* profPtr=nullptr;
                    int profN=3;
                    double profSpacing=1.0;
                    double flatH=0.0;
                    if(ground_&&dGround>0.0&&std::isfinite(ground_->resolutionM())) {
                        const double step=std::max(30.0,std::min(ground_->resolutionM(),1000.0));
                        profN=std::clamp(static_cast<int>(std::ceil(dGround/step))+1,3,2001);
                        profSpacing=dGround/static_cast<double>(profN-1);
                        std::fill_n(stackProf,profN,0.0);
                        ground_->profile(txTerm.latitudeRad,txTerm.longitudeRad,rxTerm.latitudeRad,rxTerm.longitudeRad,profN,profSpacing,stackProf);
                        profPtr=stackProf;
                    } else if(dGround>0.0) {
                        flatH=ground_?std::max(0.0,ground_->pointHeightAboveEllipsoidM(txTerm.latitudeRad,txTerm.longitudeRad)):0.0;
                        profN=std::clamp(static_cast<int>(std::ceil(dGround/30.0))+1,3,2001);
                        profSpacing=dGround/static_cast<double>(profN-1);
                    }
                    if(need1) {
                        ms::rf::PathOptions po;po.frequencyHz=kGpsL1Hz;po.ground=ground_.get();po.skipLossIfMasked=true;
                        applyEnvironmentRain(po);
                        const auto p=ms::rf::computePathFromProfile(txTerm,rxTerm,po,profPtr,profN,profSpacing,flatH);
                        masked1=p.terrainMasked||!std::isfinite(p.totalDb)||!std::isfinite(p.freeSpaceDb);
                        excess1=masked1?0.0:std::max(0.0,p.totalDb-p.freeSpaceDb);
                        if(kTtlS>0.0){pathExcess_.put(key1,{simTime_,excess1,masked1,!masked1});}
                    }
                    if(need2) {
                        if(need1&&masked1) {
                            masked2=true;excess2=0.0;
                        } else {
                            ms::rf::PathOptions po;po.frequencyHz=kGpsL2Hz;po.ground=ground_.get();po.skipLossIfMasked=true;
                            applyEnvironmentRain(po);
                            const auto p=ms::rf::computePathFromProfile(txTerm,rxTerm,po,profPtr,profN,profSpacing,flatH);
                            masked2=p.terrainMasked||!std::isfinite(p.totalDb)||!std::isfinite(p.freeSpaceDb);
                            excess2=masked2?0.0:std::max(0.0,p.totalDb-p.freeSpaceDb);
                        }
                        if(kTtlS>0.0){pathExcess_.put(key2,{simTime_,excess2,masked2,!masked2});}
                    }
                }
                constexpr double kFourPiOverC=4.0*3.14159265358979323846/299792458.0;
                if(ov1>0.0&&!masked1) {
                    const double totalDb=20.0*std::log10(kFourPiOverC*slant*kGpsL1Hz)+excess1;
                    j0L1+=ms::ea::receivedJammerDensityWHz(em->powerW,txGain,rxGainDbi,totalDb,em->bandwidthHz,ov1);
                }
                if(ov2>0.0&&!masked2) {
                    const double totalDb=20.0*std::log10(kFourPiOverC*slant*kGpsL2Hz)+excess2;
                    j0L2+=ms::ea::receivedJammerDensityWHz(em->powerW,txGain,rxGainDbi,totalDb,em->bandwidthHz,ov2);
                }
            }
        }
        const double cn0=ms::pnt::effectiveGnssCn0DbHz(kCarrierDbw-skyLossDb,kNoiseFigureDb,std::min(j0L1,j0L2),kAntiJamDb);
        const bool denied=(cn0<kLockThresholdDbHz);
        if(w->pntCoupling.gnssDenied&&!denied)w->sensed.gnssValid=true;
        w->pntCoupling.active=denied;
        w->pntCoupling.gnssDenied=denied;
        if(denied)w->sensed.gnssValid=false;
    }
}
void World::prepareWeaponLinksV1() {
    for(auto& pair:weaponLinksV1_) {
        auto& b=pair.second;b.channel->advance(simTime_);
        const auto* w=entry(pair.first);const auto* launcher=entry(b.owner);
        if(!w||!launcher||w->weaponEnded||w->info.generation!=b.generation||simTime_<b.nextInputS||b.channel->profile().direction==ms::WeaponLinkDirectionV1::Unsupported)continue;
        b.nextInputS=simTime_+b.channel->profile().updatePeriodS;
        if(const auto entity=fusedWeaponInputV1(b.owner,b.target)) {
            const auto* designated=designation(b.target);
            if((designated&&designated->valid)||entity->state==ms::FusionStateV1::Lost)
                b.channel->sendInput(*entity,simTime_,weaponLinkPathV1(*launcher,*w,b.channel->profile()),&weaponLinkResourcesV1_[b.owner]);
        }
    }
}
void World::sampleWeaponLinkV1(const Entry& weapon,bool terminal) {
    const auto found=weaponLinksV1_.find(weapon.info.id);if(found==weaponLinksV1_.end())return;
    auto& b=found->second;
    // The physical terminal clock also bounds bindings whose receiver is gone
    // or whose communication generation closed. It does not invent a report.
    if(terminal&&b.endedS<0)b.endedS=simTime_;
    const auto* launcher=entry(b.owner);if(!launcher||weapon.info.generation!=b.generation||!b.channel->needsSample(simTime_,terminal))return;
    ms::WeaponFeedbackV1 report;report.weapon=weapon.info.id;report.sampleTimeS=simTime_;report.endOfFlight=terminal;
    report.tracking=weapon.origin.tracking;report.supported=weapon.origin.supported;
    report.active=weapon.origin.seeker=="active_radar"&&std::isfinite(weapon.origin.timeToActiveS)&&weapon.origin.timeToActiveS==0;
    if(std::isfinite(weapon.origin.timeToGoS)&&weapon.origin.timeToGoS>=0)report.timeToInterceptS=weapon.origin.timeToGoS;
    if(std::isfinite(weapon.origin.timeToActiveS)&&weapon.origin.timeToActiveS>=0)report.timeToActiveS=weapon.origin.timeToActiveS;
    // Only the onboard finite IMU/optional GNSS estimator produces telemetry.
    // Its coordinates, covariance and state epoch stay together.
    if(b.navigation||b.strapdownNavigation) {
        const auto nav=b.navigationEstimate();report.navigationValid=nav.valid;
        report.navigationTimeS=nav.timeS;report.navigationGnssAided=nav.gnssAided;
        const double p[3]={nav.position.x,nav.position.y,nav.position.z};
        const double v[3]={nav.velocity.x,nav.velocity.y,nav.velocity.z};
        if(nav.valid)for(int k=0;k<3;++k){report.stateEcef[2*k]=p[k];report.stateEcef[2*k+1]=v[k];}
        std::copy(nav.covariance.begin(),nav.covariance.end(),report.navigationCovariance);
    }
    b.channel->sample(report,simTime_,weaponLinkPathV1(weapon,*launcher,b.channel->profile()));
}
bool World::advanceWeaponNavigationReadV2(Entry& weapon,const sim::VehicleState& state,double time,bool gnss) {
    const auto found=weaponLinksV1_.find(weapon.info.id);if(found==weaponLinksV1_.end())return true;
    auto& b=found->second;if(!b.strapdownNavigation||weapon.weaponEnded)return true;
    if(b.navigationCaptureFailedV2)return false;
    try {
        if(!b.navigationCapturesV2.observe(*b.strapdownNavigation,nativeNavigationInputV2(state,time,gnss),true))b.navigationCaptureFailedV2=true;
    } catch(...) {b.navigationCaptureFailedV2=true;}
    // Native workers cannot throw through VehiclePool's worker thread. Stop
    // issuing modeled controls; the main boundary reports the exact refusal.
    if(b.navigationCaptureFailedV2)return false;
    const auto estimate=b.strapdownNavigation->estimate();b.navigationVelocity=estimate.velocity;b.navigationTimeS=estimate.timeS;
    return true;
}
sim::NativeStepObserverV1 World::weaponNavigationObserverV2(Entry& weapon,sim::FlightModel& model,double time) {
    const auto found=weaponLinksV1_.find(weapon.info.id);if(found==weaponLinksV1_.end()||weapon.weaponEnded)return {};
    auto& b=found->second;if(!b.strapdownNavigation)return {};
    const auto* native=dynamic_cast<const sim::JsbsimModel*>(&model);if(!native)return {};
    b.navigationNativeModelV2=&model;b.navigationNativeStartV2=time;b.navigationNativeDtV2=options_.dt;b.navigationNativeGnssV2=weapon.sensed.gnssValid;
    return {native,&b,[](void* context,unsigned substep,unsigned substeps) noexcept {
        auto& binding=*static_cast<WeaponBinding*>(context);
        // The final native state is consumed at the canonical next OUTER
        // control/World boundary. Avoid a differently rounded duplicate epoch.
        if(!substeps||substep>=substeps||binding.navigationCaptureFailedV2)return;
        try {
            const double epoch=binding.navigationNativeStartV2+binding.navigationNativeDtV2*static_cast<double>(substep)/static_cast<double>(substeps);
            sim::JsbsimModel::NavigationReadV2 nav{};
            ms::weapon::NavigationStrapdownInputV2 input{};
            if(static_cast<const sim::JsbsimModel*>(binding.navigationNativeModelV2)->readNavigationStateV2(nav)) {
                input=nativeNavigationInputV2(nav,epoch,binding.navigationNativeGnssV2);
            } else {
                sim::VehicleState state;binding.navigationNativeModelV2->state(state);
                input=nativeNavigationInputV2(state,epoch,binding.navigationNativeGnssV2);
            }
            if(!binding.navigationCapturesV2.observe(*binding.strapdownNavigation,input,false))binding.navigationCaptureFailedV2=true;
        } catch(...) {binding.navigationCaptureFailedV2=true;}
    },true};
}
std::optional<std::pair<double,double>> World::weaponNavigationControlEpochsV2(std::uint32_t weapon) const {
    const auto* e=entry(weapon);
    if(!e||!std::isfinite(e->finControllerTimeS)||!std::isfinite(e->finNavigationTimeS))return std::nullopt;
    return std::pair<double,double>{e->finControllerTimeS,e->finNavigationTimeS};
}
void World::advanceWeaponNavigationBoundaryV2() {
    for(auto& pair:weaponLinksV1_) {
        auto* weapon=entry(pair.first);
        if(!weapon||!pair.second.strapdownNavigation||weapon->weaponEnded)continue;
        if(!advanceWeaponNavigationReadV2(*weapon,pool_->states()[weapon->slot],simTime_,weapon->sensed.gnssValid))
            throw std::runtime_error("Own strapdown navigation refused captured native motion/control epoch");
    }
}
void World::advanceWeaponNavigationV1() {
    const double stepStart=simTime_-options_.dt*options_.frameSkip;
    for(auto& pair:weaponLinksV1_) {
        auto& b=pair.second;const auto* weapon=entry(pair.first);
        if(!weapon||(!b.navigation&&!b.strapdownNavigation)||weapon->weaponEnded)continue;
        if(b.strapdownNavigation)continue; // already consumed before SDK sensing
        const auto* sensed=sensedState(pair.first);
        const bool available=sensed&&sensed->gnssValid;
        const auto observe=[&](const sim::VehicleState& state,double time) {
            const double dt=time-b.navigationTimeS;if(!(dt>0))return;
            double v[3];ms::geom::velocityEcef(state,v);
            ms::weapon::NavigationInputV1 in;in.timeS=time;in.position={state.positionEcef[0],state.positionEcef[1],state.positionEcef[2]};
            in.velocity={v[0],v[1],v[2]};in.gnssAvailable=available;
            in.acceleration={(v[0]-b.navigationVelocity.x)/dt,(v[1]-b.navigationVelocity.y)/dt,(v[2]-b.navigationVelocity.z)/dt};
            if(b.navigation->advance(in)){b.navigationVelocity=in.velocity;b.navigationTimeS=time;}
        };
        for(std::size_t i=0;i<weapon->engagementStates.size()&&i<weapon->engagementPath.size();++i) {
            const double time=stepStart+weapon->engagementPath[i].offsetS;
            observe(weapon->engagementStates[i],time);
        }
        if(b.navigationTimeS<simTime_)observe(pool_->states()[weapon->slot],simTime_);
    }
}
void World::resetWeaponNavigationV1(Entry& weapon) {
    const auto found=weaponLinksV1_.find(weapon.info.id);if(found==weaponLinksV1_.end())return;
    auto& b=found->second;const auto input=nativeNavigationInputV2(weapon.working,simTime_,true);
    if(b.strapdownNavigation) {
        b.strapdownNavigation->reset();
        if(!b.strapdownNavigation->initialize(input))throw std::runtime_error("Own strapdown navigation reset refused native pose");
        b.navigationCapturesV2.reset(input);b.navigationCaptureFailedV2=false;
    } else if(b.navigation) {
        b.navigation->reset();ms::weapon::NavigationInputV1 legacy;
        legacy.timeS=input.timeS;legacy.position=input.position;legacy.velocity=input.velocity;b.navigation->initialize(legacy);
    }
    b.navigationVelocity=input.velocity;b.navigationTimeS=simTime_;
}
void World::finishWeaponLinksV1() {
    for(auto it=weaponLinksV1_.begin();it!=weaponLinksV1_.end();) {
        auto& b=it->second;
        const auto* weapon=entry(it->first);
        const bool live=weapon&&!weapon->weaponEnded;
        if(live)sampleWeaponLinkV1(*weapon);
        else if(b.endedS<0)b.endedS=simTime_;
        b.channel->advance(simTime_);
        // Onboard navigation belongs to the physical weapon, including a live
        // pose-reset generation. Losing its launcher only revokes radio access;
        // it cannot replace autonomous INS with truth or disable its reserve.
        // Once terminal, absent receivers need no retention; present receivers
        // retain bounded history regardless of the assessment duration.
        if(!live&&(!entry(b.owner)||(b.endedS>=0&&simTime_>b.endedS+b.channel->profile().retentionS)))
            it=weaponLinksV1_.erase(it);
        else ++it;
    }
    // Removed launchers cannot submit another transmission. Their resource
    // clocks have no onboard state and need not outlive the endpoint.
    for(auto it=weaponLinkResourcesV1_.begin();it!=weaponLinkResourcesV1_.end();) {
        if(!entry(it->first))it=weaponLinkResourcesV1_.erase(it);
        else ++it;
    }
}
ms::WeaponLinkCapabilityV1 World::weaponLinkCapabilityV1(std::uint32_t owner,std::uint32_t controller,std::uint32_t weapon)const {
    ms::WeaponLinkCapabilityV1 out;out.instance=weaponLinkInstance_;out.weapon=weapon;
    const auto it=weaponLinksV1_.find(weapon);
    // Removal revokes access immediately, before the next stepping/GC pass.
    // Actors receive the same refusal for absent owners and unknown bindings.
    if(it==weaponLinksV1_.end()||!entry(owner)){if(controller)out.reason=ms::WeaponLinkReasonV1::NotOwner;return out;}
    const auto& b=it->second;
    if(b.owner!=owner||(controller&&b.controller!=controller)){out.reason=ms::WeaponLinkReasonV1::NotOwner;return out;}
    if(const auto* live=entry(weapon);live&&live->info.generation!=b.generation){out.reason=ms::WeaponLinkReasonV1::Closed;return out;}
    out.activity=b.activity;out.profile=b.channel->profile();
    out.reason=out.profile.direction==ms::WeaponLinkDirectionV1::Unsupported?ms::WeaponLinkReasonV1::Unsupported:ms::WeaponLinkReasonV1::None;
    return out;
}
ms::WeaponAssessmentReceiptV1 World::assessWeaponV1(std::uint32_t owner,std::uint32_t controller,const ms::WeaponAssessmentRequestV1& q) {
    auto cap=weaponLinkCapabilityV1(owner,controller,q.weapon);
    if(q.instance!=weaponLinkInstance_)return {false,0,q.requestId,ms::WeaponLinkReasonV1::Closed};
    if(cap.reason!=ms::WeaponLinkReasonV1::None)return {false,0,q.requestId,cap.reason};
    if(const auto prior=weaponLinksV1_.at(q.weapon).channel->retry(q))return *prior;
    if(controller) {
        const auto* launcher=entry(owner);const auto* a=launcher?launcher->ms.activity(cap.activity):nullptr;
        if(!a||a->controller!=controller)return {false,0,q.requestId,ms::WeaponLinkReasonV1::NotOwner};
    }
    const auto* weapon=entry(q.weapon);const auto* launcher=entry(owner);
    if(!weapon||weapon->weaponEnded||!launcher)return {false,0,q.requestId,ms::WeaponLinkReasonV1::Expired};
    auto& b=weaponLinksV1_.at(q.weapon);
    return b.channel->assess(q,simTime_,weaponLinkPathV1(*launcher,*weapon,b.channel->profile()),&weaponLinkResourcesV1_[owner]);
}
bool World::cancelWeaponAssessmentV1(std::uint32_t owner,std::uint32_t controller,std::uint64_t instance,std::uint32_t weapon,std::uint64_t assessment) {
    if(instance!=weaponLinkInstance_||weaponLinkCapabilityV1(owner,controller,weapon).reason!=ms::WeaponLinkReasonV1::None)return false;
    auto& binding=weaponLinksV1_.at(weapon);
    ms::weapon::WeaponLinkPathV1 path;path.clear=false;
    const auto* live=entry(weapon);const auto* launcher=entry(owner);
    if(live&&launcher)path=weaponLinkPathV1(*launcher,*live,binding.channel->profile());
    return binding.channel->cancel(assessment,simTime_,path,&weaponLinkResourcesV1_[owner]);
}
ms::WeaponAssessmentStatusV1 World::weaponAssessmentStatusV1(std::uint32_t owner,std::uint32_t controller,std::uint32_t weapon,std::uint64_t assessment)const {
    const auto cap=weaponLinkCapabilityV1(owner,controller,weapon);
    if(cap.reason!=ms::WeaponLinkReasonV1::None){ms::WeaponAssessmentStatusV1 out;out.reason=cap.reason;return out;}
    return weaponLinksV1_.at(weapon).channel->status(assessment);
}
std::vector<ms::WeaponFeedbackV1> World::weaponFeedbackV1(std::uint32_t owner,std::uint32_t controller,std::uint32_t weapon,std::uint64_t assessment,std::uint64_t since)const {
    if(weaponLinkCapabilityV1(owner,controller,weapon).reason!=ms::WeaponLinkReasonV1::None)return {};
    return weaponLinksV1_.at(weapon).channel->feedback(assessment,since);
}
}
