// Native engagement lifecycle. JSBSim alone integrates weapon motion.
#include "simulation/runtime/world/World.h"
#include "simulation/mission_systems/components/registration/BuiltInProvidersV1.h"
#include "simulation/mission_systems/components/support/MeasuredSeekerV2.h"
#include "simulation/mission_systems/components/support/GuidanceOwnFrameV2.h"
#include "simulation/mission_systems/components/implementations/seeker/EngineeringSeekerV3.h"
#include "simulation/mission_systems/components/implementations/seeker/ThermalDualBandReceiverV1.h"
#include "simulation/mission_systems/components/implementations/seeker/ThermalReticleReceiverV1.h"
#include "simulation/mission_systems/components/support/ReceiverConfiguration.h"
#include "simulation/flight/NativeThermalSourceV1.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/flight/GroundProvider.h"
#include "foundation/io/AssetResolver.h"
#include "foundation/core/Log.h"
#include "simulation/mission_systems/rf/Path.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/optical/OpticalSensor.h"
#include "simulation/mission_systems/weapon/Fuze.h"
#include "simulation/mission_systems/weapon/Seeker.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "foundation/core/Attitude.h"
#include "foundation/core/Geodesy.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <set>
#include <thread>

namespace fsim::session {

struct World::ClutterPool {
    static constexpr unsigned kMaxHelpers = 7u;
    std::mutex dispatchMutex;
    std::mutex stateMutex;
    std::condition_variable wake;
    std::condition_variable doneCv;
    std::vector<std::thread> threads;
    bool stop = false;
    std::uint64_t generation = 0;
    unsigned activeHelpers = 0;
    unsigned remaining = 0;
    void (*fn)(const void*, unsigned) = nullptr;
    const void* ctx = nullptr;

    ~ClutterPool() {
        {
            std::lock_guard<std::mutex> lk(stateMutex);
            stop = true;
        }
        wake.notify_all();
        for (auto& t : threads)
            if (t.joinable()) t.join();
    }

    template <typename Fn>
    void run(unsigned workers, Fn& task) {
        if (workers <= 1u) {
            task(0u);
            return;
        }
        std::unique_lock<std::mutex> dLock(dispatchMutex, std::try_to_lock);
        if (!dLock.owns_lock()) {
            for (unsigned i = 0; i < workers; ++i) task(i);
            return;
        }
        const unsigned helpers = std::min(workers - 1u, kMaxHelpers);
        while (threads.size() < helpers) {
            const unsigned idx = static_cast<unsigned>(threads.size());
            try {
                threads.emplace_back([this, idx]() {
                    std::uint64_t seen = 0;
                    for (;;) {
                        void (*localFn)(const void*, unsigned) = nullptr;
                        const void* localCtx = nullptr;
                        {
                            std::unique_lock<std::mutex> lk(stateMutex);
                            wake.wait(lk, [&] { return stop || (generation != seen && idx < activeHelpers); });
                            if (stop) return;
                            seen = generation;
                            localFn = fn;
                            localCtx = ctx;
                        }
                        if (localFn) localFn(localCtx, idx + 1u);
                        {
                            std::lock_guard<std::mutex> lk(stateMutex);
                            if (--remaining == 0u) doneCv.notify_one();
                        }
                    }
                });
            } catch (const std::system_error&) {
                break;
            }
        }
        const unsigned useHelpers = std::min(helpers, static_cast<unsigned>(threads.size()));
        if (useHelpers == 0u) {
            for (unsigned i = 0; i < workers; ++i) task(i);
            return;
        }
        const auto invoker = [](const void* p, unsigned id) { (*static_cast<const Fn*>(p))(id); };
        {
            std::lock_guard<std::mutex> lk(stateMutex);
            fn = invoker;
            ctx = &task;
            activeHelpers = useHelpers;
            remaining = useHelpers;
            ++generation;
        }
        wake.notify_all();
        task(0u);
        for (unsigned extra = useHelpers + 1u; extra < workers; ++extra) task(extra);
        {
            std::unique_lock<std::mutex> lk(stateMutex);
            doneCv.wait(lk, [&] { return remaining == 0u; });
        }
    }
};

void World::stopClutterPool() noexcept {
    clutterPool_.reset();
}

namespace {
using V = ms::weapon::V3;
V point(const double* p) { return {p[0], p[1], p[2]}; }
V velocity(const sim::VehicleState& s) { double v[3]; ms::geom::velocityEcef(s, v); return point(v); }
bool infrared(const std::string& seeker) { return seeker.find("infrared") != std::string::npos; }
double length(V v) { return std::sqrt(v.x*v.x+v.y*v.y+v.z*v.z); }
V delta(V a, V b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
double dot(V a, V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double totalWeaponThrust(const sim::VehicleState& s) {
    double sum=0;
    for(int i=0;i<s.engineCount && i<sim::VehicleState::kMaxEngines;++i)sum+=s.thrustN[i];
    return sum;
}
double maxAfterburner(const sim::VehicleState& s) noexcept {
    const int count = std::clamp(s.engineCount > 0 ? s.engineCount : 1, 1, sim::VehicleState::kMaxEngines);
    double best = 0.0;
    for (int i = 0; i < count; ++i) {
        if (std::isfinite(s.afterburner[i]) && s.afterburner[i] > best) best = s.afterburner[i];
    }
    return best;
}
ms::rf::Terminal terminal(V p) {
    constexpr double kA = 6378137.0, kE2 = 0.00669437999014;
    const double horizontal=std::hypot(p.x,p.y);
    double latitude=std::atan2(p.z,horizontal*(1.0-kE2)), n=kA;
    for(int k=0;k<5;++k) {
        const double sl=std::sin(latitude);
        n=kA/std::sqrt(1.0-kE2*sl*sl);
        latitude=std::atan2(p.z+kE2*n*sl,horizontal);
    }
    const double sl=std::sin(latitude), cl=std::cos(latitude);
    n=kA/std::sqrt(1.0-kE2*sl*sl);
    return {latitude,std::atan2(p.y,p.x),horizontal*cl+(p.z+kE2*n*sl)*sl-n};
}
bool opticalClear(V from,V to,const sim::GroundProvider* ground) {
    if(!ground)return false;
    const V d=delta(to,from);
    const double range=length(d);
    const double res=ground->resolutionM();
    const double spacing=std::clamp(res,30.,2000.);
    const unsigned count=static_cast<unsigned>(std::clamp(std::ceil(range/spacing),2.,2000.));
    if(!std::isfinite(res)) {
        // Constant-height flat ground over convex WGS-84 ellipsoid: ellipsoidal
        // height along a straight chord is strictly unimodal, so its minimum on
        // {1..count-1} lies at endpoints or adjacent to the exact ellipsoidal closest point.
        const double groundH=ground->pointHeightAboveEllipsoidM(0.,0.);
        if(!std::isfinite(groundH))return false;
        constexpr double kInvOneMinusF=1.0/(1.0-1.0/298.257223563);
        constexpr double kZ2=kInvOneMinusF*kInvOneMinusF;
        const double denom=d.x*d.x+d.y*d.y+d.z*d.z*kZ2;
        const double wStar=(denom>0.)?std::clamp(-(from.x*d.x+from.y*d.y+from.z*d.z*kZ2)/denom,0.,1.):0.5;
        const int center=static_cast<int>(std::floor(wStar*static_cast<double>(count)));
        const int maxI=static_cast<int>(count)-1;
        const int probes[5]={1,maxI,std::clamp(center-1,1,maxI),std::clamp(center,1,maxI),std::clamp(center+1,1,maxI)};
        for(int idx=0;idx<5;++idx) {
            const int i=probes[idx];
            bool dup=false;
            for(int prev=0;prev<idx;++prev)if(probes[prev]==i){dup=true;break;}
            if(dup)continue;
            const double w=static_cast<double>(i)/static_cast<double>(count);
            const auto p=terminal(ms::components::measured::add(from,ms::components::measured::scale(d,w)));
            if(p.heightM<groundH)return false;
        }
        return true;
    }
    const auto ga=terminal(from),gb=terminal(to);
    constexpr double kInv2R=0.5/6371000.0;
    const double sagCoeff=range*range*kInv2R;
    // Exact high-altitude real-Earth bypass: AWS Terrarium elevation never exceeds Mt. Everest (8,849 m),
    // and moving carrier decks sit below 100 m. When the straight chord's conservative minimum height stays
    // strictly above 9,200 m, no real-Earth terrain point can intersect the optical ray.
    const sim::GroundProvider* baseGround=ground;
    if(const auto* carrierGnd=dynamic_cast<const effects::CarrierGroundProvider*>(ground))
        baseGround=carrierGnd->baseGround();
    if(const auto* tiles=dynamic_cast<const io::TerrainTiles*>(baseGround); tiles && tiles->isRealEarth()) {
        const double minChordH=std::min(ga.heightM,gb.heightM)-0.25*sagCoeff;
        if(minChordH>9200.0)return true;
    }
    const double dGround=geo::distanceM(ga.latitudeRad,ga.longitudeRad,gb.latitudeRad,gb.longitudeRad);
    const int n=static_cast<int>(count)+1;
    const double profSpacing=dGround/static_cast<double>(std::max(1,n-1));
    double stackProfile[2001];
    std::fill_n(stackProfile,n,0.0);
    ground->profile(ga.latitudeRad,ga.longitudeRad,gb.latitudeRad,gb.longitudeRad,n,profSpacing,stackProfile);
    for(unsigned i=1;i<count;++i) {
        const double height=stackProfile[i];
        if(!std::isfinite(height))return false;
        const double w=static_cast<double>(i)/static_cast<double>(count);
        // Conservative ellipsoidal chord-height bound (WGS-84 radius variation < 0.34% -> < 3 m over 100 km;
        // 150 m safety margin guarantees exact terminal() verification whenever the chord nears terrain).
        const double hApprox=ga.heightM*(1.0-w)+gb.heightM*w-sagCoeff*w*(1.0-w);
        if(hApprox>height+150.0)continue;
        const auto p=terminal(ms::components::measured::add(from,ms::components::measured::scale(d,w)));
        if(p.heightM<height)return false;
    }
    return true;
}
const ms::components::ReceiverConfiguration* resolvedReceiver(const ms::components::SeekerProviderV1* provider,
    const ms::components::DescriptorV1* descriptor,ms::components::ReceiverConfiguration& scratch) {
    if(const auto* native=dynamic_cast<const ms::components::EngineeringSeekerV3*>(provider))
        if(const auto* configured=native->receiverConfiguration())return configured;
    if(!descriptor||!descriptor->bindings.count("receiver_model"))return nullptr;
    ms::components::DescriptorV1 normalized;std::string error;
    return ms::components::parseReceiverConfiguration(*descriptor,normalized,scratch,error)?&scratch:nullptr;
}
ms::components::ThermalSceneFrameV1 thermalBackground(const ms::components::ReceiverScenePolicy& policy,
    const sim::VehicleState& own,double time,const sim::EnvironmentState& env,const V* boresight=nullptr) {
    ms::components::ThermalSceneFrameV1 frame;frame.timeS=time;
    frame.up={std::cos(own.latitudeRad)*std::cos(own.longitudeRad),std::cos(own.latitudeRad)*std::sin(own.longitudeRad),std::sin(own.latitudeRad)};
    const double radius=length(point(own.positionEcef));
    const double ratio=std::clamp((radius-std::max(0.,own.altitudeAglM))/radius,0.,1.);
    frame.groundHorizonCosine=-std::sqrt(std::max(0.,1-ratio*ratio));
    frame.skyRadianceWm2Sr=ms::components::ThermalImageReceiverV1::bandRadiance(policy.skyTemperatureK,1,policy.lowUm,policy.highUm);
    frame.groundRadianceWm2Sr=ms::components::ThermalImageReceiverV1::bandRadiance(policy.groundTemperatureK,1,policy.lowUm,policy.highUm);
    // Supersonic aerodynamic IR dome thermal self-emission veil (Harris SPIE 1999; 0.0 below T_dome <= 310 K).
    const double domeVeilRad = ms::optical::aeroDomeSelfRadianceWm2Sr(
        own.mach, own.altitudeMslM, policy.lowUm, policy.highUm, env.temperatureSeaLevelK);
    if (domeVeilRad > 0.0) {
        frame.skyRadianceWm2Sr += domeVeilRad;
        frame.groundRadianceWm2Sr += domeVeilRad;
    }

    // Astronomical Solar Disc (5778 K Planck blackbody, 0.533 deg diameter) + optical dome veiling glare.
    // Strictly inactive when env.epochUtcSeconds <= 0, nighttime, attenuated by overhead clouds, or >98 deg behind seeker boresight.
    double sunDir[3] = {};
    if (env.epochUtcSeconds > 0.0 && ms::optical::sunDirectionEcef(env.epochUtcSeconds + time, sunDir)) {
        const bool inForwardHemisphere = !boresight ||
            (sunDir[0] * boresight->x + sunDir[1] * boresight->y + sunDir[2] * boresight->z > -0.15);
        const double sunSinEl = sunDir[0] * frame.up.x + sunDir[1] * frame.up.y + sunDir[2] * frame.up.z;
        const double tauSun = inForwardHemisphere
            ? ms::optical::solarPathTransmittance(own.altitudeMslM, sunSinEl, policy.lowUm, policy.highUm, env)
            : 0.0;
        if (tauSun > 1e-4) {
            constexpr double kPi = 3.14159265358979323846;
            // Equal-area square matching circular 0.533 deg solar disc (sqrt(pi)/2 * 0.533 deg).
            constexpr double kSunSquareRad = (0.533 * kPi / 180.0) * 0.886226925452758;
            const double sunRad = std::min(9.9e11,
                ms::components::ThermalImageReceiverV1::bandRadiance(5778.0, 1.0, policy.lowUm, policy.highUm));
            ms::components::ThermalRadiancePatchV1 disc;
            disc.direction = {sunDir[0], sunDir[1], sunDir[2]};
            disc.directionRate = {0.0, 0.0, 0.0};
            disc.rangeM = 1.0e8;
            disc.widthRad = disc.heightRad = kSunSquareRad;
            disc.radianceWm2Sr = sunRad;
            disc.transmission = tauSun;
            disc.pathRadianceWm2Sr = frame.skyRadianceWm2Sr;
            frame.patches.push_back(disc);
            frame.refereeAttributionIndices.push_back(std::nullopt);

            // Physical dome veiling glare (~1.2% of direct solar flux scattered across a 3.5 deg halo).
            constexpr double kGlareWidthRad = 3.5 * kPi / 180.0;
            const double glareRad = std::min(9.9e11, 0.012 * sunRad * tauSun * (kSunSquareRad * kSunSquareRad) / (kGlareWidthRad * kGlareWidthRad));
            if (glareRad > 1e-3) {
                ms::components::ThermalRadiancePatchV1 glare;
                glare.direction = disc.direction;
                glare.directionRate = {0.0, 0.0, 0.0};
                glare.rangeM = 1.0e8;
                glare.widthRad = glare.heightRad = kGlareWidthRad;
                glare.radianceWm2Sr = glareRad;
                glare.transmission = 1.0;
                glare.pathRadianceWm2Sr = 0.0;
                frame.patches.push_back(glare);
                frame.refereeAttributionIndices.push_back(std::nullopt);
            }
        }
    }
    return frame;
}
double atmosphericIrTransmission(double seaLevelExtinctionPerM, double rangeM, double h1M, double h2M,
                                 const sim::EnvironmentState& env, double lowUm = 3.0, double highUm = 5.0) {
    if (!(rangeM > 0.0)) return 1.0;
    double clearTau = 1.0;
    if (seaLevelExtinctionPerM > 0.0) {
        const double z1 = std::max(0.0, h1M);
        const double z2 = std::max(0.0, h2M);
        const auto meanExp = [&](double scaleHeightM) {
            const double dz = z2 - z1;
            if (std::abs(dz) < 1e-2) return std::exp(-z1 / scaleHeightM);
            return (std::exp(-z1 / scaleHeightM) - std::exp(-z2 / scaleHeightM)) * (scaleHeightM / dz);
        };
        // MODTRAN clear-air MWIR/LWIR vertical column profile:
        // ~75% lower-troposphere water vapor (H_w = 2.2 km) + ~25% dry molecular/aerosol (H_d = 7.2 km).
        const double kEff = seaLevelExtinctionPerM * (0.75 * meanExp(2200.0) + 0.25 * meanExp(7200.0));
        clearTau = std::exp(-kEff * rangeM);
    }
    const double weatherTau = ms::optical::weatherOpticalTransmittance(rangeM, h1M, h2M, env, lowUm, highUm);
    return clearTau * weatherTau;
}
void appendThermalFlare(ms::components::ThermalSceneFrameV1& frame,const ms::components::ReceiverScenePolicy& policy,
    const ms::countermeasure::Decoy& decoy,V direction,V rate,double range,double age,double ownAltM,
    const sim::EnvironmentState& env,std::size_t source) {
    ms::components::ThermalRadiancePatchV1 flare;flare.direction=direction;flare.rangeM=range;flare.directionRate=rate;
    // Equal-area square half-width sqrt(pi)/2 * R_core so (2*radius)^2 == pi * R_core^2 preserves exact Stefan-Boltzmann W/sr.
    const double radius=std::max(0.04,ms::countermeasure::flareCoreRadiusM(decoy,age)*0.886226925452758);
    flare.widthRad=flare.heightRad=2*std::atan2(radius,range);
    const auto decoyTerm=terminal(V{decoy.position.x,decoy.position.y,decoy.position.z});
    const double decoyAltM=decoyTerm.heightM;
    const double pRatio=ms::countermeasure::isaPressureRatio(decoyAltM,env.temperatureSeaLevelK,env.pressureSeaLevelPa);
    const double wFrom=env.windDirectionDeg*(units::kPi/180.0);
    const double wN=-env.windSpeedMs*std::cos(wFrom),wE=-env.windSpeedMs*std::sin(wFrom);
    const double dSl=std::sin(decoyTerm.latitudeRad),dCl=std::cos(decoyTerm.latitudeRad);
    const double dSo=std::sin(decoyTerm.longitudeRad),dCo=std::cos(decoyTerm.longitudeRad);
    const double wEcefX=-dSl*dCo*wN-dSo*wE,wEcefY=-dSl*dSo*wN+dCo*wE,wEcefZ=dCl*wN;
    const double relSpdMs=std::hypot(std::hypot(decoy.velocity.x-wEcefX,decoy.velocity.y-wEcefY),decoy.velocity.z-wEcefZ);
    const double temperature=ms::countermeasure::flareTemperatureK(decoy,age,policy.groundTemperatureK,pRatio,relSpdMs);
    flare.radianceWm2Sr=ms::components::ThermalImageReceiverV1::bandRadiance(temperature,policy.flareEmissivity,policy.lowUm,policy.highUm);
    const double weatherTau=ms::optical::weatherOpticalTransmittance(range,ownAltM,decoyAltM,env,policy.lowUm,policy.highUm);
    flare.transmission=atmosphericIrTransmission(policy.extinctionPerM,range,ownAltM,decoyAltM,env,policy.lowUm,policy.highUm);
    if (weatherTau < 0.999) {
        const double bgRad = (ms::components::measured::dot(direction, frame.up) < frame.groundHorizonCosine)
                                 ? frame.groundRadianceWm2Sr
                                 : frame.skyRadianceWm2Sr;
        flare.pathRadianceWm2Sr = weatherTau * frame.skyRadianceWm2Sr + (1.0 - weatherTau) * bgRad;
    } else {
        flare.pathRadianceWm2Sr = frame.skyRadianceWm2Sr;
    }
    frame.patches.push_back(flare);frame.refereeAttributionIndices.push_back(source);
}
void appendThermalDircmBeam(ms::components::ThermalSceneFrameV1& frame,const ms::components::ReceiverScenePolicy& policy,
    const ms::DircmBeam& beam,const sim::VehicleState& missileState,V missilePos,V missileVel,
    const sim::EnvironmentState& env,const sim::GroundProvider* ground,std::optional<std::size_t> source) {
    using namespace ms::components::measured;
    if(frame.patches.size()+2u>128u||!(beam.powerW>0.)||!(beam.halfDivergenceRad>0.))return;
    const V beamPos=point(beam.originEcef);
    const V beamToMissile=delta(missilePos,beamPos);
    const double range=norm(beamToMissile);
    if(!(range>1.)||range>beam.maxRangeM)return;
    const V uBeamToMissile=scale(beamToMissile,1./range);
    const V aim=unit(point(beam.aimDirEcef));
    const double cosOff=std::clamp(dot(uBeamToMissile,aim),-1.,1.);
    const double psi=std::acos(cosOff);
    if(psi>3.5*beam.halfDivergenceRad)return;
    const double overlapLo=std::max(beam.lowUm,policy.lowUm);
    const double overlapHi=std::min(beam.highUm,policy.highUm);
    const double bandFrac=std::max(0.,overlapHi-overlapLo)/std::max(beam.highUm-beam.lowUm,1e-6);
    if(!(bandFrac>0.))return;
    if(!opticalClear(missilePos,beamPos,ground))return;
    const double ratio=psi/beam.halfDivergenceRad;
    const double beamProfile=std::exp(-2.*ratio*ratio);
    const auto dircmGeo=terminal(beamPos);
    const double tau=std::clamp(ms::optical::atmosphericTransmittance(range,std::max(0.,dircmGeo.heightM),
        std::max(0.,missileState.altitudeMslM),overlapLo,overlapHi,env),0.,1.);
    if(!(tau>1e-9))return;
    constexpr double kPi=3.14159265358979323846;
    const double solidAngle=kPi*beam.halfDivergenceRad*beam.halfDivergenceRad;
    const double intensityWSr=(beam.powerW*beamProfile*bandFrac)/std::max(solidAngle,1e-12);
    const double irradianceWm2=(intensityWSr*tau)/(range*range);
    const V missileToBeam=scale(uBeamToMissile,-1.);
    const V beamVel=point(beam.velocityEcef);
    const V relVel=delta(beamVel,missileVel);
    V rate=scale(subtract(relVel,scale(missileToBeam,dot(relVel,missileToBeam))),1./range);
    const double rateNorm=norm(rate);
    if(rateNorm>2.)rate=scale(rate,2./rateNorm);
    // 1) Core GLTA turret laser aperture patch (0.15 m diameter turret).
    constexpr double kTurretRadiusM=0.075;
    ms::components::ThermalRadiancePatchV1 core;
    core.direction=missileToBeam;
    core.directionRate=rate;
    core.rangeM=range;
    core.widthRad=core.heightRad=std::clamp(2.*std::atan2(kTurretRadiusM,range),1e-5,1.0);
    core.radianceWm2Sr=std::min(9.9e11,intensityWSr/(4.*kTurretRadiusM*kTurretRadiusM));
    core.transmission=tau;
    core.pathRadianceWm2Sr=frame.skyRadianceWm2Sr;
    frame.patches.push_back(core);frame.refereeAttributionIndices.push_back(source);
    // 2) Physical seeker-dome veiling-glare optical scatter (~2% of incident in-band
    // laser flux scattered across a 3.5 deg dome halo, dazzling staring FPAs toward saturation).
    constexpr double kGlareWidthRad=3.5*kPi/180.;
    const double glareRad=std::min(9.9e11,(0.02*irradianceWm2)/(kGlareWidthRad*kGlareWidthRad));
    if(glareRad>1e-3) {
        ms::components::ThermalRadiancePatchV1 glare;
        glare.direction=missileToBeam;
        glare.directionRate=rate;
        glare.rangeM=range;
        glare.widthRad=glare.heightRad=kGlareWidthRad;
        glare.radianceWm2Sr=glareRad;
        glare.transmission=1.0;
        glare.pathRadianceWm2Sr=0.0;
        frame.patches.push_back(glare);frame.refereeAttributionIndices.push_back(source);
    }
}

struct CountermeasureFit {
    bool installed = false;
    bool operating = false;
    unsigned chaff = 0;
    unsigned flare = 0;
    ms::countermeasure::Spec spec{};
};

CountermeasureFit countermeasureFitOf(const ms::Host& host) {
    CountermeasureFit out;
    bool anyCardCounts = false;
    bool hasFlareCard = false;
    bool hasChaffCard = false;
    bool hasInterval = false;
    for (const auto& p : host.payloads()) {
        if (p.family != ms::Family::Countermeasures) continue;
        out.installed = true;
        out.operating = out.operating || p.state == ms::PayloadState::Operate;
        const ms::Card* card = host.card(p.index);
        if (!card) continue;
        const unsigned units = std::max<unsigned>(1u, p.count);
        const bool cardHasChaff = card->parameters.count("chaff_count") > 0;
        const bool cardHasFlare = card->parameters.count("flare_count") > 0;
        if (cardHasChaff || cardHasFlare) {
            anyCardCounts = true;
            const unsigned c = cardHasChaff ? static_cast<unsigned>(std::max<long long>(0LL, std::llround(card->value("chaff_count", 0.0)))) * units : 0u;
            const unsigned f = cardHasFlare ? static_cast<unsigned>(std::max<long long>(0LL, std::llround(card->value("flare_count", 0.0)))) * units : 0u;
            out.chaff += c;
            out.flare += f;
            if (card->parameters.count("min_interval_s")) {
                const double iv = card->value("min_interval_s", out.spec.minIntervalS);
                out.spec.minIntervalS = hasInterval ? std::min(out.spec.minIntervalS, iv) : iv;
                hasInterval = true;
            }
            if (f > 0 && !hasFlareCard) {
                hasFlareCard = true;
                out.spec.flareLifeS = card->value("flare_life_s", out.spec.flareLifeS);
                out.spec.flareRiseS = card->value("flare_rise_s", out.spec.flareRiseS);
                out.spec.flareMassKg = card->value("flare_mass_kg", out.spec.flareMassKg);
                out.spec.flareBurnedMassKg = card->value("flare_burned_mass_kg", out.spec.flareBurnedMassKg);
                out.spec.flareDragAreaM2 = card->value("flare_drag_area_m2", out.spec.flareDragAreaM2);
                out.spec.flarePeakIntensityWSr = card->value("flare_peak_intensity_w_sr", out.spec.flarePeakIntensityWSr);
                out.spec.flarePeakTemperatureK = card->value("flare_temperature_k", out.spec.flarePeakTemperatureK);
                out.spec.flareCoreRadiusM = card->value("flare_core_radius_m", out.spec.flareCoreRadiusM);
                out.spec.flareEjectSpeedMs = card->value("flare_eject_speed_m_s", out.spec.flareEjectSpeedMs);
            }
            if (c > 0 && !hasChaffCard) {
                hasChaffCard = true;
                out.spec.chaffLifeS = card->value("chaff_life_s", out.spec.chaffLifeS);
                out.spec.chaffBloomTimeS = card->value("chaff_bloom_time_s", out.spec.chaffBloomTimeS);
                out.spec.chaffBloomRadiusM = card->value("chaff_bloom_radius_m", out.spec.chaffBloomRadiusM);
                out.spec.chaffPeakRcsM2 = card->value("chaff_peak_rcs_m2", out.spec.chaffPeakRcsM2);
                out.spec.chaffCenterFreqHz = card->value("chaff_center_freq_hz", out.spec.chaffCenterFreqHz);
                out.spec.chaffDragCoeffM2Kg = card->value("chaff_drag_coeff_m2_kg", out.spec.chaffDragCoeffM2Kg);
                out.spec.chaffTerminalSinkMs = card->value("chaff_terminal_sink_m_s", out.spec.chaffTerminalSinkMs);
                out.spec.chaffEjectSpeedMs = card->value("chaff_eject_speed_m_s", out.spec.chaffEjectSpeedMs);
            }
        }
    }
    if (out.installed && !anyCardCounts) {
        // Fallback for uncalibrated test/external countermeasure cards without cartridge parameters.
        out.chaff = 30u;
        out.flare = 15u;
    }
    return out;
}
V bodyPoint(const sim::VehicleState& state,V body,const double cg[3]) {
    body=delta(body,point(cg));const auto* r=state.rotationBodyToEcef;
    return {state.positionEcef[0]+r[0]*body.x+r[1]*body.y+r[2]*body.z,
        state.positionEcef[1]+r[3]*body.x+r[4]*body.y+r[5]*body.z,
        state.positionEcef[2]+r[6]*body.x+r[7]*body.y+r[8]*body.z};
}
V directionRate(V relative,V relativeVelocity) {
    using namespace ms::components::measured;
    const double range=norm(relative);const auto ray=unit(relative);
    return range>0?scale(subtract(relativeVelocity,scale(ray,ms::components::measured::dot(relativeVelocity,ray))),1/range):V{};
}
void appendThermalAircraftFromSnapshot(ms::components::ThermalSceneFrameV1& frame,const ms::components::ReceiverScenePolicy& policy,
    const sim::VehicleState& own,const sim::VehicleState& target,
    const sim::NativeThermalSnapshotV1& temperatures,bool hasCg,const double cg[3],
    const ms::damage::AttachedGeometryView& geometry,const ms::components::ImageExtentV2& extent,
    const sim::EnvironmentState& env,std::size_t source) {
    using namespace ms::components::measured;
    if(!temperatures.ambientAvailable)return;
    double hottest=temperatures.ambientTemperatureK;
    for(std::size_t i=0;i<temperatures.engineGasTemperatureK.size();++i)
        if(temperatures.engineGasTemperatureKind[i]!=sim::NativeGasTemperatureKindV1::Unavailable)
            hottest=std::max(hottest,temperatures.engineGasTemperatureK[i]);
    const double skin=temperatures.ambientTemperatureK*(1+.2*policy.skinRecoveryFactor*target.mach*target.mach)+
        policy.engineHeatFraction*std::max(0.,hottest-temperatures.ambientTemperatureK);
    const V relative=delta(point(target.positionEcef),point(own.positionEcef));
    const double range=norm(relative);
    ms::components::ThermalRadiancePatchV1 body;body.direction=unit(relative);
    body.directionRate=directionRate(relative,delta(velocity(target),velocity(own)));
    body.widthRad=extent.widthRad;body.heightRad=extent.heightRad;body.rangeM=range;
    body.radianceWm2Sr=ms::components::ThermalImageReceiverV1::bandRadiance(skin,policy.bodyEmissivity,policy.lowUm,policy.highUm);
    const double bodyWeatherTau=ms::optical::weatherOpticalTransmittance(range,own.altitudeMslM,target.altitudeMslM,env,policy.lowUm,policy.highUm);
    body.transmission=atmosphericIrTransmission(policy.extinctionPerM,range,own.altitudeMslM,target.altitudeMslM,env,policy.lowUm,policy.highUm);
    if (bodyWeatherTau < 0.999) {
        const double bgRad = (dot(body.direction, frame.up) < frame.groundHorizonCosine)
                                 ? frame.groundRadianceWm2Sr
                                 : frame.skyRadianceWm2Sr;
        body.pathRadianceWm2Sr = bodyWeatherTau * frame.skyRadianceWm2Sr + (1.0 - bodyWeatherTau) * bgRad;
    } else {
        body.pathRadianceWm2Sr = frame.skyRadianceWm2Sr;
    }
    frame.patches.push_back(body);frame.refereeAttributionIndices.push_back(source);
    if(!hasCg)return;
    const V forward{target.rotationBodyToEcef[0],target.rotationBodyToEcef[3],target.rotationBodyToEcef[6]};
    for(const auto index:geometry.componentIndices()) {
        const auto& c=geometry.airframe().components[index];
        if(c.engine<0||static_cast<std::size_t>(c.engine)>=temperatures.engineGasTemperatureKind.size()||
            temperatures.engineGasTemperatureKind[static_cast<std::size_t>(c.engine)]==sim::NativeGasTemperatureKindV1::Unavailable)continue;
        const std::size_t eng=static_cast<std::size_t>(c.engine);
        const double baseGasK=temperatures.engineGasTemperatureK[eng];
        // JSBSim FGTurbine::GetEGT() models pre-afterburner turbine exit temperature (~950-1000 K at dry MIL)
        // and does not add reheat combustion temperature when Augmentation is active. When live native
        // target.afterburner[eng] > 0, incorporate stoichiometric kerosene afterburner core temperature rise
        // (~+820 K -> ~1750-1850 K, Mattingly / Mahulikar et al. Prog. Aerospace Sci. 2007), variable-area
        // convergent-divergent nozzle opening (+35% area), and side/rear-quarter luminous CO2/H2O exhaust plume.
        const double ab=(eng<sim::VehicleState::kMaxEngines&&std::isfinite(target.afterburner[eng]))
            ?std::clamp(target.afterburner[eng],0.,1.):0.;
        const double nozOpen=(eng<sim::VehicleState::kMaxEngines&&std::isfinite(target.nozzlePosition[eng]))
            ?std::clamp(target.nozzlePosition[eng],0.,1.):ab;
        const double effGasK=baseGasK+820.*ab;
        const auto at=bodyPoint(target,{c.centre.x-c.half.x,c.centre.y,c.centre.z},cg);
        const auto offset=delta(at,point(own.positionEcef));const auto ray=unit(offset);
        const double cosTail=ms::components::measured::dot(forward,ray);
        const double visibility=std::max(0.,cosTail);
        const double radius=std::max(c.half.y,c.half.z)*std::sqrt(policy.exhaustAreaScale*(1.+.35*ab*nozOpen));
        if(visibility>0) {
            auto hot=body;hot.direction=ray;hot.rangeM=norm(offset);
            hot.directionRate=directionRate(offset,delta(velocity(target),velocity(own)));
            hot.widthRad=2*std::atan2(radius*visibility,hot.rangeM);hot.heightRad=2*std::atan2(radius,hot.rangeM);
            hot.radianceWm2Sr=ms::components::ThermalImageReceiverV1::bandRadiance(
                effGasK,policy.exhaustEmissivity,policy.lowUm,policy.highUm);
            const double hotWeatherTau=ms::optical::weatherOpticalTransmittance(hot.rangeM,own.altitudeMslM,target.altitudeMslM,env,policy.lowUm,policy.highUm);
            hot.transmission=atmosphericIrTransmission(policy.extinctionPerM,hot.rangeM,own.altitudeMslM,target.altitudeMslM,env,policy.lowUm,policy.highUm);
            if (hotWeatherTau < 0.999) {
                const double bgRad = (dot(hot.direction, frame.up) < frame.groundHorizonCosine)
                                         ? frame.groundRadianceWm2Sr
                                         : frame.skyRadianceWm2Sr;
                hot.pathRadianceWm2Sr = hotWeatherTau * frame.skyRadianceWm2Sr + (1.0 - hotWeatherTau) * bgRad;
            } else {
                hot.pathRadianceWm2Sr = frame.skyRadianceWm2Sr;
            }
            if(hot.widthRad>0&&hot.heightRad>0){frame.patches.push_back(hot);frame.refereeAttributionIndices.push_back(source);}
        }
        if(ab>0.05) {
            const double sinAspect=std::sqrt(std::max(0.,1.-cosTail*cosTail));
            const double fuseMask=std::clamp((cosTail+.65)/.35,0.,1.);
            if(sinAspect>.10&&fuseMask>.05) {
                const auto plumeAt=bodyPoint(target,{c.centre.x-c.half.x-2.2*ab,c.centre.y,c.centre.z},cg);
                const auto plumeOffset=delta(plumeAt,point(own.positionEcef));
                const double plumeRange=norm(plumeOffset);
                if(plumeRange>0) {
                    auto plume=body;plume.direction=unit(plumeOffset);plume.rangeM=plumeRange;
                    plume.directionRate=directionRate(plumeOffset,delta(velocity(target),velocity(own)));
                    const double plumeLenM=3.2*ab*sinAspect*fuseMask;
                    const double plumeRadM=radius*0.85;
                    plume.widthRad=2*std::atan2(.5*plumeLenM,plumeRange);
                    plume.heightRad=2*std::atan2(plumeRadM,plumeRange);
                    const double plumeEmissivity=std::min(1.,policy.exhaustEmissivity)*.28;
                    plume.radianceWm2Sr=ms::components::ThermalImageReceiverV1::bandRadiance(
                        effGasK*.90,plumeEmissivity,policy.lowUm,policy.highUm);
                    const double pWeatherTau=ms::optical::weatherOpticalTransmittance(plumeRange,own.altitudeMslM,target.altitudeMslM,env,policy.lowUm,policy.highUm);
                    plume.transmission=atmosphericIrTransmission(policy.extinctionPerM,plumeRange,own.altitudeMslM,target.altitudeMslM,env,policy.lowUm,policy.highUm);
                    if (pWeatherTau < 0.999) {
                        const double bgRad = (dot(plume.direction, frame.up) < frame.groundHorizonCosine)
                                                 ? frame.groundRadianceWm2Sr
                                                 : frame.skyRadianceWm2Sr;
                        plume.pathRadianceWm2Sr = pWeatherTau * frame.skyRadianceWm2Sr + (1.0 - pWeatherTau) * bgRad;
                    } else {
                        plume.pathRadianceWm2Sr = frame.skyRadianceWm2Sr;
                    }
                    if(plume.widthRad>0&&plume.heightRad>0){frame.patches.push_back(plume);frame.refereeAttributionIndices.push_back(source);}
                }
            }
        }
    }
}
}

struct World::ThermalSnapshotV1 {
    bool hasCg=false;
    double cg[3]={0.,0.,0.};
    bool hasThermal=false;
    sim::NativeThermalSnapshotV1 thermal{};
};

ms::components::SeekerNavigationPoseV1 World::weaponNavigationPoseV1(const Entry& e) const {
    ms::components::SeekerNavigationPoseV1 result;
    const auto at=weaponLinksV1_.find(e.info.id);if(at==weaponLinksV1_.end())return result;
    const auto estimate=at->second.navigationEstimate();if(!estimate.valid)return result;
    result.timeS=estimate.timeS;result.position=estimate.position;result.velocity=estimate.velocity;
    if(at->second.strapdownNavigation) {
        const auto q=at->second.strapdownNavigation->attitudeBodyToEcef();
        const double w=q[0],x=q[1],y=q[2],z=q[3];
        result.bodyToEcef={{{1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)},
            {2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)},
            {2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)}}};
    } else {
        if(e.payloadProfile)if(const auto* d=e.payloadProfile->find("seeker"))if(d->bindings.count("receiver_model"))return {};
        const auto& s=pool_->states()[e.slot];
        result.bodyToEcef={{{s.rotationBodyToEcef[0],s.rotationBodyToEcef[3],s.rotationBodyToEcef[6]},
            {s.rotationBodyToEcef[1],s.rotationBodyToEcef[4],s.rotationBodyToEcef[7]},
            {s.rotationBodyToEcef[2],s.rotationBodyToEcef[5],s.rotationBodyToEcef[8]}}};
    }
    result.valid=true;return result;
}

void World::recordEngagement(const std::string& kind, const Entry& e, std::uint32_t target,
                             const std::string& reason, bool destroyed) {
    ms::EngagementEvent event;
    event.serial = nextCombatSerial_++;
    event.timeS = simTime_;
    event.kind = kind; event.reason = reason;
    event.entity = e.info.id; event.launcher = e.info.launcher; event.target = target;
    const auto& state = pool_->states()[e.slot];
    std::copy_n(state.positionEcef, 3, event.positionEcef);
    ms::geom::velocityEcef(state, event.velocityEcef);
    event.destroyed = destroyed;
    const auto* targetEntry=entry(target);
    recordWeaponEventGenerationV1(event,e.info.generation,targetEntry?targetEntry->info.generation:0,combatEvents_.size());
    combatEvents_.push_back(std::move(event));
}

ms::Reason World::dispense(std::uint32_t vehicle, bool flare) {
    Entry* e = entry(vehicle);
    if (!e) return ms::Reason::UnknownVehicle;
    const CountermeasureFit fit = countermeasureFitOf(e->ms);
    if (!fit.installed) return ms::Reason::NotSupported;
    if (!fit.operating) return ms::Reason::PayloadOff;
    if (!e->dispenser) e->dispenser = std::make_unique<ms::countermeasure::Dispenser>(vehicle, fit.chaff, fit.flare, fit.spec);
    const auto kind = flare ? ms::countermeasure::Kind::Flare : ms::countermeasure::Kind::Chaff;
    if (!e->dispenser->remaining(kind)) return ms::Reason::Expended;
    if (nextDecoyId_ >= kDesignations) return ms::Reason::NotSupported;
    const auto& s = pool_->states()[e->slot];
    if (s.crashed || s.diverged) return ms::Reason::PayloadOff;
    const V v = velocity(s);
    const auto& cmSpec = e->dispenser->spec();
    // Physical aft-ventral countermeasure dispenser buckets (e.g. AN/ALE-40/47 on tail boom / aft ventral fairing)
    // alternating left/right ports with squib cartridge ejection velocity from the calibrated payload card.
    const double sideSign = ((nextDecoyId_ & 1u) == 0u) ? 1.0 : -1.0;
    double portBody[3] = {-3.6, sideSign * 0.90, 1.05};
    if (const auto afIt = airframes_.find(e->info.aircraft); afIt != airframes_.end() && afIt->second && !afIt->second->panels.empty()) {
        double cg[3] = {0.0, 0.0, 0.0};
        pool_->vehicle(e->slot).cgFromOriginBodyM(cg);
        double minX = -4.0, maxY = 1.0, maxZ = 0.7;
        for (const auto& p : afIt->second->panels) {
            const auto m = p.middle();
            const double rx = m.x - cg[0];
            const double ry = std::abs(m.y - cg[1]);
            const double rz = m.z - cg[2];
            minX = std::min(minX, rx);
            maxY = std::max(maxY, ry);
            maxZ = std::max(maxZ, rz);
        }
        portBody[0] = std::clamp(minX * 0.56, -8.5, -2.5);
        portBody[1] = sideSign * std::clamp(maxY * 0.16, 0.85, 2.0);
        portBody[2] = std::clamp(maxZ + 0.35, 0.95, 2.5);
    }
    const double ejectSpdCfg = flare ? cmSpec.flareEjectSpeedMs : cmSpec.chaffEjectSpeedMs;
    // Unit aft-outboard-downward squib ejection axis (~18% aft, ~62% outboard, ~76% ventral down).
    const double ejectBody[3] = {-0.18 * ejectSpdCfg, sideSign * 0.62 * ejectSpdCfg, 0.76 * ejectSpdCfg};
    double portEcef[3] = {}, ejectEcef[3] = {};
    ms::geom::toEcef(s, portBody, portEcef);
    ms::geom::toEcef(s, ejectBody, ejectEcef);
    const double spawnPos[3] = {s.positionEcef[0] + portEcef[0], s.positionEcef[1] + portEcef[1], s.positionEcef[2] + portEcef[2]};
    const double spawnVel[3] = {v.x + ejectEcef[0], v.y + ejectEcef[1], v.z + ejectEcef[2]};
    if (!e->dispenser->dispense(kind, simTime_, {spawnPos[0], spawnPos[1], spawnPos[2]},
                              {spawnVel[0], spawnVel[1], spawnVel[2]}, nextDecoyId_)) return ms::Reason::StoreBusy;
    ++nextDecoyId_;
    {
        const double ejectSpd = std::max(std::sqrt(ejectEcef[0] * ejectEcef[0] + ejectEcef[1] * ejectEcef[1] + ejectEcef[2] * ejectEcef[2]), 1e-6);
        ipc::CombatVfxEventWireV1 cmEv{};
        cmEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::CountermeasureEject);
        cmEv.sourceVehicleId = vehicle;
        cmEv.flags = flare ? static_cast<std::uint8_t>(ipc::DecoyKindV1::Flare) : static_cast<std::uint8_t>(ipc::DecoyKindV1::Chaff);
        for (int k = 0; k < 3; ++k) {
            cmEv.positionEcef[k] = spawnPos[k];
            cmEv.velocityEcef[k] = spawnVel[k];
            cmEv.dirEcef[k] = static_cast<float>(ejectEcef[k] / ejectSpd);
        }
        cmEv.magnitude = static_cast<float>(flare ? cmSpec.flarePeakIntensityWSr : cmSpec.chaffPeakRcsM2);
        cmEv.param = static_cast<float>(flare ? cmSpec.flareLifeS : cmSpec.chaffLifeS);
        pushCombatVfxEvent(cmEv);
    }
    recordEngagement(flare ? "flare" : "chaff", *e);
    return ms::Reason::None;
}

ms::CountermeasureInventory World::countermeasures(std::uint32_t vehicle) const {
    const Entry* e = entry(vehicle);
    if (!e) return {};
    if (e->dispenser) return {e->dispenser->remaining(ms::countermeasure::Kind::Chaff),
                              e->dispenser->remaining(ms::countermeasure::Kind::Flare)};
    const CountermeasureFit fit = countermeasureFitOf(e->ms);
    if (fit.installed) return {fit.chaff, fit.flare};
    return {};
}

std::vector<ms::DecoyState> World::decoys() const {
    std::vector<ms::DecoyState> out;
    for (const auto* dispenser : dispensers()) for (const auto& d : dispenser->decoys()) {
        ms::DecoyState state;
        state.id=d.id; state.owner=d.owner; state.flare=d.kind==ms::countermeasure::Kind::Flare;
        state.ageS=std::max(0.0,simTime_-d.launchTimeS);
        state.positionEcef[0]=d.position.x; state.positionEcef[1]=d.position.y; state.positionEcef[2]=d.position.z;
        out.push_back(state);
    }
    return out;
}

std::vector<ms::EngagementEvent> World::engagementEvents(std::uint64_t since) const {
    std::vector<ms::EngagementEvent> out;
    for (const auto& event : combatEvents_) if (event.serial>since) out.push_back(event);
    return out;
}

void World::prepareEngagements() {
    const double dt = options_.dt*options_.frameSkip;
    decoyTrajectories_.clear();
    engLiveWeaponsBuf_.clear();
    auto& liveWeapons = engLiveWeaponsBuf_;
    bool needThermalSnapshots = false;
    for (auto& e : entries_) if (e && e->guidance && !e->weaponEnded && !e->arrestedBurst) {
        liveWeapons.push_back(e.get());
        if (e->seekerProvider && infrared(e->guidance->spec().seeker)) {
            const auto* clock = dynamic_cast<const ms::components::SeekerSceneClockV1*>(e->seekerProvider.get());
            if (!clock || clock->sceneCaptureDueV1(simTime_)) needThermalSnapshots = true;
        }
    }
    const auto activeDispensers = dispensers();
    if (!liveWeapons.empty()) {
        engJammersBuf_.clear();
        engDircmBuf_.clear();
        engLaserSpotsBuf_.clear();
        auto& activeJammers = engJammersBuf_;
        auto& activeDircmBeams = engDircmBuf_;
        auto& activeLaserSpots = engLaserSpotsBuf_;
        gatherActiveEaEmissions(pool_->states(), activeJammers);
        gatherActiveDircmBeams(activeDircmBeams);
        gatherActiveLaserSpots(activeLaserSpots);
        std::vector<ThermalSnapshotV1> thermalSnapshots;
        if (needThermalSnapshots) {
        thermalSnapshots.resize(entries_.size());
        for (std::size_t slot = 0; slot < entries_.size(); ++slot) {
            const auto& cand = entries_[slot];
            if (!cand || cand->info.role != ms::Role::Aircraft) continue;
            auto& snap = thermalSnapshots[slot];
            auto& model = pool_->vehicle(slot);
            if (model.cgFromOriginBodyM(snap.cg) &&
                std::all_of(snap.cg, snap.cg + 3, [](double v) { return std::isfinite(v); })) {
                snap.hasCg = true;
            }
            if (const auto* native = dynamic_cast<const sim::NativeThermalSourceV1*>(&model)) {
                snap.hasThermal = native->nativeThermalSnapshotV1(snap.thermal) && snap.thermal.ambientAvailable;
            }
        }
    }
    struct PendingEngagementEvent {
        std::string kind;
        std::uint32_t target = 0;
    };
    std::vector<std::vector<PendingEngagementEvent>> pendingEvents(liveWeapons.size());
    std::vector<std::vector<std::pair<PathKey, PathExcess>>> pendingPathMisses(liveWeapons.size());
    const bool useParallel = liveWeapons.size() > 1u && pool_->workers() > 1u;
    const bool allowDualParallel = pool_->workers() > liveWeapons.size();
    std::atomic<unsigned> remainingWeapons{static_cast<unsigned>(liveWeapons.size())};
    // Phase 1: Fan out RF ground-clutter azimuth rays across all VehiclePool workers so a single
    // overland weapon's 8 mountain azimuths never serialize the entire tick on one thread.
    // Each (weapon, az) writes to a disjoint vector and is concatenated in deterministic az order.
    struct ClutterBandGeom {
        double range, down, horizontal, grazing, area;
    };
    struct FlatBandSlot {
        std::atomic<int> state{0}; // 0=empty, 1=computing, 2=ready
        bool valid = false;
        double dGroundM = 0.0;
        double excessDb = 0.0;
    };
    struct ClutterWeaponPlan {
        V physicalPosition, physicalVelocity, up, east, north;
        ms::rf::Terminal rxOrigin;
        double rfFreqHz = 0.0, wavelength = 0.0, profStepM = 1000.0;
        double sigma0Sea = 0.0, sigma0Land = 0.0, grazingExp = 0.0;
        unsigned totalBands = 0, azSamples = 0;
        bool hasTerrainProfile = false, semi = false;
        const ms::radar::Radar* illuminator = nullptr;
        const Entry* launcher = nullptr;
        std::vector<ClutterBandGeom> bandGeom;
        std::unique_ptr<FlatBandSlot[]> flatBandCache;
        std::vector<std::vector<ms::components::RadioEchoSceneV1>> azPatches;
    };
    struct ClutterAzJob {
        ClutterWeaponPlan* plan = nullptr;
        unsigned az = 0;
    };
    std::vector<std::unique_ptr<ClutterWeaponPlan>> clutterPlans(liveWeapons.size());
    std::vector<ClutterAzJob> clutterJobs;
    // Wind-roughened sea surface clutter scaling (Nathanson/Barton Beaufort sea-state model),
    // shared identically between parallel and serial weapon clutter paths for bit-exact MT determinism.
    const double seaClutterScale = (environment_.windSpeedMs > 0.0 || environment_.windGustMs > 0.0)
        ? std::pow(10.0, (ms::radar::Radar::seaGammaDb(environment_.windSpeedMs, environment_.windGustMs)
                          - ms::radar::Radar::kGammaSeaDb) / 10.0)
        : 1.0;
    if (pool_->workers() > 1u && !liveWeapons.empty()) {
        const double baseResM = ground_ ? ground_->resolutionM() : std::numeric_limits<double>::infinity();
        const bool hasTerrainProfile = ground_ && std::isfinite(baseResM);
        const double profStepM = hasTerrainProfile ? std::max(30.0, std::min(baseResM, 1000.0)) : 1000.0;
        for (std::size_t wi = 0; wi < liveWeapons.size(); ++wi) {
            Entry* e = liveWeapons[wi];
            if (!e || !e->seekerProvider || !dynamic_cast<ms::components::SeekerExecutionV2*>(e->seekerProvider.get())) continue;
            ms::components::ReceiverConfiguration receiverScratch;
            const auto* seekerDescriptor = e->payloadProfile ? e->payloadProfile->find("seeker") : nullptr;
            const auto* receiver = resolvedReceiver(e->seekerProvider.get(), seekerDescriptor, receiverScratch);
            if (!receiver || !receiver->isRadio() || receiver->scene.groundRangeBands == 0u || receiver->scene.groundAzimuthSamples == 0u) continue;
            const auto* sceneClock = dynamic_cast<const ms::components::SeekerSceneClockV1*>(e->seekerProvider.get());
            const bool captureDue = !sceneClock || sceneClock->sceneCaptureDueV1(simTime_);
            if (!captureDue) continue;
            const auto spec = e->guidance->spec();
            const bool semi = spec.seeker == "semi_active_radar";
            const Entry* launcher = entry(e->info.launcher);
            const ms::radar::Radar* illuminator = nullptr;
            bool illuminated = false;
            if (semi) {
                const auto* d = designation(e->origin.target);
                const bool launcherAlive = launcher && launcher->slot < pool_->states().size() &&
                                           !pool_->states()[launcher->slot].crashed &&
                                           !pool_->states()[launcher->slot].diverged;
                if (d && launcherAlive && d->valid) {
                    if (d->fusedEntityV1) {
                        if (const auto fused = fusedWeaponInputV1(d->owner, d->id)) {
                            for (const auto& source : fused->sources) {
                                if (source.kind != ms::FusionSourceKindV1::LocalRadar || source.payload > 65535) continue;
                                const auto payload = static_cast<std::uint16_t>(source.payload);
                                const auto status = launcher->ms.radarStatus(payload);
                                if (status.illuminating && status.designatedTrack == source.track) {
                                    illuminator = launcher->ms.radar(payload);
                                    illuminated = true;
                                    break;
                                }
                            }
                        }
                    } else {
                        const auto r = launcher->ms.radarStatus(d->payload);
                        illuminated = d->source == comm::kNoSystem && r.illuminating && r.designatedTrack == d->track;
                        if (illuminated) illuminator = launcher->ms.radar(d->payload);
                    }
                }
                if (!(illuminated && illuminator && launcher)) continue;
            } else if (const auto* nativeSeeker = dynamic_cast<const ms::components::EngineeringSeekerV3*>(e->seekerProvider.get())) {
                if (!nativeSeeker->radioExposureDueV1(simTime_)) continue;
            }
            const auto& s = pool_->states()[e->slot];
            const V physicalPosition = point(s.positionEcef);
            const double h = std::max(1., s.altitudeAglM), earth = length(physicalPosition) - h;
            const double maximum = std::min(receiver->scene.groundRangeM, std::sqrt(std::max(0., (earth + h) * (earth + h) - earth * earth)));
            if (!(maximum > h)) continue;
            auto plan = std::make_unique<ClutterWeaponPlan>();
            plan->physicalPosition = physicalPosition;
            plan->physicalVelocity = velocity(s);
            const V upRaw{std::cos(s.latitudeRad) * std::cos(s.longitudeRad), std::cos(s.latitudeRad) * std::sin(s.longitudeRad), std::sin(s.latitudeRad)};
            plan->up = ms::components::measured::unit(upRaw);
            plan->east = ms::components::measured::unit(ms::components::measured::cross(V{0, 0, 1}, plan->up));
            if (length(plan->east) < .5) plan->east = V{s.rotationBodyToEcef[1], s.rotationBodyToEcef[4], s.rotationBodyToEcef[7]};
            plan->north = ms::components::measured::cross(plan->up, plan->east);
            plan->rxOrigin = ms::rf::Terminal{s.latitudeRad, s.longitudeRad, s.altitudeMslM};
            const double radioFreqHz = semi && illuminator ? illuminator->spec().frequencyHz : receiver->radio.frequencyHz;
            plan->wavelength = 299792458. / radioFreqHz;
            plan->rfFreqHz = semi && illuminator ? illuminator->spec().frequencyHz : e->seekerProvider->config().engineering.frequencyHz;
            plan->profStepM = profStepM;
            plan->hasTerrainProfile = hasTerrainProfile;
            plan->semi = semi;
            plan->illuminator = illuminator;
            plan->launcher = launcher;
            plan->sigma0Sea = receiver->scene.groundSigma0Sea * seaClutterScale;
            plan->sigma0Land = receiver->scene.groundSigma0Land;
            plan->grazingExp = receiver->scene.groundGrazingExponent;
            plan->totalBands = receiver->scene.groundRangeBands;
            plan->azSamples = receiver->scene.groundAzimuthSamples;
            const double dr = (maximum - h) / plan->totalBands;
            plan->bandGeom.resize(plan->totalBands);
            for (unsigned band = 0; band < plan->totalBands; ++band) {
                const double range = h + (band + .5) * dr;
                const double down = std::clamp(((earth + h) * (earth + h) + range * range - earth * earth) / (2 * (earth + h) * range), 0., 1.);
                const double horizontal = std::sqrt(1.0 - down * down);
                const double grazing = std::clamp(((earth + h) * (earth + h) - range * range - earth * earth) / (2 * earth * range), 0., 1.);
                const double area = 2 * 3.14159265358979323846 * range * dr / plan->azSamples;
                plan->bandGeom[band] = {range, down, horizontal, grazing, area};
            }
            plan->flatBandCache = std::make_unique<FlatBandSlot[]>(plan->totalBands);
            plan->azPatches.resize(plan->azSamples);
            ClutterWeaponPlan* rawPlan = plan.get();
            clutterPlans[wi] = std::move(plan);
            for (unsigned az = 0; az < rawPlan->azSamples; ++az) clutterJobs.push_back({rawPlan, az});
        }
        if (!clutterJobs.empty()) {
            const auto runClutterAz = [&](const ClutterAzJob& job) {
                ClutterWeaponPlan& pl = *job.plan;
                const unsigned az = job.az;
                auto& patchesOut = pl.azPatches[az];
                patchesOut.reserve(pl.totalBands);
                constexpr double kEarthBulge = 1.0 / (2.0 * (6371e3 * 4.0 / 3.0));
                const double phi = 2 * 3.14159265358979323846 * (az + .5) / pl.azSamples;
                const double cosPhi = std::cos(phi), sinPhi = std::sin(phi);
                const auto horizDir = ms::components::measured::add(
                    ms::components::measured::scale(pl.north, cosPhi),
                    ms::components::measured::scale(pl.east, sinPhi));
                const auto& farG = pl.bandGeom[pl.totalBands - 1u];
                const auto farRay = ms::components::measured::add(
                    ms::components::measured::scale(pl.up, -farG.down),
                    ms::components::measured::scale(horizDir, farG.horizontal));
                const auto farPlace = terminal(ms::components::measured::add(
                    pl.physicalPosition, ms::components::measured::scale(farRay, farG.range)));
                const double dFar = geo::distanceM(pl.rxOrigin.latitudeRad, pl.rxOrigin.longitudeRad, farPlace.latitudeRad, farPlace.longitudeRad);
                double rayHeights[2001];
                int nRay = 3;
                double raySpacing = 1.0;
                bool rayFlat = true;
                int firstNonFlat = 0;
                double rayFlatH = 0.0;
                if (pl.hasTerrainProfile && dFar > 0.0) {
                    nRay = std::clamp(static_cast<int>(std::ceil(dFar / pl.profStepM)) + 1, 3, 2001);
                    raySpacing = dFar / static_cast<double>(nRay - 1);
                    firstNonFlat = nRay;
                    std::fill_n(rayHeights, nRay, 0.0);
                    ground_->profile(pl.rxOrigin.latitudeRad, pl.rxOrigin.longitudeRad, farPlace.latitudeRad, farPlace.longitudeRad,
                                     nRay, raySpacing, rayHeights);
                    rayFlatH = std::isfinite(rayHeights[0]) ? std::max(0.0, rayHeights[0]) : 0.0;
                    for (int ri = 0; ri < nRay; ++ri) {
                        const double hv = std::isfinite(rayHeights[ri]) ? std::max(0.0, rayHeights[ri]) : 0.0;
                        rayHeights[ri] = hv;
                        if (hv != rayFlatH) {
                            if (rayFlat) firstNonFlat = ri;
                            rayFlat = false;
                        }
                    }
                } else if (ground_ && dFar > 0.0) {
                    const double hv = ground_->pointHeightAboveEllipsoidM(pl.rxOrigin.latitudeRad, pl.rxOrigin.longitudeRad);
                    rayFlatH = std::isfinite(hv) ? std::max(0.0, hv) : 0.0;
                    rayFlat = true;
                    firstNonFlat = nRay;
                }
                int prefixScanned = 0;
                int maxObstIdx = -1;
                double maxObstSlope = -std::numeric_limits<double>::infinity();
                for (unsigned band = 0; band < pl.totalBands; ++band) {
                    const auto& bg = pl.bandGeom[band];
                    const auto ray = ms::components::measured::add(
                        ms::components::measured::scale(pl.up, -bg.down),
                        ms::components::measured::scale(horizDir, bg.horizontal));
                    auto at = ms::components::measured::add(pl.physicalPosition, ms::components::measured::scale(ray, bg.range));
                    const auto place = terminal(at);
                    const double dBand = geo::distanceM(pl.rxOrigin.latitudeRad, pl.rxOrigin.longitudeRad, place.latitudeRad, place.longitudeRad);
                    double terrain = rayFlatH;
                    int kBand = 3;
                    bool bandPrefixFlat = rayFlat;
                    if (!rayFlat && pl.hasTerrainProfile && dFar > 0.0) {
                        const double fIdx = std::clamp(dBand / dFar, 0.0, 1.0) * static_cast<double>(nRay - 1);
                        const int i0 = std::clamp(static_cast<int>(std::floor(fIdx)), 0, nRay - 2);
                        const double frac = fIdx - static_cast<double>(i0);
                        terrain = rayHeights[i0] * (1.0 - frac) + rayHeights[i0 + 1] * frac;
                        kBand = std::clamp(static_cast<int>(std::lround(fIdx)) + 1, 3, nRay);
                        if (i0 + 1 < firstNonFlat && kBand <= firstNonFlat) {
                            bandPrefixFlat = true;
                            terrain = rayFlatH;
                        } else if (ground_) {
                            const double exactH = ground_->pointHeightAboveEllipsoidM(place.latitudeRad, place.longitudeRad);
                            if (std::isfinite(exactH)) terrain = std::max(0.0, exactH);
                        }
                    }
                    if (!std::isfinite(terrain)) continue;
                    if (!bandPrefixFlat && dBand > 0.0) {
                        const int limitIdx = std::min(kBand - 2, nRay - 2);
                        for (int ri = std::max(1, prefixScanned + 1); ri <= limitIdx; ++ri) {
                            const double di = raySpacing * static_cast<double>(ri);
                            const double slope = (rayHeights[ri] - pl.rxOrigin.heightM) / di - di * kEarthBulge;
                            if (slope > maxObstSlope) {
                                maxObstSlope = slope;
                                maxObstIdx = ri;
                            }
                        }
                        if (limitIdx > prefixScanned) prefixScanned = limitIdx;
                        if (maxObstIdx >= 1 && maxObstIdx <= limitIdx) {
                            const double diMax = raySpacing * static_cast<double>(maxObstIdx);
                            if (diMax < dBand) {
                                const double clrMax = pl.rxOrigin.heightM + ((terrain - pl.rxOrigin.heightM) / dBand) * diMax -
                                                      diMax * (dBand - diMax) * kEarthBulge - rayHeights[maxObstIdx];
                                if (clrMax < -5.0) continue;
                            }
                        }
                    }
                    double xyz[3];
                    ms::rf::geodeticToEcef(place.latitudeRad, place.longitudeRad, terrain, xyz);
                    at = point(xyz);
                    const double sigma = (terrain <= 0 ? pl.sigma0Sea : pl.sigma0Land) *
                                         std::pow(bg.grazing, pl.grazingExp) * bg.area;
                    std::optional<ms::components::SeekerSceneV3> physical;
                    if (!pl.semi && bandPrefixFlat && rayFlatH == 0.0) {
                        const double rise = (0.0 - pl.rxOrigin.heightM) / std::max(dBand, 1e-9);
                        const int nBand = std::clamp(static_cast<int>(std::ceil(dBand / pl.profStepM)) + 1, 3, 2001);
                        const double spBand = dBand / static_cast<double>(nBand - 1);
                        auto rayAt = [&](int idx) noexcept {
                            const double di = spBand * idx;
                            return pl.rxOrigin.heightM + rise * di - di * (dBand - di) * kEarthBulge;
                        };
                        double clr = std::min(rayAt(1), rayAt(nBand - 2));
                        if (spBand > 0.0) {
                            const double xStar = 0.5 * (dBand - rise / kEarthBulge);
                            const int lo = std::clamp(static_cast<int>(std::floor(xStar / spBand)), 1, nBand - 2);
                            for (int idx = std::max(1, lo - 1); idx <= std::min(nBand - 2, lo + 2); ++idx)
                                clr = std::min(clr, rayAt(idx));
                        }
                        if (clr < 0.0) continue;
                        auto& fc = pl.flatBandCache[band];
                        double excessDb = 0.0;
                        if (fc.state.load(std::memory_order_acquire) == 2 && std::abs(dBand - fc.dGroundM) <= 100.0) {
                            if (!fc.valid) continue;
                            excessDb = fc.excessDb;
                        } else {
                            ms::rf::PathOptions path;
                            path.frequencyHz = pl.rfFreqHz;
                            path.skipLossIfMasked = true;
                            applyEnvironmentRain(path);
                            const auto pr = ms::rf::computePathFromProfile(
                                pl.rxOrigin, {place.latitudeRad, place.longitudeRad, 0.0},
                                path, nullptr, nBand, spBand, 0.0);
                            const bool ok = !pr.terrainMasked && std::isfinite(pr.totalDb) && std::isfinite(pr.freeSpaceDb);
                            int expected = 0;
                            if (fc.state.compare_exchange_strong(expected, 1, std::memory_order_acq_rel)) {
                                fc.valid = ok;
                                fc.dGroundM = dBand;
                                fc.excessDb = ok ? std::max(0.0, pr.totalDb - pr.freeSpaceDb) : 0.0;
                                fc.state.store(2, std::memory_order_release);
                            }
                            if (!ok) continue;
                            excessDb = std::max(0.0, pr.totalDb - pr.freeSpaceDb);
                        }
                        ms::components::SeekerSceneV3 sc;
                        sc.rangeM = length(delta(at, pl.physicalPosition));
                        sc.rcsM2 = sigma;
                        sc.receiverExcessLossDb = excessDb;
                        physical = sc;
                    } else {
                        ms::rf::PathOptions path;
                        path.ground = ground_.get();
                        path.frequencyHz = pl.rfFreqHz;
                        path.skipLossIfMasked = true;
                        applyEnvironmentRain(path);
                        ms::rf::PathResult pr;
                        if (bandPrefixFlat) {
                            const int nBand = std::clamp(static_cast<int>(std::ceil(dBand / pl.profStepM)) + 1, 3, 2001);
                            const double spBand = dBand / static_cast<double>(nBand - 1);
                            pr = ms::rf::computePathFromProfile(
                                pl.rxOrigin, {place.latitudeRad, place.longitudeRad, terrain},
                                path, nullptr, nBand, spBand, rayFlatH);
                        } else if (pl.hasTerrainProfile && dFar > 0.0 && kBand >= 3 && kBand <= nRay) {
                            const double spSlice = dBand / static_cast<double>(kBand - 1);
                            const double savedEnd = rayHeights[kBand - 1];
                            rayHeights[kBand - 1] = terrain;
                            pr = ms::rf::computePathFromProfile(
                                pl.rxOrigin, {place.latitudeRad, place.longitudeRad, terrain},
                                path, rayHeights, kBand, spSlice, 0.0);
                            rayHeights[kBand - 1] = savedEnd;
                        } else {
                            pr = ms::rf::computePath(
                                pl.rxOrigin, {place.latitudeRad, place.longitudeRad, terrain}, path);
                        }
                        if (pr.terrainMasked || !std::isfinite(pr.totalDb) || !std::isfinite(pr.freeSpaceDb)) continue;
                        ms::components::SeekerSceneV3 sc;
                        sc.rangeM = length(delta(at, pl.physicalPosition));
                        sc.rcsM2 = sigma;
                        sc.receiverExcessLossDb = std::max(0.0, pr.totalDb - pr.freeSpaceDb);
                        if (pl.semi && pl.illuminator && pl.launcher) {
                            const auto& tx = pool_->states()[pl.launcher->slot];
                            const auto txDelta = delta(at, point(tx.positionEcef));
                            const double raw[3] = {txDelta.x, txDelta.y, txDelta.z};
                            double body[3];
                            ms::geom::toBody(tx, raw, body);
                            const auto transmitter = ms::rf::computePath(
                                {tx.latitudeRad, tx.longitudeRad, tx.altitudeMslM},
                                {place.latitudeRad, place.longitudeRad, terrain}, path);
                            if (transmitter.terrainMasked || !std::isfinite(transmitter.totalDb) || !std::isfinite(transmitter.freeSpaceDb)) continue;
                            sc.transmitterRangeM = length(txDelta);
                            sc.transmitterPowerW = pl.illuminator->spec().averagePowerW;
                            const double tAz = pl.illuminator->beamAzimuthRad(), tEl = pl.illuminator->beamElevationRad();
                            const V beam{std::cos(tEl) * std::cos(tAz), std::cos(tEl) * std::sin(tAz), -std::sin(tEl)};
                            const V direction = ms::components::measured::unit(V{body[0], body[1], body[2]});
                            if (pl.illuminator->spec().aperture.electronic) {
                                const double spacing = 2 * 3.14159265358979323846 / pl.illuminator->spec().azimuthFaces;
                                const double centre = std::round(std::atan2(beam.y, beam.x) / spacing) * spacing;
                                const double c = std::cos(centre), sn = std::sin(centre);
                                const double local[3] = {c * direction.x + sn * direction.y, -sn * direction.x + c * direction.y, direction.z};
                                sc.transmitterGainLinear = pl.illuminator->pattern().gain(local, -sn * beam.x + c * beam.y, beam.z);
                            } else {
                                const auto y = ms::components::measured::unit(V{-beam.y, beam.x, 0});
                                const auto z = ms::components::measured::cross(beam, y);
                                const double local[3] = {dot(direction, beam), dot(direction, y), dot(direction, z)};
                                sc.transmitterGainLinear = pl.illuminator->pattern().gain(local);
                            }
                            sc.transmitterExcessLossDb = std::max(0.0, transmitter.totalDb - transmitter.freeSpaceDb);
                            sc.transmitterFrequencyHz = pl.illuminator->spec().frequencyHz;
                        }
                        physical = sc;
                    }
                    if (!physical) continue;
                    ms::components::RadioEchoSceneV1 echo;
                    echo.direction = ms::components::measured::unit(delta(at, pl.physicalPosition));
                    echo.receiverRangeM = physical->rangeM;
                    echo.transmitterRangeM = physical->transmitterRangeM;
                    echo.delayRangeM = pl.semi ? .5 * (echo.receiverRangeM + echo.transmitterRangeM) : echo.receiverRangeM;
                    echo.dopplerHz = dot(pl.physicalVelocity, echo.direction) / pl.wavelength;
                    if (pl.semi && pl.launcher) {
                        const auto& tx = pool_->states()[pl.launcher->slot];
                        echo.dopplerHz += dot(velocity(tx), ms::components::measured::unit(delta(at, point(tx.positionEcef)))) / pl.wavelength;
                    } else echo.dopplerHz *= 2;
                    echo.rcsM2 = sigma;
                    echo.transmitterPowerW = physical->transmitterPowerW;
                    echo.transmitterGainLinear = physical->transmitterGainLinear;
                    echo.receiverExcessLossDb = physical->receiverExcessLossDb;
                    echo.transmitterExcessLossDb = physical->transmitterExcessLossDb;
                    patchesOut.push_back(echo);
                }
            };
            // Run az=0 per weapon first so flatBandCache is always seeded deterministically
            // by az=0 identically to the single-worker path, eliminating thread-schedule races.
            std::vector<ClutterAzJob> seedJobs, restJobs;
            seedJobs.reserve(clutterPlans.size());
            restJobs.reserve(clutterJobs.size());
            for (const auto& job : clutterJobs) {
                if (job.az == 0u) seedJobs.push_back(job);
                else restJobs.push_back(job);
            }
            if (seedJobs.size() > 1u) {
                pool_->forEach(seedJobs.size(), [&](std::size_t i) { runClutterAz(seedJobs[i]); });
            } else if (seedJobs.size() == 1u) {
                runClutterAz(seedJobs[0]);
            }
            if (restJobs.size() > 1u) {
                pool_->forEach(restJobs.size(), [&](std::size_t i) { runClutterAz(restJobs[i]); });
            } else if (restJobs.size() == 1u) {
                runClutterAz(restJobs[0]);
            }
        }
    }
    const auto processWeapon = [&](std::size_t wi) {
        struct JobDoneGuard {
            std::atomic<unsigned>& counter;
            ~JobDoneGuard() noexcept { counter.fetch_sub(1u, std::memory_order_relaxed); }
        } doneGuard{remainingWeapons};
        ms::components::ReticleNestedPoolGuard nestedGuard(useParallel ? &remainingWeapons : nullptr, pool_->workers());
        ms::components::DualBandParallelGuardV1 dualGuard(allowDualParallel);
        Entry* e = liveWeapons[wi];
        auto& eventsOut = pendingEvents[wi];
        auto& pathMissesOut = pendingPathMisses[wi];
        const auto& s=pool_->states()[e->slot];
        const auto spec=e->guidance->spec();
        const bool heat=infrared(spec.seeker);
        ms::weapon::Input in;
        const V physicalPosition=point(s.positionEcef),physicalVelocity=velocity(s);
        in.position=physicalPosition;in.velocity=physicalVelocity;in.dtS=dt;
        if(const auto binding=weaponLinksV1_.find(e->info.id);binding!=weaponLinksV1_.end()) {
            const auto nav=binding->second.navigationEstimate();
            if(nav.valid){in.position=nav.position;in.velocity=nav.velocity;}
        }
        in.boresight=V{s.rotationBodyToEcef[0],s.rotationBodyToEcef[3],s.rotationBodyToEcef[6]};
        in.ageS=simTime_-e->info.launchTimeS;
        in.launchCue=heat?e->launchSeekerCue:0;
        in.up={std::cos(s.latitudeRad)*std::cos(s.longitudeRad),std::cos(s.latitudeRad)*std::sin(s.longitudeRad),std::sin(s.latitudeRad)};
        in.altitudeAglM=s.altitudeAglM;
        if(!e->seekerProvider) {
            // A formally uninstalled terminal seeker cannot enumerate candidate
            // truth or refresh the authorized launch-time aimpoint.
            const auto output=e->guidance->update(in);
            e->guidanceDecisionTimeS=simTime_;
            e->origin.phase=output.phase;e->origin.holding=0;
            e->origin.tracking=false;e->origin.supported=false;
            e->origin.timeToGoS=output.timeToGoS;e->origin.timeToActiveS=output.timeToActiveS;
            e->origin.burning=e->plantProviders.propulsion && e->plantProviders.propulsion->burning(totalWeaponThrust(s));
            e->guidanceDemand[0]=output.acceleration.x;e->guidanceDemand[1]=output.acceleration.y;e->guidanceDemand[2]=output.acceleration.z;
            return;
        }
        const auto& seeker=e->seekerProvider->config();
        const bool finiteSensor=seeker.engineering.version==3;
        ms::components::ReceiverConfiguration receiverScratch;
        const auto* seekerDescriptor=e->payloadProfile?e->payloadProfile->find("seeker"):nullptr;
        const bool physicalDeclared=seekerDescriptor&&seekerDescriptor->bindings.count("receiver_model");
        const auto* receiver=resolvedReceiver(e->seekerProvider.get(),seekerDescriptor,receiverScratch);
        const auto* reticle=receiver&&receiver->reticle?&*receiver->reticle:nullptr;
        const auto* thermalScenePolicy=receiver?&receiver->primaryScene():nullptr;
        const bool dualThermal=receiver&&receiver->isDualThermal();
        const bool thermalReceiver=receiver&&receiver->isThermal();
        const bool radioReceiver=receiver&&receiver->isRadio();
        const auto* sceneClock=dynamic_cast<const ms::components::SeekerSceneClockV1*>(e->seekerProvider.get());
        bool captureGroundScene=!sceneClock||sceneClock->sceneCaptureDueV1(simTime_);
        std::vector<ms::components::SeekerSceneV3> sensorScenes;
        const auto* d=designation(e->origin.target);
        const Entry* launcher=entry(e->info.launcher);
        const ms::radar::Radar* illuminator=nullptr;
        std::uint64_t illuminatedTrack=0;
        std::optional<ms::FusedEntityV1> deliveredInput;
        const auto link=weaponLinksV1_.find(e->info.id);
        if(link!=weaponLinksV1_.end()&&e->info.generation==link->second.generation)deliveredInput=link->second.channel->input();
        if(deliveredInput) {
            const auto& f=*deliveredInput;const double age=simTime_-f.timeS;
            in.supported=true;
            in.estimate=ms::weapon::Observation{e->origin.target,
                {f.stateEcef[0]+age*f.stateEcef[1],f.stateEcef[2]+age*f.stateEcef[3],f.stateEcef[4]+age*f.stateEcef[5]},
                {f.stateEcef[1],f.stateEcef[3],f.stateEcef[5]},false};
        }
        const bool launcherAlive = launcher && launcher->slot < pool_->states().size() &&
                                   !pool_->states()[launcher->slot].crashed &&
                                   !pool_->states()[launcher->slot].diverged;
        if(d && launcherAlive && d->valid) {
            if(d->fusedEntityV1) {
                if(const auto fused=fusedWeaponInputV1(d->owner,d->id))for(const auto& source:fused->sources) {
                    if(source.kind!=ms::FusionSourceKindV1::LocalRadar||source.payload>65535)continue;
                    const auto payload=static_cast<std::uint16_t>(source.payload);
                    const auto status=launcher->ms.radarStatus(payload);
                    if(status.illuminating&&status.designatedTrack==source.track) {
                        illuminator=launcher->ms.radar(payload);illuminatedTrack=source.track;in.illuminated=true;break;
                    }
                }
            } else {
                const auto r=launcher->ms.radarStatus(d->payload);
                in.illuminated=d->source==comm::kNoSystem&&r.illuminating&&r.designatedTrack==d->track;
                if(in.illuminated){illuminator=launcher->ms.radar(d->payload);illuminatedTrack=d->track;}
            }
        }
        const bool semi=spec.seeker=="semi_active_radar";
        const bool passiveRf=spec.seeker=="passive_rf";
        const bool insGps=spec.seeker=="ins_gps";
        const bool semiLaser=spec.seeker=="semi_active_laser";
        // INS/GPS munitions (e.g. GBU-31 JDAM) derive ownship position/velocity strictly from
        // their onboard NavigationV1 4-state Kalman INS/GPS filter (WorldWeaponLinks.cpp), which
        // integrates real IMU bias/noise drift whenever evaluateWeaponGnssJamming() denies GNSS.
        ms::components::ThermalSceneFrameV1 thermalScene;
        ms::components::ThermalSceneFrameV1 secondThermalScene;
        if(thermalReceiver) {
            if(captureGroundScene) {
                const V* bs = in.boresight ? &*in.boresight : nullptr;
                thermalScene=thermalBackground(*thermalScenePolicy,s,simTime_,environment_,bs);
                if(dualThermal)secondThermalScene=thermalBackground(*receiver->secondBandScene,s,simTime_,environment_,bs);
            } else {
                thermalScene.timeS=simTime_;thermalScene.up=in.up;
                if(dualThermal){secondThermalScene.timeS=simTime_;secondThermalScene.up=in.up;}
            }
        }
        ms::components::RadioSceneFrameV1 radioScene;radioScene.timeS=simTime_;radioScene.up=in.up;
        if(radioReceiver){radioScene.frequencyHz=semi&&illuminator?illuminator->spec().frequencyHz:receiver->radio.frequencyHz;
            radioScene.illuminationAvailable=semi&&in.illuminated&&illuminator&&launcher;
            if(radioScene.illuminationAvailable){radioScene.illuminationWaveform=illuminator->waveform();
                radioScene.illuminationClock=illuminator->illuminationClockV1();}
            radioScene.altitudeM=std::max(0.,s.altitudeAglM);}
        // Determine whether an actual RF detector exposure will run this tick.
        // During active-radar midcourse (before warm-up/activation window completes) and on non-sample ticks,
        // EngineeringSeekerV3::sampleImpl skips radio_.expose() completely while keeping servo, navigation,
        // activation clock, and SARH illumination clock live — skipping unused target/chaff/jammer RF paths is bit-exact.
        bool radioExposureDue=captureGroundScene;
        bool radioJammersDue=captureGroundScene;
        if(radioReceiver) {
            if(semi) {
                radioExposureDue=captureGroundScene&&radioScene.illuminationAvailable;
                radioJammersDue=captureGroundScene;
            } else if(const auto* nativeSeeker=dynamic_cast<const ms::components::EngineeringSeekerV3*>(e->seekerProvider.get())) {
                radioExposureDue=nativeSeeker->radioExposureDueV1(simTime_);
                radioJammersDue=radioExposureDue;
            }
        }
        const bool buildThermalScene=thermalReceiver?captureGroundScene:(radioReceiver?radioExposureDue:true);
        const auto illuminatedCandidate=[&](V position) {
            if (!semi) return true;
            if (!illuminator || !in.illuminated || !launcher || !illuminator->illuminating()
                || illuminator->designated()!=illuminatedTrack) return false;
            const auto& transmitter=pool_->states()[launcher->slot];
            if (transmitter.crashed || transmitter.diverged) return false;
            const V ray=delta(position,point(transmitter.positionEcef));
            const double raw[3]={ray.x,ray.y,ray.z}; double body[3]; ms::geom::toBody(transmitter,raw,body);
            if (!e->seekerProvider->illuminated(body,illuminator->beamAzimuthRad(),illuminator->beamElevationRad(),
                    illuminator->pattern().beamwidthRad(false),illuminator->pattern().beamwidthRad(true))) return false;
            ms::rf::PathOptions path; path.ground=ground_.get(); path.skipLossIfMasked=true; path.frequencyHz=illuminator->spec().frequencyHz;
            path.skipLossIfMasked=true;
            if (!std::isfinite(path.frequencyHz) || path.frequencyHz<=0) return false;
            return !ms::rf::computePath({transmitter.latitudeRad,transmitter.longitudeRad,transmitter.altitudeMslM},terminal(position),path).terrainMasked;
        };
        const auto cachedEntityPath=[&](std::uint32_t targetId,const ms::rf::Terminal& bTerm,double targetAglM,double freqHz,
                                        bool& outMasked,double& outExcessDb) {
            const bool highAlt=(targetId!=0u&&s.altitudeAglM>500.0&&targetAglM>500.0);
            const std::uint32_t idLo=std::min(e->info.id,targetId),idHi=std::max(e->info.id,targetId);
            const PathKey key{idLo,idHi,freqHz};
            if(highAlt) {
                if(const PathExcess* cached=pathExcess_.find(key);cached&&simTime_-cached->timeS<0.25) {
                    outMasked=cached->terrainMasked;
                    outExcessDb=cached->excessDb;
                    return;
                }
                for(auto it=pathMissesOut.rbegin();it!=pathMissesOut.rend();++it) {
                    if(it->first==key) {
                        outMasked=it->second.terrainMasked;
                        outExcessDb=it->second.excessDb;
                        return;
                    }
                }
            }
            ms::rf::PathOptions po;po.ground=ground_.get();po.frequencyHz=freqHz;po.skipLossIfMasked=true;
            applyEnvironmentRain(po);
            const auto pr=ms::rf::computePath({s.latitudeRad,s.longitudeRad,s.altitudeMslM},bTerm,po);
            outMasked=pr.terrainMasked||!std::isfinite(pr.totalDb)||!std::isfinite(pr.freeSpaceDb);
            outExcessDb=outMasked?0.0:std::max(0.0,pr.totalDb-pr.freeSpaceDb);
            if(highAlt) {
                // Buffer locally during parallel weapon evaluation and merge serially after pool_->forEach.
                pathMissesOut.push_back({key,{simTime_,outExcessDb,outMasked,!outMasked}});
            }
        };
        const auto sceneFor=[&](V position,double rcs,std::uint32_t targetId=0u,double targetAglM=0.0)->std::optional<ms::components::SeekerSceneV3> {
            ms::components::SeekerSceneV3 scene;scene.rangeM=length(delta(position,physicalPosition));scene.rcsM2=rcs;
            const double freqHz=semi&&illuminator?illuminator->spec().frequencyHz:seeker.engineering.frequencyHz;
            bool rxMasked=false;double rxExcess=0.0;
            cachedEntityPath(targetId,terminal(position),targetAglM,freqHz,rxMasked,rxExcess);
            if(rxMasked)return std::nullopt;
            scene.receiverExcessLossDb=heat?0:rxExcess;
            if(semi&&illuminator&&launcher) {
                ms::rf::PathOptions path;path.ground=ground_.get();path.frequencyHz=freqHz;path.skipLossIfMasked=true;
                applyEnvironmentRain(path);
                const auto& tx=pool_->states()[launcher->slot];
                const auto ray=delta(position,point(tx.positionEcef));const double raw[3]={ray.x,ray.y,ray.z};double body[3];ms::geom::toBody(tx,raw,body);
                const auto transmitter=ms::rf::computePath({tx.latitudeRad,tx.longitudeRad,tx.altitudeMslM},terminal(position),path);
                if(transmitter.terrainMasked||!std::isfinite(transmitter.totalDb)||!std::isfinite(transmitter.freeSpaceDb))return std::nullopt;
                scene.transmitterRangeM=length(ray);scene.transmitterPowerW=illuminator->spec().averagePowerW;
                const double az=illuminator->beamAzimuthRad(),el=illuminator->beamElevationRad();
                const V beam{std::cos(el)*std::cos(az),std::cos(el)*std::sin(az),-std::sin(el)};
                const V direction=ms::components::measured::unit(V{body[0],body[1],body[2]});
                if(illuminator->spec().aperture.electronic) {
                    const double spacing=2*3.14159265358979323846/illuminator->spec().azimuthFaces;
                    const double centre=std::round(std::atan2(beam.y,beam.x)/spacing)*spacing;
                    const double c=std::cos(centre),sn=std::sin(centre);
                    const double local[3]={c*direction.x+sn*direction.y,-sn*direction.x+c*direction.y,direction.z};
                    scene.transmitterGainLinear=illuminator->pattern().gain(local,-sn*beam.x+c*beam.y,beam.z);
                } else {
                    const auto y=ms::components::measured::unit(V{-beam.y,beam.x,0});
                    const auto z=ms::components::measured::cross(beam,y);
                    const double face[3]={dot(direction,beam),dot(direction,y),dot(direction,z)};
                    scene.transmitterGainLinear=illuminator->pattern().gain(face);
                }
                scene.transmitterExcessLossDb=std::max(0.,transmitter.totalDb-transmitter.freeSpaceDb);
                scene.transmitterFrequencyHz=illuminator->spec().frequencyHz;
            }
            return scene;
        };
        // Seeker observations, not omniscient updates: range, aspect, gimbal and Doppler gates.
        // basis: assumed. IR aspect/afterburner factors, 28 m/s notch and decoy response are game estimates.
        if (passiveRf) {
            // Genuine passive anti-radiation homing (AGM-88E / YJ-91):
            // observes STRICTLY live emitting radars in World::emissions_ (never target truth!).
            // If the SAM radar shuts down (EMCON blink), the emission vanishes from emissions_,
            // dropping tracking so Guidance transitions to INS last-known-emitter memory.
            constexpr double kFourPiOverC = 4.0 * 3.14159265358979323846 / 299792458.0;
            for (const ms::Emission& em : emissions_) {
                if (!em.state || em.state->crashed || em.state->diverged ||
                    em.entity == e->info.id || em.entity == e->info.launcher) continue;
                if (em.mode != ms::EmitterMode::Search && em.mode != ms::EmitterMode::Lock &&
                    em.mode != ms::EmitterMode::Illumination) continue;
                const double watts = em.peakPowerW > 0.0 ? em.peakPowerW : em.powerW;
                if (!(watts > 0.0)) continue;
                if (em.frequencyHz < spec.armBandMinHz || em.frequencyHz > spec.armBandMaxHz) continue;
                const V emPos = point(em.state->positionEcef);
                const V rel = delta(emPos, physicalPosition);
                const double range = length(rel);
                if (range < seeker.minimumRangeM || range > spec.acquireM) continue;
                // Real P.528 + terrain masking + transmitter antenna gain + AGM-88E/YJ-91 cavity-backed spiral Rx pattern.
                bool masked = false;
                double excessDb = 0.0;
                const std::uint32_t idLo = std::min(e->info.id, em.entity);
                const std::uint32_t idHi = std::max(e->info.id, em.entity);
                const PathKey pk{idLo, idHi, em.frequencyHz};
                // Shorten propagation cache TTL at low AGL (< 1500 m) or terminal range (< 15 km) so diving ARMs
                // unmask promptly after clearing terrain ridges.
                const double armCacheTtlS = (s.altitudeAglM < 1500.0 || range < 15000.0) ? 0.15 : 0.5;
                bool armCacheHit = false;
                if (const PathExcess* hit = pathExcess_.find(pk); hit && simTime_ - hit->timeS < armCacheTtlS) {
                    masked = hit->terrainMasked || !hit->hasLoss;
                    excessDb = hit->excessDb;
                    armCacheHit = true;
                } else {
                    for (auto it = pathMissesOut.rbegin(); it != pathMissesOut.rend(); ++it) {
                        if (it->first == pk) {
                            masked = it->second.terrainMasked || !it->second.hasLoss;
                            excessDb = it->second.excessDb;
                            armCacheHit = true;
                            break;
                        }
                    }
                }
                if (!armCacheHit) {
                    ms::rf::PathOptions po;
                    po.ground = ground_.get();
                    po.frequencyHz = em.frequencyHz;
                    po.skipLossIfMasked = true;
                    applyEnvironmentRain(po);
                    const auto pr = ms::rf::computePath(
                        {s.latitudeRad, s.longitudeRad, s.altitudeMslM},
                        {em.state->latitudeRad, em.state->longitudeRad, em.state->altitudeMslM}, po);
                    masked = pr.terrainMasked || !std::isfinite(pr.totalDb) || !std::isfinite(pr.freeSpaceDb);
                    excessDb = masked ? 0.0 : std::max(0.0, pr.totalDb - pr.freeSpaceDb);
                    pathMissesOut.push_back({pk, {simTime_, excessDb, masked, !masked}});
                }
                if (masked) continue;
                // Cavity-backed broadband spiral receiver pattern (AGM-88E / YJ-91; Adamy EW 102 / Balanis):
                // +3.0 dBi circularly polarized boresight peak, -3.0 dB circular-to-linear polarization mismatch
                // loss vs linearly polarized radars (0 dBi net boresight), ~75 deg HPBW 30*log10(cos(theta)) roll-off,
                // and -20 dB aft airframe bulkhead blockage behind the nose radome.
                const V armNose{s.rotationBodyToEcef[0], s.rotationBodyToEcef[3], s.rotationBodyToEcef[6]};
                const double cosOffBore = dot(rel, armNose) / std::max(range, 1.0);
                constexpr double kSpiralPeakDbi = 3.0;
                constexpr double kCircToLinPolLossDb = 3.0;
                constexpr double kRearBlockageDbi = -20.0;
                const double armRxGainDbi =
                    (cosOffBore > 0.08715574) // < 85 deg off nose boresight
                        ? std::max(kRearBlockageDbi, kSpiralPeakDbi - kCircToLinPolLossDb + 30.0 * std::log10(cosOffBore))
                        : kRearBlockageDbi;
                const double txGainDbi = em.gainTowardsDbi(s.positionEcef);
                const double lossDb = 20.0 * std::log10(kFourPiOverC * std::max(range, 1.0) * em.frequencyHz) + excessDb;
                const double rxDbm = 10.0 * std::log10(std::max(watts, 1e-12) * 1000.0) + txGainDbi + armRxGainDbi - lossDb;
                if (rxDbm < spec.armSensitivityDbm) continue;
                const double signal = std::max(1e-3, std::pow(10.0, std::clamp((rxDbm - spec.armSensitivityDbm) / 20.0, 0.0, 4.0)));
                in.visible.push_back({em.entity, emPos, velocity(*em.state), false, signal, spec.acquireM});
            }
        } else if (semiLaser) {
            // Genuine semi-active laser seeker (GBU-12 Paveway II):
            // Strictly observes live OpticalSensor laser designator spots (self-lasing OR buddy-lasing
            // from any wingman/UAV/FAC with matching STANAG 3733 PRF code), enforcing real TGP gimbal
            // field-of-regard masking, terrain LOS, 3-D Lambertian bistatic facet projection, Gaussian
            // beam-divergence spot spillover, and 2-way Beer-Lambert + cloud/precip extinction!
            constexpr double kLgbApertureM = 0.06;
            constexpr double kLgbRxAreaM2 = 0.25 * 3.14159265358979323846 * kLgbApertureM * kLgbApertureM;
            constexpr double kTargetDiffuseReflectance = 0.15;
            constexpr double kSeekerOpticalEta = 0.50;
            constexpr double kLgbNepW = 2.0e-9;
            constexpr double kLgbMinSnr = 6.0;
            for (const ms::LaserSpot& spot : activeLaserSpots) {
                if (spot.prfCode != spec.laserPrfCode) continue;
                // Physical silicon-quadrant photodiode with narrowband 1.064 um Nd:YAG interference filter
                // (STANAG 3733): completely blind to eye-safe 1.54 um Er:glass rangefinders (e.g. 101KS-V).
                if (!std::isfinite(spot.wavelengthUm) || std::abs(spot.wavelengthUm - 1.064) > 0.05) continue;
                if (!(spot.attenuatedPowerW > 1e-3)) continue;
                const V spotPos = point(spot.spotEcef);
                const V spotVel = point(spot.spotVelEcef);
                const V spotRel = delta(spotPos, physicalPosition);
                const double bombRange = length(spotRel);
                if (bombRange < seeker.minimumRangeM || bombRange > spec.acquireM) continue;
                if (!opticalClear(physicalPosition, spotPos, ground_.get())) continue;

                // 3-D Lambertian bistatic reflection (STANAG 3733 / Nicodemus radiometry):
                // uBomb points from spot toward bomb seeker; uDes points from spot toward laser designator.
                const V uBomb{-spotRel.x / bombRange, -spotRel.y / bombRange, -spotRel.z / bombRange};
                const V desRel = delta(point(spot.originEcef), spotPos);
                const double desDist = length(desRel);
                const V uDes = (desDist > 1.0) ? V{desRel.x / desDist, desRel.y / desDist, desRel.z / desDist} : uBomb;
                V spotN = point(spot.spotNormalEcef);
                const double nLen = length(spotN);
                if (nLen > 0.5) {
                    spotN = {spotN.x / nLen, spotN.y / nLen, spotN.z / nLen};
                } else {
                    spotN = uDes;
                }
                const double cosInc = std::max(0.0, dot(spotN, uDes));
                const double cosRefl = std::max(0.0, dot(spotN, uBomb));
                if (!(cosInc > 1e-4) || !(cosRefl > 1e-4)) continue; // Shadowed back-side facet: zero reflected energy!

                // Gaussian beam divergence spot spillover: at oblique incidence cosInc, the spot ellipse
                // elongates along the target surface by 1/cosInc, reducing intercepted target power fraction.
                const double divRad = std::max(spot.beamDivergenceMrad, 0.05) * 1.0e-3;
                const double desRangeM = (spot.rangeM > 1.0) ? spot.rangeM : std::max(desDist, 1.0);
                const double spotHalfW = std::max(0.5 * divRad * desRangeM, 0.05);
                const double rTarget = std::max(spot.targetRadiusM, 0.5);
                const double spillArg = 2.0 * (rTarget * rTarget * std::max(cosInc, 0.05)) / (spotHalfW * spotHalfW);
                const double spillFrac = 1.0 - std::exp(-std::min(spillArg, 40.0));

                const double tau2 = ms::optical::atmosphericTransmittance(
                    bombRange, s.altitudeMslM, spot.spotAltMslM,
                    spot.wavelengthUm, spot.wavelengthUm + 0.02, environment_);
                const double losUnit[3] = {spotRel.x / bombRange, spotRel.y / bombRange, spotRel.z / bombRange};
                const double upUnit[3] = {in.up.x, in.up.y, in.up.z};
                const double sunGlare = ms::optical::solarGlareNoiseFactor(
                    losUnit, upUnit, s.altitudeMslM, spot.wavelengthUm, spot.wavelengthUm + 0.02, environment_, simTime_);
                const double turbPenalty = (environment_.turbulence > 0.0 || environment_.windSpeedMs > 0.5)
                    ? ms::optical::opticalTurbulenceAlongPath(
                          bombRange, s.altitudeMslM, spot.spotAltMslM, spot.wavelengthUm, environment_).snrPenaltyFactor
                    : 1.0;
                const double prW = (spot.attenuatedPowerW * spillFrac * kTargetDiffuseReflectance *
                                    cosRefl * kLgbRxAreaM2 * kSeekerOpticalEta * tau2) /
                                   (3.14159265358979323846 * bombRange * bombRange);
                const double snr = prW / (kLgbNepW * sunGlare * turbPenalty);
                if (snr < kLgbMinSnr) continue;
                const std::uint32_t obsId = spot.target ? spot.target : spot.entity;
                in.visible.push_back({obsId ? obsId : 1u, spotPos, spotVel, false, snr, spec.acquireM});
            }
        } else if (insGps) {
            // Pure INS/GPS munition (GBU-31 JDAM): no terminal RF/optical seeker observations.
        } else if (buildThermalScene) {
        for (const auto& candidate : entries_) if (candidate && candidate->info.role==ms::Role::Aircraft &&
                candidate->info.id!=e->info.launcher && candidate->info.id!=e->info.id) {
            const auto& target=pool_->states()[candidate->slot];
            if (target.crashed || target.diverged) continue;
            if (!illuminatedCandidate(point(target.positionEcef))) continue;
            const V r=delta(point(target.positionEcef),physicalPosition);
            const double range=length(r);
            if (range<seeker.minimumRangeM || (!finiteSensor&&!heat&&range>spec.acquireM)) continue;
            const V tv=velocity(target);
            double acquire=spec.acquireM,signal=seeker.aircraftSignal,rcs=seeker.radarRcsReferenceM2;
            if (heat) {
                const V targetForward{target.rotationBodyToEcef[0],target.rotationBodyToEcef[3],target.rotationBodyToEcef[6]};
                const double aspect=finiteSensor?ms::components::EngineeringSeekerV3::sourceAspectCosineV3(r,targetForward):dot(r,tv)/(range*std::max(length(tv),seeker.aspectSpeedFloorMs));
                if (thermalReceiver) {
                    // Physical FPA receiver applies exact per-band weather transmittance and 5778 K solar disc/glare in thermalScene.
                    acquire=e->seekerProvider->infraredRange(spec.acquireM,aspect,maxAfterburner(target)>seeker.afterburnerThreshold);
                    if(finiteSensor&&spec.acquireM>0)signal*=std::pow(acquire/spec.acquireM,2);
                } else {
                    const double weatherTau=ms::optical::weatherOpticalTransmittance(range,s.altitudeMslM,target.altitudeMslM,environment_);
                    const double losUnit[3]={r.x/range,r.y/range,r.z/range};
                    const double upUnit[3]={in.up.x,in.up.y,in.up.z};
                    const double sunGlare=ms::optical::solarGlareNoiseFactor(losUnit,upUnit,s.altitudeMslM,3.0,5.0,environment_,simTime_);
                    const double optEff=weatherTau/sunGlare;
                    acquire=e->seekerProvider->infraredRange(spec.acquireM,aspect,maxAfterburner(target)>seeker.afterburnerThreshold)*std::sqrt(optEff);
                    if(finiteSensor&&spec.acquireM>0)signal*=std::pow(acquire/spec.acquireM,2);
                    else signal*=optEff;
                }
            } else {
                ms::RcsQuery query;
                if(finiteSensor)query.frequencyHz=semi&&illuminator?illuminator->spec().frequencyHz:seeker.engineering.frequencyHz;
                const auto cross=radarCrossSection(e->info.id,candidate->info.id,query);
                if(cross&&cross->modelled){
                    rcs=cross->sigmaM2;
                    if(!finiteSensor)acquire=e->seekerProvider->radarRange(acquire,cross->sigmaM2,true);
                }
                if (!radioReceiver && e->seekerProvider->notched(dot(r,in.up)/range,dot(tv,r)/range)) continue;
            }
            if (!finiteSensor&&range>acquire) continue;
            // Terrain masking and the curved radio horizon also apply to the seeker's own sensor.
            ms::RadioPathOptions path;
            if (semi && illuminator) path.frequencyHz=illuminator->spec().frequencyHz;
            if(finiteSensor) {
                std::optional<ms::components::SeekerSceneV3> scene;
                if(thermalReceiver){if(!opticalClear(physicalPosition,point(target.positionEcef),ground_.get()))continue;
                    scene=ms::components::SeekerSceneV3{};scene->rangeM=range;}
                else scene=sceneFor(point(target.positionEcef),rcs,candidate->info.id,target.altitudeAglM);
                if(!scene)continue;
                sensorScenes.push_back(*scene);
            } else {
                const auto propagation=radioPath(e->info.id,candidate->info.id,path);
                if(propagation&&propagation->terrainMasked)continue;
            }
            in.visible.push_back({candidate->info.id,point(target.positionEcef),tv,false,signal,acquire});
        }
        for (const auto* dispenser : activeDispensers) for (const auto& decoy : dispenser->decoys()) {
            if (heat != (decoy.kind==ms::countermeasure::Kind::Flare)) continue;
            const V p{decoy.position.x,decoy.position.y,decoy.position.z}, v{decoy.velocity.x,decoy.velocity.y,decoy.velocity.z};
            if (!illuminatedCandidate(p)) continue;
            const V r=delta(p,physicalPosition); const double range=length(r);
            if (range<seeker.minimumRangeM || (!finiteSensor&&range>spec.acquireM) || (!heat&&!radioReceiver && e->seekerProvider->notched(dot(r,in.up)/range,dot(v,r)/range))) continue;
            ms::rf::PathOptions path; path.ground=ground_.get(); path.skipLossIfMasked=true;
            if (semi && illuminator) path.frequencyHz=illuminator->spec().frequencyHz;
            const double age=std::max(0.0,simTime_-decoy.launchTimeS);
            const double chaffFreq = (semi && illuminator) ? illuminator->spec().frequencyHz : seeker.engineering.frequencyHz;
            const double chaffRcs = !heat ? ms::countermeasure::chaffRcsM2(decoy, age, chaffFreq) : 0.0;
            std::optional<ms::components::SeekerSceneV3> scene;
            if(finiteSensor){
                if(thermalReceiver){if(!opticalClear(physicalPosition,p,ground_.get()))continue;scene=ms::components::SeekerSceneV3{};scene->rangeM=range;}
                else scene=sceneFor(p,std::max(chaffRcs,1e-4));
                if(!scene)continue;
            }
            else if(ms::rf::computePath({s.latitudeRad,s.longitudeRad,s.altitudeMslM},terminal(p),path).terrainMasked)continue;
            const double flareOptEff = (heat && !thermalReceiver)
                ? ([&]() {
                    const double wTau = ms::optical::weatherOpticalTransmittance(range, s.altitudeMslM, terminal(p).heightM, environment_);
                    const double losUnit[3] = {r.x / range, r.y / range, r.z / range};
                    const double upUnit[3] = {in.up.x, in.up.y, in.up.z};
                    const double sGlare = ms::optical::solarGlareNoiseFactor(losUnit, upUnit, s.altitudeMslM, 3.0, 5.0, environment_, simTime_);
                    return wTau / sGlare;
                  }())
                : 1.0;
            const double signal = (!heat && radioReceiver)
                ? (chaffRcs > 1e-4 ? 1.0 : 0.0)
                : e->seekerProvider->decoySignal(age,heat) * flareOptEff;
            if(signal>0){in.visible.push_back({decoy.id,p,v,true,signal});if(scene)sensorScenes.push_back(*scene);}
        }
        }
        const auto old=e->origin;
        ms::weapon::Output output;
        if(auto* sensor=dynamic_cast<ms::components::SeekerExecutionV2*>(e->seekerProvider.get())) {
            ms::components::SeekerFrameV2 frame;
            frame.timeS=simTime_;frame.ageS=in.ageS;frame.dtS=in.dtS;
            frame.position=in.position;frame.velocity=in.velocity;frame.up=in.up;frame.boresight=*in.boresight;
            frame.receiverSeed=Rng::forVehicle(options_.seed,0x53454E53ull,e->info.id).next();
            frame.bodyAxes=std::array<V,3>{{{s.rotationBodyToEcef[0],s.rotationBodyToEcef[3],s.rotationBodyToEcef[6]},
                {s.rotationBodyToEcef[1],s.rotationBodyToEcef[4],s.rotationBodyToEcef[7]},
                {s.rotationBodyToEcef[2],s.rotationBodyToEcef[5],s.rotationBodyToEcef[8]}}};
            frame.supported=in.supported;frame.illuminated=in.illuminated;
            frame.configuredIlluminator=illuminator&&launcher?launcher->info.id:0;
            if(spec.launcherUpdates&&deliveredInput) {
                const auto& f=*deliveredInput;
                frame.launcherEstimate=ms::components::LauncherEstimateV2{
                    {f.stateEcef[0],f.stateEcef[2],f.stateEcef[4]},
                    {f.stateEcef[1],f.stateEcef[3],f.stateEcef[5]},f.timeS};
            }
            std::vector<std::uint32_t> attributions;
            for(std::size_t index=0;index<in.visible.size();++index) {
                const auto& observation=in.visible[index];
                ms::components::SeekerSampleV2 sample;
                const auto relative=delta(observation.position,physicalPosition);const auto range=length(relative);
                sample.direction=ms::components::measured::unit(relative);sample.signal=observation.signal;
                if(spec.seeker=="active_radar") {
                    sample.rangeM=range;
                    sample.rangeRateMs=dot(delta(observation.velocity,physicalVelocity),sample.direction);
                }
                std::optional<ms::components::ImageExtentV2> cachedExtent;
                const Entry* targetEntry=(spec.seeker=="imaging_infrared"||thermalReceiver)?entry(observation.id):nullptr;
                if(targetEntry&&targetEntry->slot<thermalSnapshots.size()&&thermalSnapshots[targetEntry->slot].hasCg) {
                    cachedExtent=projectedSeekerExtentWithCgV1(*targetEntry,s,thermalSnapshots[targetEntry->slot].cg);
                    if(spec.seeker=="imaging_infrared")sample.imageExtent=cachedExtent;
                }
                if(semi) {
                    sample.illuminator=frame.configuredIlluminator;
                    // Both actual path queries have passed above; no unrelated
                    // source or unilluminated candidate enters this snapshot.
                    sample.transmitterPathClear=true;sample.receiverPathClear=true;
                }
                if(finiteSensor&&index<sensorScenes.size())sample.scene=sensorScenes[index];
                if(thermalReceiver) {
                    if(targetEntry) {
                        if(cachedExtent&&targetEntry->slot<thermalSnapshots.size()&&thermalSnapshots[targetEntry->slot].hasCg) {
                            const auto& snap=thermalSnapshots[targetEntry->slot];
                            if(snap.hasThermal)if(const auto geometry=seekerGeometryV1(*targetEntry)) {
                                appendThermalAircraftFromSnapshot(thermalScene,*thermalScenePolicy,s,
                                    pool_->states()[targetEntry->slot],snap.thermal,snap.hasCg,snap.cg,*geometry,*cachedExtent,environment_,index);
                                if(dualThermal)appendThermalAircraftFromSnapshot(secondThermalScene,*receiver->secondBandScene,s,
                                    pool_->states()[targetEntry->slot],snap.thermal,snap.hasCg,snap.cg,*geometry,*cachedExtent,environment_,index);
                            }
                        }
                    } else for(const auto* dispenser:activeDispensers)for(const auto& decoy:dispenser->decoys())if(decoy.id==observation.id) {
                        const double age=std::max(0.,simTime_-decoy.launchTimeS);
                        const auto rate=directionRate(relative,delta(observation.velocity,physicalVelocity));
                        appendThermalFlare(thermalScene,*thermalScenePolicy,decoy,sample.direction,rate,range,age,s.altitudeMslM,environment_,index);
                        if(dualThermal)appendThermalFlare(secondThermalScene,*receiver->secondBandScene,decoy,sample.direction,rate,range,age,s.altitudeMslM,environment_,index);
                    }
                }
                if(radioReceiver&&sample.scene) {
                    const auto& physical=*sample.scene;ms::components::RadioEchoSceneV1 echo;echo.direction=sample.direction;
                    echo.receiverRangeM=range;echo.transmitterRangeM=physical.transmitterRangeM;
                    echo.delayRangeM=semi?.5*(physical.transmitterRangeM+range):range;
                    const double wavelength=299792458./radioScene.frequencyHz;
                    echo.dopplerHz=dot(delta(physicalVelocity,observation.velocity),sample.direction)/wavelength;
                    if(semi&&launcher) {
                        const auto& tx=pool_->states()[launcher->slot];
                        const auto txRay=ms::components::measured::unit(delta(observation.position,point(tx.positionEcef)));
                        echo.dopplerHz+=dot(delta(velocity(tx),observation.velocity),txRay)/wavelength;
                    } else echo.dopplerHz*=2;
                    echo.rcsM2=physical.rcsM2*(observation.decoy?observation.signal:1);
                    echo.receiverExcessLossDb=physical.receiverExcessLossDb;echo.transmitterExcessLossDb=physical.transmitterExcessLossDb;
                    echo.transmitterPowerW=physical.transmitterPowerW;echo.transmitterGainLinear=physical.transmitterGainLinear;
                    radioScene.echoes.push_back(echo);radioScene.refereeAttributionIndices.push_back(index);
                }
                frame.samples.push_back(sample);attributions.push_back(observation.id);
            }
            // Inject live RF electronic warfare (noise jamming + passive HOJ + coherent DRFM
            // repeater ghosts) into physical RF missile seekers, and live optical DIRCM laser
            // beams into thermal/IR missile seekers.
            if(radioReceiver&&radioJammersDue&&!activeJammers.empty()) {
                const double seekerBwHz=std::max(1.0,receiver->radio.bandwidthHz);
                const double wavelength=299792458./std::max(radioScene.frequencyHz,1.0);
                const auto findOrAddAttribution=[&](std::uint32_t entityId)->std::size_t {
                    for(std::size_t k=0;k<attributions.size();++k)if(attributions[k]==entityId)return k;
                    attributions.push_back(entityId);
                    return attributions.size()-1u;
                };
                std::vector<ms::ea::DrfmGhost> ghosts;
                for(const ms::Emission& em:activeJammers) {
                    if(em.mode!=ms::EmitterMode::Jammer||!em.state||em.state->crashed||em.state->diverged||
                       em.entity==e->info.id||!(em.powerW>0.))continue;
                    const double overlap=ms::ea::spectralOverlap(em.frequencyHz,em.bandwidthHz,radioScene.frequencyHz,seekerBwHz);
                    if(!(overlap>0.))continue;
                    const V jamPos=point(em.state->positionEcef);
                    const V rel=delta(jamPos,physicalPosition);
                    const double range=length(rel);
                    if(!(range>1.))continue;
                    const V dir=ms::components::measured::scale(rel,1./range);
                    bool jamMasked=false;double jamExcessDb=0.0;
                    cachedEntityPath(em.entity,{em.state->latitudeRad,em.state->longitudeRad,em.state->altitudeMslM},
                        em.state->altitudeAglM,radioScene.frequencyHz,jamMasked,jamExcessDb);
                    if(jamMasked)continue;
                    constexpr double kFourPiOverC=4.0*3.14159265358979323846/299792458.0;
                    const double freeSpaceDb=20.0*std::log10(kFourPiOverC*range*radioScene.frequencyHz);
                    const double totalPathDb=freeSpaceDb+jamExcessDb;
                    const double txGainDbi=em.gainTowardsDbi(s.positionEcef);
                    if(em.deceptionMode==ms::EaDeceptionModeV1::Noise) {
                        const double incidentJ0=ms::ea::receivedJammerDensityWHz(
                            em.powerW,txGainDbi,0.0,totalPathDb,em.bandwidthHz,overlap);
                        if(incidentJ0>0.&&std::isfinite(incidentJ0)&&radioScene.jammers.size()<64u) {
                            ms::components::RadioJammerSceneV1 js;
                            js.direction=dir;
                            js.rangeM=range;
                            js.incidentDensityWHz=std::min(incidentJ0,1e6);
                            js.bandwidthHz=em.bandwidthHz;
                            js.noiseJamming=true;
                            radioScene.jammers.push_back(js);
                            radioScene.refereeJammerAttributionIndices.push_back(findOrAddAttribution(em.entity));
                        }
                    } else if(radioScene.echoes.size()<128u) {
                        // Coherent DRFM deception repeater (RGPO / VGPO / multiple false targets)
                        if(semi&&!illuminatedCandidate(jamPos))continue;
                        const auto physical=sceneFor(jamPos,1.0,em.entity,em.state->altitudeAglM);
                        if(!physical)continue;
                        const double victimPowerW=semi?physical->transmitterPowerW:receiver->radio.transmitAveragePowerW;
                        const double victimGainLin=semi?physical->transmitterGainLinear
                            :std::pow(10.,receiver->radio.aperture.peakGainDbi/10.);
                        const double excessLin=std::pow(10.,jamExcessDb/10.);
                        ghosts.clear();
                        ms::ea::evaluateDrfmGhosts(em,range,victimPowerW,victimGainLin,excessLin,txGainDbi,overlap,ghosts);
                        if(ghosts.empty())continue;
                        const V jamVel=velocity(*em.state);
                        double baseDopplerHz=dot(delta(physicalVelocity,jamVel),dir)/wavelength;
                        if(semi&&launcher) {
                            const auto& tx=pool_->states()[launcher->slot];
                            const auto txRay=ms::components::measured::unit(delta(jamPos,point(tx.positionEcef)));
                            baseDopplerHz+=dot(delta(velocity(tx),jamVel),txRay)/wavelength;
                        } else baseDopplerHz*=2.;
                        for(const auto& g:ghosts) {
                            if(radioScene.echoes.size()>=128u)break;
                            ms::components::RadioEchoSceneV1 echo;
                            echo.direction=dir;
                            echo.receiverRangeM=range;
                            echo.transmitterRangeM=physical->transmitterRangeM;
                            echo.delayRangeM=(semi?.5*(physical->transmitterRangeM+range):range)+g.rangeOffsetM;
                            echo.dopplerHz=std::clamp(baseDopplerHz-(semi?1.:2.)*g.rangeRateOffsetMs/wavelength,-9.9e7,9.9e7);
                            echo.rcsM2=std::min(g.equivalentRcsM2,1e11);
                            echo.receiverExcessLossDb=physical->receiverExcessLossDb;
                            echo.transmitterExcessLossDb=physical->transmitterExcessLossDb;
                            echo.transmitterPowerW=physical->transmitterPowerW;
                            echo.transmitterGainLinear=physical->transmitterGainLinear;
                            echo.fluctuation=0u;
                            const std::uint32_t ghostId=ms::ea::drfmGhostId(em.entity,em.payload,g.slot);
                            radioScene.echoes.push_back(echo);
                            radioScene.refereeAttributionIndices.push_back(findOrAddAttribution(ghostId));
                        }
                    }
                }
            }
            if(thermalReceiver&&captureGroundScene&&!activeDircmBeams.empty()) {
                for(const ms::DircmBeam& beam:activeDircmBeams) {
                    if(beam.entity==e->info.id)continue;
                    std::optional<std::size_t> attr;
                    for(std::size_t k=0;k<attributions.size();++k)if(attributions[k]==beam.entity){attr=k;break;}
                    if(!attr){attributions.push_back(beam.entity);attr=attributions.size()-1u;}
                    appendThermalDircmBeam(thermalScene,*thermalScenePolicy,beam,s,physicalPosition,physicalVelocity,environment_,ground_.get(),attr);
                    if(dualThermal)appendThermalDircmBeam(secondThermalScene,*receiver->secondBandScene,beam,s,physicalPosition,physicalVelocity,environment_,ground_.get(),attr);
                }
            }
            if(buildThermalScene||(radioReceiver&&radioJammersDue))e->seekerAttributionsV3[simTime_]=std::move(attributions);
            ms::components::SeekerResultV2 result;
            const auto navigation=weaponNavigationPoseV1(*e);
            if(thermalReceiver) {
                thermalScene.navigation=navigation;
                if(reticle) {
                    if(auto* detector=dynamic_cast<ms::components::ThermalReticleSeekerExecutionV1*>(e->seekerProvider.get()))
                        result=detector->sampleThermalReticleV1(frame,thermalScene);
                } else if(dualThermal) {
                    secondThermalScene.navigation=navigation;
                    if(auto* detector=dynamic_cast<ms::components::ThermalDualBandSeekerExecutionV1*>(e->seekerProvider.get()))
                        result=detector->sampleThermalDualBandV1(frame,{{thermalScene,secondThermalScene}});
                } else if(auto* detector=dynamic_cast<ms::components::ThermalSeekerExecutionV1*>(e->seekerProvider.get())) {
                    result=detector->sampleThermalV1(frame,thermalScene);
                }
            } else if(radioReceiver) {
                radioScene.navigation=navigation;
                captureGroundScene=radioExposureDue;
                // Same bounded physical ground-patch quadrature as the native
                // radar: explicit backscatter, actual terrain height and own
                // motion. Patches have no target/referee identity.
                const double h=std::max(1.,s.altitudeAglM),earth=length(physicalPosition)-h;
                const double maximum=std::min(receiver->scene.groundRangeM,std::sqrt(std::max(0.,(earth+h)*(earth+h)-earth*earth)));
                const auto up=ms::components::measured::unit(in.up);
                auto east=ms::components::measured::unit(ms::components::measured::cross(V{0,0,1},up));
                if(length(east)<.5)east=(*frame.bodyAxes)[1];
                const auto north=ms::components::measured::cross(up,east);
                // Clutter paths are consumed only at an actual detector exposure.
                // Keep the scene epoch/navigation and SARH illumination clock
                // every control step; servo and delivery timing are unchanged.
                if (clutterPlans[wi]) {
                    std::size_t totalPatches = 0;
                    for (const auto& vp : clutterPlans[wi]->azPatches) totalPatches += vp.size();
                    radioScene.groundPatches.reserve(radioScene.groundPatches.size() + totalPatches);
                    for (const auto& vp : clutterPlans[wi]->azPatches)
                        radioScene.groundPatches.insert(radioScene.groundPatches.end(), vp.begin(), vp.end());
                } else if (captureGroundScene && receiver->scene.groundRangeBands > 0u && maximum > h) {
                    const unsigned totalBands = receiver->scene.groundRangeBands;
                    const unsigned azSamples = receiver->scene.groundAzimuthSamples;
                    const double dr = (maximum - h) / totalBands;
                    const double wavelength = 299792458. / radioScene.frequencyHz;
                    const double rfFreqHz = semi && illuminator ? illuminator->spec().frequencyHz : seeker.engineering.frequencyHz;
                    const double baseResM = ground_ ? ground_->resolutionM() : std::numeric_limits<double>::infinity();
                    const bool hasTerrainProfile = ground_ && std::isfinite(baseResM);
                    const double profStepM = hasTerrainProfile ? std::max(30.0, std::min(baseResM, 1000.0)) : 1000.0;
                    const ms::rf::Terminal rxOrigin{s.latitudeRad, s.longitudeRad, s.altitudeMslM};

                    // Precompute per-band spherical geometry once (identical across azimuths)
                    struct BandGeom {
                        double range, down, horizontal, grazing, area;
                    };
                    std::vector<BandGeom> bandGeom(totalBands);
                    for (unsigned band = 0; band < totalBands; ++band) {
                        const double range = h + (band + .5) * dr;
                        const double down = std::clamp(((earth + h) * (earth + h) + range * range - earth * earth) / (2 * (earth + h) * range), 0., 1.);
                        const double horizontal = std::sqrt(1.0 - down * down);
                        const double grazing = std::clamp(((earth + h) * (earth + h) - range * range - earth * earth) / (2 * earth * range), 0., 1.);
                        const double area = 2 * 3.14159265358979323846 * range * dr / azSamples;
                        bandGeom[band] = {range, down, horizontal, grazing, area};
                    }

                    // Cache smooth sea-level P.528 excess loss per range band across flat-ocean azimuths
                    // (exact analytic WGS-84 horizon clearance is still checked per azimuth).
                    struct FlatBandCache {
                        bool computed = false;
                        bool valid = false;
                        double dGroundM = 0.0;
                        double excessDb = 0.0;
                    };
                    std::vector<FlatBandCache> flatBandCache(totalBands);

                    // Single-sweep azimuth ray profiling: sample ground_->profile() ONCE per azimuth out to
                    // the farthest band (8 calls instead of 512 — 64x fewer terrain sweeps with full mountain accuracy!).
                    radioScene.groundPatches.reserve(radioScene.groundPatches.size() + static_cast<std::size_t>(totalBands) * azSamples);
                    constexpr double kEarthBulge = 1.0 / (2.0 * (6371e3 * 4.0 / 3.0));
                    double rayHeights[2001];
                    for (unsigned az = 0; az < azSamples; ++az) {
                        const double phi = 2 * 3.14159265358979323846 * (az + .5) / azSamples;
                        const double cosPhi = std::cos(phi), sinPhi = std::sin(phi);
                        const auto horizDir = ms::components::measured::add(
                            ms::components::measured::scale(north, cosPhi),
                            ms::components::measured::scale(east, sinPhi));

                        // Compute farthest band ground point along this azimuth and sweep terrain ONCE.
                        const auto& farG = bandGeom[totalBands - 1u];
                        const auto farRay = ms::components::measured::add(
                            ms::components::measured::scale(up, -farG.down),
                            ms::components::measured::scale(horizDir, farG.horizontal));
                        const auto farPlace = terminal(ms::components::measured::add(
                            physicalPosition, ms::components::measured::scale(farRay, farG.range)));
                        const double dFar = geo::distanceM(s.latitudeRad, s.longitudeRad, farPlace.latitudeRad, farPlace.longitudeRad);

                        int nRay = 3;
                        double raySpacing = 1.0;
                        bool rayFlat = true;
                        int firstNonFlat = 0;
                        double rayFlatH = 0.0;
                        if (hasTerrainProfile && dFar > 0.0) {
                            nRay = std::clamp(static_cast<int>(std::ceil(dFar / profStepM)) + 1, 3, 2001);
                            raySpacing = dFar / static_cast<double>(nRay - 1);
                            firstNonFlat = nRay;
                            std::fill_n(rayHeights, nRay, 0.0);
                            ground_->profile(s.latitudeRad, s.longitudeRad, farPlace.latitudeRad, farPlace.longitudeRad,
                                             nRay, raySpacing, rayHeights);
                            rayFlatH = std::isfinite(rayHeights[0]) ? std::max(0.0, rayHeights[0]) : 0.0;
                            for (int ri = 0; ri < nRay; ++ri) {
                                const double hv = std::isfinite(rayHeights[ri]) ? std::max(0.0, rayHeights[ri]) : 0.0;
                                rayHeights[ri] = hv;
                                if (hv != rayFlatH) {
                                    if (rayFlat) firstNonFlat = ri;
                                    rayFlat = false;
                                }
                            }
                        } else if (ground_ && dFar > 0.0) {
                            const double hv = ground_->pointHeightAboveEllipsoidM(s.latitudeRad, s.longitudeRad);
                            rayFlatH = std::isfinite(hv) ? std::max(0.0, hv) : 0.0;
                            rayFlat = true;
                            firstNonFlat = nRay;
                        }

                        // Incremental O(1) prefix running maximum obstruction slope along this azimuth ray:
                        // proves exact Path.cpp terrain masking in O(1) without scanning [1..kBand-2] per band.
                        int prefixScanned = 0;
                        int maxObstIdx = -1;
                        double maxObstSlope = -std::numeric_limits<double>::infinity();

                        for (unsigned band = 0; band < totalBands; ++band) {
                            const auto& bg = bandGeom[band];
                            const auto ray = ms::components::measured::add(
                                ms::components::measured::scale(up, -bg.down),
                                ms::components::measured::scale(horizDir, bg.horizontal));
                            auto at = ms::components::measured::add(physicalPosition, ms::components::measured::scale(ray, bg.range));
                            const auto place = terminal(at);
                            const double dBand = geo::distanceM(s.latitudeRad, s.longitudeRad, place.latitudeRad, place.longitudeRad);

                            double terrain = rayFlatH;
                            int kBand = 3;
                            bool bandPrefixFlat = rayFlat;
                            if (!rayFlat && hasTerrainProfile && dFar > 0.0) {
                                const double fIdx = std::clamp(dBand / dFar, 0.0, 1.0) * static_cast<double>(nRay - 1);
                                const int i0 = std::clamp(static_cast<int>(std::floor(fIdx)), 0, nRay - 2);
                                const double frac = fIdx - static_cast<double>(i0);
                                terrain = rayHeights[i0] * (1.0 - frac) + rayHeights[i0 + 1] * frac;
                                kBand = std::clamp(static_cast<int>(std::lround(fIdx)) + 1, 3, nRay);
                                // Even if the far end of a 50 km coastal ray touches hills, all nearer sea bands
                                // strictly before `firstNonFlat` have an identically flat profile [0..kBand-1].
                                if (i0 + 1 < firstNonFlat && kBand <= firstNonFlat) {
                                    bandPrefixFlat = true;
                                    terrain = rayFlatH;
                                } else if (ground_) {
                                    const double exactH = ground_->pointHeightAboveEllipsoidM(place.latitudeRad, place.longitudeRad);
                                    if (std::isfinite(exactH)) terrain = std::max(0.0, exactH);
                                }
                            }
                            if (!std::isfinite(terrain)) continue;
                            if (!bandPrefixFlat && dBand > 0.0) {
                                // Advance running max obstruction index over newly crossed interior samples [1..kBand-2].
                                const int limitIdx = std::min(kBand - 2, nRay - 2);
                                for (int ri = std::max(1, prefixScanned + 1); ri <= limitIdx; ++ri) {
                                    const double di = raySpacing * static_cast<double>(ri);
                                    const double slope = (rayHeights[ri] - s.altitudeMslM) / di - di * kEarthBulge;
                                    if (slope > maxObstSlope) {
                                        maxObstSlope = slope;
                                        maxObstIdx = ri;
                                    }
                                }
                                if (limitIdx > prefixScanned) prefixScanned = limitIdx;
                                if (maxObstIdx >= 1 && maxObstIdx <= limitIdx) {
                                    const double diMax = raySpacing * static_cast<double>(maxObstIdx);
                                    if (diMax < dBand) {
                                        const double clrMax = s.altitudeMslM + ((terrain - s.altitudeMslM) / dBand) * diMax -
                                                              diMax * (dBand - diMax) * kEarthBulge - rayHeights[maxObstIdx];
                                        if (clrMax < -5.0) continue; // Conservative O(1) deep terrain-mask pre-screen
                                    }
                                }
                            }
                            double xyz[3];
                            ms::rf::geodeticToEcef(place.latitudeRad, place.longitudeRad, terrain, xyz);
                            at = point(xyz);
                            const double sigma = (terrain <= 0 ? (receiver->scene.groundSigma0Sea * seaClutterScale) : receiver->scene.groundSigma0Land) *
                                                 std::pow(bg.grazing, receiver->scene.groundGrazingExponent) * bg.area;

                            std::optional<ms::components::SeekerSceneV3> physical;
                            if (!semi && bandPrefixFlat && rayFlatH == 0.0) {
                                // Flat sea-level ray: exact O(1) analytic 4/3-earth horizon clearance check +
                                // reuse band P.528 smooth-earth excess loss across flat-ocean azimuths.
                                const double rise = (0.0 - s.altitudeMslM) / std::max(dBand, 1e-9);
                                const double bulge = kEarthBulge;
                                const int nBand = std::clamp(static_cast<int>(std::ceil(dBand / profStepM)) + 1, 3, 2001);
                                const double spBand = dBand / static_cast<double>(nBand - 1);
                                auto rayAt = [&](int idx) noexcept {
                                    const double di = spBand * idx;
                                    return s.altitudeMslM + rise * di - di * (dBand - di) * bulge;
                                };
                                double clr = std::min(rayAt(1), rayAt(nBand - 2));
                                if (spBand > 0.0) {
                                    const double xStar = 0.5 * (dBand - rise / bulge);
                                    const int lo = std::clamp(static_cast<int>(std::floor(xStar / spBand)), 1, nBand - 2);
                                    for (int idx = std::max(1, lo - 1); idx <= std::min(nBand - 2, lo + 2); ++idx)
                                        clr = std::min(clr, rayAt(idx));
                                }
                                if (clr < 0.0) continue;
                                auto& fc = flatBandCache[band];
                                double excessDb = 0.0;
                                if (fc.computed && std::abs(dBand - fc.dGroundM) <= 100.0) {
                                    if (!fc.valid) continue;
                                    excessDb = fc.excessDb;
                                } else {
                                    ms::rf::PathOptions path;
                                    path.frequencyHz = rfFreqHz;
                                    path.skipLossIfMasked = true;
                                    applyEnvironmentRain(path);
                                    const auto pr = ms::rf::computePathFromProfile(
                                        rxOrigin, {place.latitudeRad, place.longitudeRad, 0.0},
                                        path, nullptr, nBand, spBand, 0.0);
                                    const bool ok = !pr.terrainMasked && std::isfinite(pr.totalDb) && std::isfinite(pr.freeSpaceDb);
                                    if (!fc.computed) {
                                        fc.computed = true;
                                        fc.valid = ok;
                                        fc.dGroundM = dBand;
                                        fc.excessDb = ok ? std::max(0.0, pr.totalDb - pr.freeSpaceDb) : 0.0;
                                    }
                                    if (!ok) continue;
                                    excessDb = std::max(0.0, pr.totalDb - pr.freeSpaceDb);
                                }
                                ms::components::SeekerSceneV3 sc;
                                sc.rangeM = length(delta(at, physicalPosition));
                                sc.rcsM2 = sigma;
                                sc.receiverExcessLossDb = excessDb;
                                physical = sc;
                            } else {
                                // Non-flat terrain (mountains/hills) or bistatic SARH: consume pre-sampled
                                // azimuth terrain profile slice in place with zero copy and zero redundant TerrainTiles lookups!
                                ms::rf::PathOptions path;
                                path.ground = ground_.get();
                                path.frequencyHz = rfFreqHz;
                                path.skipLossIfMasked = true;
                                applyEnvironmentRain(path);
                                ms::rf::PathResult pr;
                                if (bandPrefixFlat) {
                                    const int nBand = std::clamp(static_cast<int>(std::ceil(dBand / profStepM)) + 1, 3, 2001);
                                    const double spBand = dBand / static_cast<double>(nBand - 1);
                                    pr = ms::rf::computePathFromProfile(
                                        rxOrigin, {place.latitudeRad, place.longitudeRad, terrain},
                                        path, nullptr, nBand, spBand, rayFlatH);
                                } else if (hasTerrainProfile && dFar > 0.0 && kBand >= 3 && kBand <= nRay) {
                                    const double spSlice = dBand / static_cast<double>(kBand - 1);
                                    const double savedEnd = rayHeights[kBand - 1];
                                    rayHeights[kBand - 1] = terrain;
                                    pr = ms::rf::computePathFromProfile(
                                        rxOrigin, {place.latitudeRad, place.longitudeRad, terrain},
                                        path, rayHeights, kBand, spSlice, 0.0);
                                    rayHeights[kBand - 1] = savedEnd;
                                } else {
                                    pr = ms::rf::computePath(
                                        rxOrigin, {place.latitudeRad, place.longitudeRad, terrain}, path);
                                }
                                if (pr.terrainMasked || !std::isfinite(pr.totalDb) || !std::isfinite(pr.freeSpaceDb)) continue;
                                ms::components::SeekerSceneV3 sc;
                                sc.rangeM = length(delta(at, physicalPosition));
                                sc.rcsM2 = sigma;
                                sc.receiverExcessLossDb = std::max(0.0, pr.totalDb - pr.freeSpaceDb);
                                if (semi && illuminator && launcher) {
                                    const auto& tx = pool_->states()[launcher->slot];
                                    const auto txDelta = delta(at, point(tx.positionEcef));
                                    const double raw[3] = {txDelta.x, txDelta.y, txDelta.z};
                                    double body[3];
                                    ms::geom::toBody(tx, raw, body);
                                    const auto transmitter = ms::rf::computePath(
                                        {tx.latitudeRad, tx.longitudeRad, tx.altitudeMslM},
                                        {place.latitudeRad, place.longitudeRad, terrain}, path);
                                    if (transmitter.terrainMasked || !std::isfinite(transmitter.totalDb) || !std::isfinite(transmitter.freeSpaceDb)) continue;
                                    sc.transmitterRangeM = length(txDelta);
                                    sc.transmitterPowerW = illuminator->spec().averagePowerW;
                                    const double tAz = illuminator->beamAzimuthRad(), tEl = illuminator->beamElevationRad();
                                    const V beam{std::cos(tEl) * std::cos(tAz), std::cos(tEl) * std::sin(tAz), -std::sin(tEl)};
                                    const V direction = ms::components::measured::unit(V{body[0], body[1], body[2]});
                                    if (illuminator->spec().aperture.electronic) {
                                        const double spacing = 2 * 3.14159265358979323846 / illuminator->spec().azimuthFaces;
                                        const double centre = std::round(std::atan2(beam.y, beam.x) / spacing) * spacing;
                                        const double c = std::cos(centre), sn = std::sin(centre);
                                        const double local[3] = {c * direction.x + sn * direction.y, -sn * direction.x + c * direction.y, direction.z};
                                        sc.transmitterGainLinear = illuminator->pattern().gain(local, -sn * beam.x + c * beam.y, beam.z);
                                    } else {
                                        const auto y = ms::components::measured::unit(V{-beam.y, beam.x, 0});
                                        const auto z = ms::components::measured::cross(beam, y);
                                        const double face[3] = {dot(direction, beam), dot(direction, y), dot(direction, z)};
                                        sc.transmitterGainLinear = illuminator->pattern().gain(face);
                                    }
                                    sc.transmitterExcessLossDb = std::max(0.0, transmitter.totalDb - transmitter.freeSpaceDb);
                                    sc.transmitterFrequencyHz = illuminator->spec().frequencyHz;
                                }
                                physical = sc;
                            }
                            if (!physical) continue;
                            ms::components::RadioEchoSceneV1 echo;
                            echo.direction = ms::components::measured::unit(delta(at, physicalPosition));
                            echo.receiverRangeM = physical->rangeM;
                            echo.transmitterRangeM = physical->transmitterRangeM;
                            echo.delayRangeM = semi ? .5 * (echo.receiverRangeM + echo.transmitterRangeM) : echo.receiverRangeM;
                            echo.dopplerHz = dot(physicalVelocity, echo.direction) / wavelength;
                            if (semi && launcher) {
                                const auto& tx = pool_->states()[launcher->slot];
                                echo.dopplerHz += dot(velocity(tx), ms::components::measured::unit(delta(at, point(tx.positionEcef)))) / wavelength;
                            } else echo.dopplerHz *= 2;
                            echo.rcsM2 = sigma;
                            echo.transmitterPowerW = physical->transmitterPowerW;
                            echo.transmitterGainLinear = physical->transmitterGainLinear;
                            echo.receiverExcessLossDb = physical->receiverExcessLossDb;
                            echo.transmitterExcessLossDb = physical->transmitterExcessLossDb;
                            radioScene.groundPatches.push_back(echo);
                        }
                    }
                }
                if(auto* detector=dynamic_cast<ms::components::RadioSeekerExecutionV1*>(e->seekerProvider.get())) {
                    result=detector->sampleRadioV1(frame,radioScene);
                }
            } else if(!physicalDeclared)result=sensor->sample(frame);
            e->seekerResultV2=result;
            if(auto* controller=dynamic_cast<ms::components::MeasuredGuidanceV2*>(e->guidance.get())) {
                const auto ownNavigation=weaponLinksV1_.find(e->info.id);
                const bool strapdownSelected=ownNavigation!=weaponLinksV1_.end()&&ownNavigation->second.strapdownNavigation;
                const auto guidanceFrame=ms::components::measuredGuidanceOwnFrameV2(
                    frame,navigation,thermalReceiver||radioReceiver,strapdownSelected);
                output=controller->updateMeasured(guidanceFrame,result);
            }
            // Truth attribution is outside the sensor and guidance contracts.
            const double attributionEpoch=result.measurementTimeS.value_or(simTime_);
            auto scene=e->seekerAttributionsV3.find(attributionEpoch);
            if(scene==e->seekerAttributionsV3.end()&&reticle) {
                const double span=std::max(options_.dt*options_.frameSkip,seeker.engineering.samplePeriodS)+1e-9;
                const auto candidate=e->seekerAttributionsV3.lower_bound(attributionEpoch);
                if(candidate!=e->seekerAttributionsV3.end()&&candidate->first-attributionEpoch<=span)scene=candidate;
            }
            output.holding=result.attributionIndex&&scene!=e->seekerAttributionsV3.end()&&*result.attributionIndex<scene->second.size()
                ?scene->second[*result.attributionIndex]:result.tracking?0:old.holding;
            const double retention=std::max(3.,seeker.engineering.processingDelayS+seeker.engineering.memoryS+2*seeker.engineering.samplePeriodS);
            while(!e->seekerAttributionsV3.empty()&&(e->seekerAttributionsV3.begin()->first<simTime_-retention||e->seekerAttributionsV3.size()>2048))
                e->seekerAttributionsV3.erase(e->seekerAttributionsV3.begin());
        } else output=e->guidance->update(in);
        e->guidanceDecisionTimeS=simTime_;
        e->origin.phase=output.phase; e->origin.holding=output.holding;
        e->origin.tracking=output.tracking; e->origin.supported=output.supported;
        e->origin.timeToGoS=output.timeToGoS; e->origin.timeToActiveS=output.timeToActiveS;
        e->origin.burning=e->plantProviders.propulsion ? e->plantProviders.propulsion->burning(totalWeaponThrust(s)) : totalWeaponThrust(s)>.1;
        e->guidanceDemand[0]=output.acceleration.x; e->guidanceDemand[1]=output.acceleration.y; e->guidanceDemand[2]=output.acceleration.z;
        if (!e->seekerActivated && output.active && !heat && spec.seeker!="semi_active_radar" &&
                (old.phase==ms::WeaponPhase::Midcourse || old.phase==ms::WeaponPhase::Unguided)) {
            e->seekerActivated = true;
            eventsOut.push_back({"activation", 0});
        }
        if (old.tracking && !output.tracking) eventsOut.push_back({"track_loss", old.holding});
        if (!old.tracking && output.tracking) eventsOut.push_back({"acquisition", output.holding});
        if (output.holding!=old.holding && output.holding>=ms::kDecoyIds && output.holding<kDesignations)
            eventsOut.push_back({"decoy_capture", output.holding});
    };
    if (useParallel) {
        pool_->forEach(liveWeapons.size(), processWeapon);
    } else {
        for (std::size_t wi = 0; wi < liveWeapons.size(); ++wi) processWeapon(wi);
    }
    // Commit path-cache misses and engagement events serially in deterministic weapon-slot order
    // so cache state, combat serials and event order are bit-identical regardless of worker count.
    for (std::size_t wi = 0; wi < liveWeapons.size(); ++wi) {
        for (const auto& miss : pendingPathMisses[wi]) pathExcess_.put(miss.first, miss.second);
        for (const auto& ev : pendingEvents[wi]) recordEngagement(ev.kind, *liveWeapons[wi], ev.target);
    }
    } // end if (!liveWeapons.empty())
    if (activeDispensers.empty()) return;
    // Observe t0 first, then advance each decoy in its own local environment.
    // The owned trajectories retain t0 and the final partial live interval even
    // after expiry or removal of the dispensing aircraft.
    const double direction=environment_.windDirectionDeg*ms::geom::kPi/180;
    const double baseNorth=-environment_.windSpeedMs*std::cos(direction);
    const double baseEast=-environment_.windSpeedMs*std::sin(direction);
    const double gustAmp=std::isfinite(environment_.windGustMs)&&environment_.windGustMs>0.0?environment_.windGustMs:0.0;
    const double turbSeverity=std::isfinite(environment_.turbulence)?std::clamp(environment_.turbulence,0.0,1.0):0.0;
    const bool hasGustOrTurb=(gustAmp>0.0||turbSeverity>0.0);
    for (auto* dispenser : activeDispensers) {
        std::uint32_t cachedOwner = 0u;
        bool hasCachedOwner = false;
        const effects::WindShearProfile* cachedWs = nullptr;
        auto trajectories=dispenser->advance(dt,[&](const auto& d) {
            const auto geo=terminal({d.position.x,d.position.y,d.position.z});
            const double sl=std::sin(geo.latitudeRad),cl=std::cos(geo.latitudeRad);
            const double so=std::sin(geo.longitudeRad),co=std::cos(geo.longitudeRad);
            const double rho=ms::countermeasure::isaAirDensityKgM3(
                geo.heightM,environment_.temperatureSeaLevelK,environment_.pressureSeaLevelPa);
            if (!hasCachedOwner || d.owner != cachedOwner) {
                cachedOwner = d.owner;
                hasCachedOwner = true;
                cachedWs = findWindShearProfile(d.owner);
            }
            double north=baseNorth, east=baseEast, down=0.0;
            if (cachedWs) {
                sampleLocalWindNed(cachedWs, geo.latitudeRad, geo.longitudeRad, geo.heightM, north, east);
            }
            if (hasGustOrTurb) {
                // Deterministic spatially-coherent gust + MIL-F-8785C turbulence eddy field
                // keyed to simulation time, decoy identity, and local spatial phase (exact 0-ULP
                // no-op when windGustMs == 0 and turbulence == 0).
                const double idPhase=static_cast<double>(d.id%97u)*0.61803398875;
                const double spatialPhase=(d.position.x*0.0023+d.position.y*0.0031+d.position.z*0.0019);
                const double tPhase=simTime_+idPhase;
                if (gustAmp>0.0) {
                    const double gustWave=0.5*(1.0+std::sin(0.85*tPhase+0.35*spatialPhase))*
                                          std::cos(0.42*tPhase-0.25*spatialPhase);
                    const double gN=-gustAmp*gustWave*std::cos(direction);
                    const double gE=-gustAmp*gustWave*std::sin(direction);
                    north+=gN; east+=gE;
                }
                if (turbSeverity>0.0) {
                    // MIL-F-8785C severe turbulence ~7.0 m/s RMS -> multi-harmonic 3-D eddy velocity.
                    const double rms=7.0*turbSeverity;
                    north+=rms*(0.60*std::sin(1.73*tPhase+spatialPhase)+0.40*std::cos(3.11*tPhase-0.7*spatialPhase));
                    east+=rms*(0.60*std::cos(1.91*tPhase-0.8*spatialPhase)+0.40*std::sin(2.87*tPhase+0.9*spatialPhase));
                    down+=0.55*rms*(0.65*std::sin(2.29*tPhase+0.5*spatialPhase)+0.35*std::cos(3.67*tPhase-1.1*spatialPhase));
                }
            }
            return ms::countermeasure::Motion{{-cl*co,-cl*so,-sl},
                {-north*sl*co-east*so-down*cl*co,-north*sl*so+east*co-down*cl*so,north*cl-down*sl},rho};
        });
        decoyTrajectories_.insert(decoyTrajectories_.end(),trajectories.begin(),trajectories.end());
        // Extinguish any flare or chaff dipole cloud that has impacted terrain or ocean surface
        // so low-altitude decoys never plunge underground and burn below surface datum.
        dispenser->extinguishIf([&](const ms::countermeasure::Decoy& d) {
            const auto geo = terminal({d.position.x, d.position.y, d.position.z});
            double groundM = ground_ ? ground_->pointHeightAboveEllipsoidM(geo.latitudeRad, geo.longitudeRad) : 0.0;
            if (!std::isfinite(groundM)) groundM = 0.0;
            return geo.heightM <= groundM;
        });
    }
    retiredDispensers_.erase(std::remove_if(retiredDispensers_.begin(),retiredDispensers_.end(),
        [](const auto& d){return d->decoys().empty();}),retiredDispensers_.end());
}

sim::VehicleState World::engagementStateAt(const Entry& e,double offsetS) const {
    const auto& path=e.engagementPath;
    const auto& states=e.engagementStates;
    if (!std::isfinite(offsetS) || offsetS<0 || states.size()!=path.size() || !ms::weapon::validMotionPath(path))
        return pool_->states()[e.slot];
    for (std::size_t k=0;k<path.size();++k)
        if (offsetS==path[k].offsetS) return states[k];
    for (std::size_t k=1;k<path.size();++k) if (offsetS<=path[k].offsetS) {
        const double f=std::clamp((offsetS-path[k-1].offsetS)/(path[k].offsetS-path[k-1].offsetS),0.0,1.0);
        auto state=states[k];
        const auto pos=ms::weapon::motionAt(path,offsetS);
        state.positionEcef[0]=pos.x; state.positionEcef[1]=pos.y; state.positionEcef[2]=pos.z;
        core::attitude::slerp(states[k-1].attitudeEcefToBody,states[k].attitudeEcefToBody,f,state.attitudeEcefToBody);
        core::attitude::bodyToEcefFromQuaternion(state.attitudeEcefToBody,state.rotationBodyToEcef);
        const auto a=velocity(states[k-1]),b=velocity(states[k]);
        const double v[3]={a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),a.z+f*(b.z-a.z)};
        ms::geom::toBody(state,v,state.velocityBodyMs);
        for (std::size_t axis=0;axis<3;++axis)
            state.angularRateBodyRadS[axis]=states[k-1].angularRateBodyRadS[axis]+
                f*(states[k].angularRateBodyRadS[axis]-states[k-1].angularRateBodyRadS[axis]);
        const auto geo=terminal(pos);
        state.latitudeRad=geo.latitudeRad; state.longitudeRad=geo.longitudeRad; state.altitudeMslM=geo.heightM;
        const double sl=std::sin(geo.latitudeRad),cl=std::cos(geo.latitudeRad);
        const double so=std::sin(geo.longitudeRad),co=std::cos(geo.longitudeRad);
        state.velocityNedMs[0]=-sl*co*v[0]-sl*so*v[1]+cl*v[2];
        state.velocityNedMs[1]=-so*v[0]+co*v[1];
        state.velocityNedMs[2]=-cl*co*v[0]-cl*so*v[1]-sl*v[2];
        state.simTime=states[k-1].simTime+f*(states[k].simTime-states[k-1].simTime);
        return state;
    }
    return states.back();
}

std::optional<ms::damage::V3> World::engagementCgAt(const Entry& e,double offsetS) const {
    const auto& path=e.engagementPath;
    const auto& cg=e.engagementCg;
    if (!std::isfinite(offsetS) || offsetS<0 ||
        path.size()!=cg.size() || path.size()!=e.engagementStates.size() ||
        !ms::weapon::validMotionPath(path)) return std::nullopt;
    for (std::size_t k=0;k<path.size();++k) if (offsetS==path[k].offsetS) {
        if (k && !e.engagementStates.front().crashed &&
            (e.engagementStates[k].crashed || e.engagementStates[k].diverged)) return std::nullopt;
        return cg[k];
    }
    for (std::size_t k=1;k<path.size();++k) if (offsetS<=path[k].offsetS) {
        if (!e.engagementStates.front().crashed &&
            (e.engagementStates[k].crashed || e.engagementStates[k].diverged)) return std::nullopt;
        if (!cg[k-1] || !cg[k]) return std::nullopt;
        const double f=std::clamp((offsetS-path[k-1].offsetS)/(path[k].offsetS-path[k-1].offsetS),0.0,1.0);
        const auto a=*cg[k-1],b=*cg[k];
        const ms::damage::V3 value{std::fma(f,b.x-a.x,a.x),std::fma(f,b.y-a.y,a.y),std::fma(f,b.z-a.z,a.z)};
        if (!std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z)) return std::nullopt;
        return value;
    }
    // The native stopped-body convention is a constant final pose/CG, never
    // a prediction of continuing flight after the captured history ends.
    if (offsetS<=path.back().offsetS ||
        (e.engagementStates.front().crashed && e.engagementStates.back().crashed)) return cg.back();
    return std::nullopt;
}

std::optional<ms::weapon::MaterialPointSample> World::weaponPointAt(const Entry& e,double offsetS,
    const std::optional<ms::damage::V3>& pointFromOrigin) const {
    const auto state=engagementStateAt(e,offsetS);
    if (!pointFromOrigin) {
        ms::weapon::MaterialPointSample out;
        out.valid=true; out.position={state.positionEcef[0],state.positionEcef[1],state.positionEcef[2]};
        double v[3]; ms::geom::velocityEcef(state,v); out.velocity={v[0],v[1],v[2]};
        const auto* r=state.rotationBodyToEcef; out.axis={r[0],r[3],r[6]};
        const auto* w=state.angularRateBodyRadS;
        out.angularVelocity={r[0]*w[0]+r[1]*w[1]+r[2]*w[2],r[3]*w[0]+r[4]*w[1]+r[5]*w[2],r[6]*w[0]+r[7]*w[1]+r[8]*w[2]};
        return out;
    }
    const auto cg=engagementCgAt(e,offsetS);
    if (!cg) return std::nullopt;
    auto out=ms::weapon::materialPoint(state,*cg,*pointFromOrigin);
    if (!out.valid) return std::nullopt;
    return out;
}

bool World::groundWeaponContact(Entry& e,const sim::TerrainContactSnapshotV1& observed,double age,double offset) {
    if(!e.terrainContactEnabled || !e.fuzeAdapter || !e.warheadAdapter || e.origin.jettisoned)return false;
    const auto& spec=e.fuzeAdapter->spec();
    const double dt=options_.dt*options_.frameSkip;
    ms::weapon::ContactFuzeResult contact;
    contact.valid=true;contact.contact=true;contact.triggered=ms::weapon::armed(age,spec) && age<spec.lifeS;
    contact.offsetS=offset;contact.fraction=offset/dt;
    // The signal is the observed native terrain strike, not a predicted hit.
    if(!e.fuzeAdapter->commitContact(contact))return false;
    const auto* cg=observed.cgFromOriginBodyM;
    if(!std::all_of(cg,cg+3,[](double x){return std::isfinite(x);}) ||
       (e.fixedBurstRequired && !e.burstFromOriginBodyM))return false;
    auto point=ms::weapon::materialPoint(observed.state,{cg[0],cg[1],cg[2]},
        e.burstFromOriginBodyM.value_or(ms::damage::V3{cg[0],cg[1],cg[2]}));
    if(!point.valid)return false;
    e.fuzeAdapter->cancelDelay();
    if(spec.fuzeModelVersion==1 && spec.fuzeDelayS>0) {
        const double due=age+spec.fuzeDelayS;
        if(!std::isfinite(due) || due>=spec.lifeS)return false;
        e.groundBurstAgeS=due;
    } else {e.arrestedBurst=point;detonateArrestedWeapon(e,contact.fraction);}
    return true;
}

void World::detonateArrestedWeapon(Entry& e,double fraction) {
    if(!e.arrestedBurst || e.weaponEnded)return;
    const auto point=*e.arrestedBurst;
    Detonation det;det.store=e.origin.store;det.weapon=e.info.id;det.stepFraction=fraction;
    for(int k=0;k<3;++k) {
        det.positionEcef[k]=(&point.position.x)[k];
        det.velocityEcef[k]=(&point.velocity.x)[k];
        det.axisEcef[k]=(&point.axis.x)[k];
    }
    const auto damage=detonateAt(det,nullptr,dynamic_cast<ms::damage::WarheadSceneExecutionV2*>(e.warheadAdapter.get())!=nullptr);
    recordEngagement("detonation",e,0,"ground_contact");
    auto& event=combatEvents_.back();
    std::copy_n(det.positionEcef,3,event.positionEcef);
    std::copy_n(det.velocityEcef,3,event.velocityEcef);
    std::set<std::uint32_t> victims;
    for(const auto& hit:damage)if(hit.kind!=static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && hit.slot<entries_.size()) {
        const auto* victim=entries_[hit.slot].get();
        if(victim && victims.insert(victim->info.id).second)recordEngagement("damage",e,victim->info.id,"warhead",victim->crewLost);
    }
    auto ended=pool_->states()[e.slot];
    std::copy_n(det.positionEcef,3,ended.positionEcef);
    ms::geom::toBody(ended,det.velocityEcef,ended.velocityBodyMs);
    const auto location=terminal({point.position.x,point.position.y,point.position.z});
    ended.latitudeRad=location.latitudeRad;ended.longitudeRad=location.longitudeRad;ended.altitudeMslM=location.heightM;
    const double sl=std::sin(location.latitudeRad),cl=std::cos(location.latitudeRad);
    const double so=std::sin(location.longitudeRad),co=std::cos(location.longitudeRad);
    const auto* v=det.velocityEcef;
    ended.velocityNedMs[0]=-sl*co*v[0]-sl*so*v[1]+cl*v[2];
    ended.velocityNedMs[1]=-so*v[0]+co*v[1];ended.velocityNedMs[2]=-cl*co*v[0]-cl*so*v[1]-sl*v[2];
    endWeapon(e,ms::WeaponEnd::Detonated,ended);
}

void World::finishEngagements() {
    // All offsets use observed native integration ordinals. A terminal pose
    // may have been corrected by the FDM and cannot define a moving segment.
    const auto capturedCutoff=[&](const Entry& body) {
        const auto& path=body.engagementPath;
        const auto& states=body.engagementStates;
        if (path.empty() || states.size()!=path.size()) return std::pair<double,bool>{0,true};
        double end=std::min(options_.dt*options_.frameSkip,path.back().offsetS);
        const bool terminal=states.back().crashed || states.back().diverged;
        if (terminal) end=path.size()>1 ? path[path.size()-2].offsetS : 0;
        if (states.back().crashed) {
            if (const auto* source=dynamic_cast<const sim::TerrainStrikeSourceV1*>(&pool_->vehicle(body.slot))) {
                sim::VehicleState incoming;
                if (source->terrainStrikeStateV1(incoming) && std::isfinite(incoming.simTime)) {
                    // The incoming state was captured at an actual native
                    // boundary. Resolve that raw epoch, never subtract clocks
                    // or round it forward into an unobserved integration.
                    double nativeEnd=0;
                    bool known=incoming.simTime<=states.front().simTime;
                    for (std::size_t k=0;!known && k<states.size();++k)
                        if (states[k].simTime==incoming.simTime) {nativeEnd=path[k].offsetS;known=true;}
                    end=known ? std::min(end,nativeEnd) : 0;
                }
            }
        }
        return std::pair<double,bool>{end,terminal};
    };
    const auto capturedPrefix=[](std::vector<ms::weapon::MotionSample> path,double end) {
        while (!path.empty() && path.back().offsetS>end) path.pop_back();
        return path;
    };
    std::vector<std::uint32_t> ended;
    std::vector<std::uint32_t> weapons;
    for (const auto& e : entries_) if (e && (e->guidance || e->fuzeAdapter || e->contactNoseFromOriginBodyM) && !e->weaponEnded) weapons.push_back(e->info.id);
    for (const auto id : weapons) if (Entry* e=entry(id)) {
        if(e->arrestedBurst) {
            const double dt=options_.dt*options_.frameSkip;
            const double before=e->fuzeAgeBoundaryS;e->fuzeAgeBoundaryS+=dt;
            if(e->groundBurstAgeS && *e->groundBurstAgeS>=before && *e->groundBurstAgeS<=e->fuzeAgeBoundaryS)
                detonateArrestedWeapon(*e,(*e->groundBurstAgeS-before)/dt);
            else if(!e->groundBurstAgeS || *e->groundBurstAgeS<before || e->fuzeAgeBoundaryS>=e->fuzeAdapter->spec().lifeS)
                endWeapon(*e,ms::WeaponEnd::Expired,pool_->states()[e->slot]);
            if(e->weaponEnded)ended.push_back(e->info.id);
            continue;
        }
        auto spec=e->fuzeAdapter ? e->fuzeAdapter->spec() : e->guidance ? e->guidance->spec() : ms::weapon::Spec{};
        if (!e->guidance && !e->fuzeAdapter) { spec.armingS=0; spec.lifeS=std::numeric_limits<double>::max(); }
        bool geometricSceneV0=false;
        if(spec.fuzeModelVersion==0&&e->payloadProfile) {
            if(const auto* d=e->payloadProfile->find("fuze")) {
                const auto policy=d->bindings.find("target_detection_v1");
                geometricSceneV0=policy!=d->bindings.end()&&policy->second=="native.time_armed_geometric_scene.v1";
            }
        }
        const double age=simTime_-e->info.launchTimeS;
        const auto s=pool_->states()[e->slot];
        e->origin.burning=totalWeaponThrust(s)>.1;
        const double dt=options_.dt*options_.frameSkip;
        const double ageBefore=e->fuzeAgeBoundaryS;
        e->fuzeAgeBoundaryS=ageBefore+dt;
        sim::TerrainContactSnapshotV1 groundContact;
        std::optional<double> groundOffset;
        if(e->terrainContactEnabled && e->fuzeAdapter && !e->fuzeAdapter->contactState().consumed()) {
            if(const auto* source=dynamic_cast<const sim::TerrainContactSourceV1*>(&pool_->vehicle(e->slot))) {
                if(source->terrainContactSnapshotV1(groundContact) && !e->engagementStates.empty()) {
                    // Integer native outer/substep ordinals survive accumulated
                    // floating-clock rounding at the final capture boundary.
                    groundOffset=sim::terrainContactOffsetV1(groundContact,e->engagementStates.front().stepCount,
                        static_cast<unsigned>(options_.frameSkip),options_.dt);
                }
            }
        }
        const auto pendingGround=[&] {
          if(e->groundBurstAgeS && *e->groundBurstAgeS<=e->fuzeAgeBoundaryS) {
            const double offset=*e->groundBurstAgeS-ageBefore;
            auto point=offset>=0 ? weaponPointAt(*e,offset,e->burstFromOriginBodyM) : std::nullopt;
            if(!point && s.crashed) {
                double cg[3];
                if(pool_->vehicle(e->slot).cgFromOriginBodyM(cg))point=ms::weapon::materialPoint(s,
                    {cg[0],cg[1],cg[2]},e->burstFromOriginBodyM.value_or(ms::damage::V3{cg[0],cg[1],cg[2]}));
            }
            if(point && point->valid){e->arrestedBurst=*point;detonateArrestedWeapon(*e,std::clamp(offset/dt,0.0,1.0));}
            else endWeapon(*e,ms::WeaponEnd::Expired,s);
            ended.push_back(e->info.id);return true;
          }
          return e->groundBurstAgeS.has_value();
        };
        if(pendingGround())continue;
        const auto ownCutoff=capturedCutoff(*e);
        const double liveEnd=ownCutoff.first;
        bool burst=false;
        double fraction=1;
        std::uint32_t burstTarget=e->origin.holding;
        bool contactInitiation=false;
        std::optional<ContactTransfer> mechanical;
        auto sensorPath=capturedPrefix(e->engagementPath,liveEnd);
        if (spec.fuzeModelVersion==1) {
            if (!e->fuzeFromOriginBodyM) sensorPath.clear();
            else for (auto& sample : sensorPath) {
                const auto sensor=weaponPointAt(*e,sample.offsetS,e->fuzeFromOriginBodyM);
                if (!sensor) {sensorPath.clear();break;}
                sample.position={sensor->position.x,sensor->position.y,sensor->position.z};
            }
        }
        std::optional<std::pair<double,std::uint32_t>> firstProximity;
        const auto evaluateFuze=[&](const std::vector<ms::weapon::MotionSample>& targetPath,double end,bool exclusive,
                                    std::uint32_t targetId,ms::weapon::FuzeTurnStateV1* history=nullptr) {
            const auto evaluate=[&] {
                return e->fuzeAdapter
                    ? e->fuzeAdapter->evaluateProximity(sensorPath,targetPath,
                        spec.fuzeModelVersion==1 ? ageBefore : std::max(0.0,age-dt),dt,end,exclusive,targetId)
                    : spec.fuzeModelVersion==1
                    ? e->fuzeTurn.evaluate(sensorPath,targetPath,ageBefore,dt,spec,end,exclusive,targetId)
                    : ms::weapon::sweptPathFuze(sensorPath,targetPath,std::max(0.0,age-dt),dt,spec,end,exclusive);
            };
            ms::weapon::FuzeResult fuze;
            if(history) {
                // Reuse the selected component without changing its interface or
                // mixing distinct objects' boundary-CPA histories.
                auto& active=e->fuzeAdapter ? e->fuzeAdapter->turnState() : e->fuzeTurn;
                std::swap(active,*history);
                struct Restore {
                    ms::weapon::FuzeTurnStateV1& active;
                    ms::weapon::FuzeTurnStateV1& history;
                    ~Restore(){std::swap(active,history);}
                } restore{active,*history};
                fuze=evaluate();
            } else fuze=evaluate();
            if (fuze.valid && std::isfinite(fuze.missM)) {
                e->origin.missM=std::isfinite(e->origin.missM)?std::min(e->origin.missM,fuze.missM):fuze.missM;
                if (spec.fuzeModelVersion==1||geometricSceneV0) {
                    if (fuze.triggered) {
                        const auto candidate=std::make_pair(fuze.fraction,targetId);
                        if(!firstProximity||candidate<*firstProximity)firstProximity=candidate;
                    }
                } else {burst=fuze.triggered;fraction=fuze.fraction;}
            }
        };
        if((spec.fuzeModelVersion==1||geometricSceneV0)&&!e->origin.jettisoned) {
            if(geometricSceneV0)e->proximityTurnsV1.clear();
            std::set<std::pair<std::uint32_t,std::uint64_t>> present;
            // This explicitly selected ideal geometric sensor is time-armed.
            // Its physical scene is independent of main-seeker detections and
            // referee attribution; no scene data enter guidance here. V0
            // opt-in profiles retain their existing constrained-minimum law;
            // V1 retains its authored sensor station and per-target turn state.
            for(const auto& candidate:entries_)if(candidate&&candidate->info.id!=e->info.id&&
                (candidate->info.role==ms::Role::Aircraft||candidate->info.role==ms::Role::Debris)&&
                ms::weapon::validMotionPath(candidate->engagementPath)&&
                candidate->engagementStates.size()==candidate->engagementPath.size()) {
                const auto key=std::make_pair(candidate->info.id,candidate->info.generation);present.insert(key);
                const auto targetCutoff=capturedCutoff(*candidate);
                evaluateFuze(capturedPrefix(candidate->engagementPath,targetCutoff.first),std::min(liveEnd,targetCutoff.first),
                    ownCutoff.second||(targetCutoff.second&&targetCutoff.first<=liveEnd),candidate->info.id,
                    spec.fuzeModelVersion==1?&e->proximityTurnsV1[key]:nullptr);
            }
            // Existing finite decoy bodies remain physical candidates in this
            // ideal sphere. It claims no RF/optical fuze discrimination law.
            for(const auto& trajectory:decoyTrajectories_)if(trajectory.valid) {
                const auto decoyId=trajectory.before.state.id;
                const auto key=std::make_pair(decoyId,std::uint64_t{0});
                const double end=std::min(liveEnd,trajectory.liveDurationS);
                std::vector<ms::weapon::MotionSample> path;
                for(const auto& native:e->engagementPath) {
                    const double offset=std::min(native.offsetS,end);
                    if(!path.empty()&&offset<=path.back().offsetS)continue;
                    ms::countermeasure::Sample sample;
                    if(!ms::countermeasure::sampleAt(trajectory,offset,sample)){path.clear();break;}
                    const auto p=sample.state.position;path.push_back({offset,{p.x,p.y,p.z}});
                }
                if(!ms::weapon::validMotionPath(path))continue;
                present.insert(key);
                evaluateFuze(path,end,ownCutoff.second||(trajectory.expires&&trajectory.liveDurationS<=liveEnd),decoyId,
                    spec.fuzeModelVersion==1?&e->proximityTurnsV1[key]:nullptr);
            }
            for(auto it=e->proximityTurnsV1.begin();it!=e->proximityTurnsV1.end();)
                if(!present.count(it->first))it=e->proximityTurnsV1.erase(it);else ++it;
        } else if (spec.fuzeModelVersion==0&&!geometricSceneV0&&e->origin.tracking) {
            e->proximityTurnsV1.clear();
            const Entry* held=entry(e->origin.holding);
            if (held) {
                const auto targetCutoff=capturedCutoff(*held);
                const double end=std::min(liveEnd,targetCutoff.first);
                evaluateFuze(capturedPrefix(held->engagementPath,targetCutoff.first),end,
                    ownCutoff.second || (targetCutoff.second && targetCutoff.first<=liveEnd),e->origin.holding);
            } else for (const auto& trajectory : decoyTrajectories_)
                if (trajectory.valid && trajectory.before.state.id==e->origin.holding) {
                    const double end=std::min(liveEnd,trajectory.liveDurationS);
                    std::vector<ms::weapon::MotionSample> path;
                    for (const auto& native : e->engagementPath) {
                        const double offset=std::min(native.offsetS,end);
                        if (!path.empty() && offset<=path.back().offsetS) continue;
                        ms::countermeasure::Sample sample;
                        if (!ms::countermeasure::sampleAt(trajectory,offset,sample)) {path.clear();break;}
                        const auto p=sample.state.position;
                        path.push_back({offset,{p.x,p.y,p.z}});
                    }
                    evaluateFuze(path,end,s.crashed || s.diverged || (trajectory.expires && trajectory.liveDurationS<=liveEnd),e->origin.holding);
                }
        } else {
            e->proximityTurnsV1.clear();
            if(e->fuzeAdapter)e->fuzeAdapter->resetTurnHistory();else e->fuzeTurn.reset();
        }
        if(firstProximity) {
            if(spec.fuzeModelVersion==1) {
                const double triggerAge=ageBefore+firstProximity->first*dt;
                if(e->fuzeAdapter)e->fuzeAdapter->scheduleDelay(triggerAge,firstProximity->second);
                else e->fuzeDelay.schedule(triggerAge,firstProximity->second,spec);
            } else {
                // The V0 law has no newly invented delay/latch. Only ownership
                // of its physical candidates and stable earliest choice differ.
                burst=true;fraction=firstProximity->first;burstTarget=firstProximity->second;
            }
        }
        if (spec.fuzeModelVersion==1) {
            const auto due=e->fuzeAdapter ? e->fuzeAdapter->dueDelay(ageBefore,dt,liveEnd,s.crashed || s.diverged)
                : e->fuzeDelay.due(ageBefore,dt,spec,liveEnd,s.crashed || s.diverged);
            if (due.valid && due.due) {burst=true;fraction=due.fraction;burstTarget=due.targetId;}
        }
        const auto& contactState=e->fuzeAdapter ? e->fuzeAdapter->contactState() : e->contactFuze;
        const auto cancelDelay=[&] {
            if (e->fuzeAdapter) e->fuzeAdapter->cancelDelay(); else e->fuzeDelay.cancel();
        };
        if (!contactState.consumed() && e->contactNoseFromOriginBodyM &&
            captureEngagementMotion_ && ms::weapon::validMotionPath(e->engagementPath) &&
            e->engagementPath.size()>=2 && e->engagementStates.size()==e->engagementPath.size() &&
            e->engagementCg.size()==e->engagementPath.size()) {
            double contactEnd=groundOffset ? std::min(liveEnd,*groundOffset) : liveEnd;
            bool exclusive=ownCutoff.second;
            ms::weapon::ContactFuzeResult firstContact;
            std::uint32_t physicalVictim=0;
            // Physical geometry is independent of seeker holding/tracking.
            // Include the launcher: initial overlap is handled by the pure core.
            double ownMaxDisp=0.0,ownMaxNoseDist=0.0;
            bool ownBoundOk=true;
            const auto ownP0=e->engagementPath.front().position;
            for(const auto& sample:e->engagementPath) {
                const double d=length(delta(sample.position,ownP0));
                if(!std::isfinite(d)){ownBoundOk=false;break;}
                ownMaxDisp=std::max(ownMaxDisp,d);
            }
            for(const auto& cgOpt:e->engagementCg) {
                if(!cgOpt){ownBoundOk=false;break;}
                const auto dv=*e->contactNoseFromOriginBodyM-*cgOpt;
                const double d=std::sqrt(dv.x*dv.x+dv.y*dv.y+dv.z*dv.z);
                if(!std::isfinite(d)){ownBoundOk=false;break;}
                ownMaxNoseDist=std::max(ownMaxNoseDist,d);
            }
            std::unordered_map<const ms::damage::Airframe*,double> frameRadii;
            const auto airframeMaxRadius=[&](const ms::damage::Airframe& af)->double {
                if(const auto it=frameRadii.find(&af);it!=frameRadii.end())return it->second;
                double maxR2=0.0;
                const auto accCorner=[&](ms::damage::V3 pt) noexcept {
                    const double r2=pt.x*pt.x+pt.y*pt.y+pt.z*pt.z;
                    if(r2>maxR2)maxR2=r2;
                };
                for(const auto& p:af.panels) {
                    if(p.surface)for(const auto& corner:p.corners)accCorner(corner);
                    else accCorner({std::abs(p.centre.x)+std::abs(p.half.x),std::abs(p.centre.y)+std::abs(p.half.y),std::abs(p.centre.z)+std::abs(p.half.z)});
                }
                for(const auto& c:af.components)
                    accCorner({std::abs(c.centre.x)+std::abs(c.half.x),std::abs(c.centre.y)+std::abs(c.half.y),std::abs(c.centre.z)+std::abs(c.half.z)});
                const double r=std::sqrt(maxR2);
                frameRadii.emplace(&af,r);
                return r;
            };
            for (const auto& candidate : entries_) if (candidate && candidate->info.role==ms::Role::Aircraft &&
                    candidate->info.id!=e->info.id && candidate->slot<stepStates_.size() && contactEnd>0) {
                const auto frame=airframes_.find(candidate->info.aircraft);
                if (frame==airframes_.end() || !ms::weapon::validMotionPath(candidate->engagementPath) ||
                    candidate->engagementStates.size()!=candidate->engagementPath.size() ||
                    candidate->engagementCg.size()!=candidate->engagementPath.size()) continue;
                const auto& targetPath=candidate->engagementPath;
                const auto& targetStates=candidate->engagementStates;
                // Exact triangle-inequality broad-phase reject: when the initial CG
                // separation exceeds max travel + nose offset + airframe radius + 1 m,
                // swept airframe contact is mathematically impossible.
                if (ownBoundOk && !targetPath.empty()) {
                    const auto targetP0=targetPath.front().position;
                    double targetMaxDisp=0.0,targetMaxCg=0.0;
                    bool tgtBoundOk=true;
                    for(const auto& sample:targetPath) {
                        const double d=length(delta(sample.position,targetP0));
                        if(!std::isfinite(d)){tgtBoundOk=false;break;}
                        targetMaxDisp=std::max(targetMaxDisp,d);
                    }
                    for(const auto& cgOpt:candidate->engagementCg) {
                        if(!cgOpt){tgtBoundOk=false;break;}
                        const double d=std::sqrt(cgOpt->x*cgOpt->x+cgOpt->y*cgOpt->y+cgOpt->z*cgOpt->z);
                        if(!std::isfinite(d)){tgtBoundOk=false;break;}
                        targetMaxCg=std::max(targetMaxCg,d);
                    }
                    if(tgtBoundOk) {
                        const double afRadius=airframeMaxRadius(*frame->second);
                        const double bound=ownMaxDisp+targetMaxDisp+ownMaxNoseDist+targetMaxCg+afRadius+1.0;
                        const auto sep=delta(ownP0,targetP0);
                        const double sep2=sep.x*sep.x+sep.y*sep.y+sep.z*sep.z;
                        if(std::isfinite(bound) && sep2>bound*bound) continue;
                    }
                }
                double end=contactEnd;
                bool exclusiveEnd=exclusive;
                if (!targetStates.back().crashed && targetPath.back().offsetS<end) {
                    end=targetPath.back().offsetS;exclusiveEnd=false;
                }
                if (targetStates.back().diverged ||
                    (targetStates.back().crashed && !stepStates_[candidate->slot].crashed)) {
                    const auto targetCutoff=capturedCutoff(*candidate);
                    if (targetCutoff.first<=end) {end=targetCutoff.first;exclusiveEnd=true;}
                }
                if (!(end>0)) continue;
                std::vector<double> times{0,end};
                const std::vector<ms::weapon::MotionSample>* paths[]={&e->engagementPath,&targetPath};
                for (const auto* path : paths)
                    for (const auto& sample : *path) if (sample.offsetS>0 && sample.offsetS<end) times.push_back(sample.offsetS);
                std::sort(times.begin(),times.end());
                times.erase(std::unique(times.begin(),times.end()),times.end());
                std::vector<ms::weapon::ContactSample> relative;
                relative.reserve(times.size());
                for (const double offset : times) {
                    const auto ownCg=engagementCgAt(*e,offset),targetCg=engagementCgAt(*candidate,offset);
                    if (!ownCg || !targetCg) {relative.push_back({offset,{},false});continue;}
                    const auto ownState=engagementStateAt(*e,offset),targetState=engagementStateAt(*candidate,offset);
                    const auto rotate=[](const sim::VehicleState& state,ms::damage::V3 v) {
                        const auto* r=state.rotationBodyToEcef;
                        return ms::damage::V3{r[0]*v.x+r[1]*v.y+r[2]*v.z,r[3]*v.x+r[4]*v.y+r[5]*v.z,
                                              r[6]*v.x+r[7]*v.y+r[8]*v.z};
                    };
                    const auto nose=ms::damage::V3{ownState.positionEcef[0],ownState.positionEcef[1],ownState.positionEcef[2]}+
                        rotate(ownState,*e->contactNoseFromOriginBodyM-*ownCg);
                    const auto origin=ms::damage::V3{targetState.positionEcef[0],targetState.positionEcef[1],targetState.positionEcef[2]}-
                        rotate(targetState,*targetCg);
                    const auto delta=nose-origin;
                    const auto* r=targetState.rotationBodyToEcef;
                    relative.push_back({offset,{r[0]*delta.x+r[3]*delta.y+r[6]*delta.z,
                                                r[1]*delta.x+r[4]*delta.y+r[7]*delta.z,
                                                r[2]*delta.x+r[5]*delta.y+r[8]*delta.z}});
                }
                const auto geometry=candidate->damage ? candidate->damage->attachedGeometry() : ms::damage::AttachedGeometryView(*frame->second);
                const ms::weapon::ContactWindow window{std::max(0.0,age-dt),dt,spec.armingS,spec.lifeS,end,exclusiveEnd};
                const auto contact=e->fuzeAdapter ? e->fuzeAdapter->evaluateContact(relative,geometry,window)
                    : ms::weapon::contactFuze(relative,geometry,window);
                if (contact.valid && contact.contact && (!firstContact.contact || contact.offsetS<firstContact.offsetS ||
                    (contact.offsetS==firstContact.offsetS && candidate->info.id<physicalVictim))) {
                    firstContact=contact;physicalVictim=candidate->info.id;
                }
            }
            // Commit the earliest physical contact even before arming. An
            // earlier proximity initiation retains its existing semantics;
            // exact initiation-time ties also preserve proximity priority.
            const bool committed=e->fuzeAdapter ? e->fuzeAdapter->commitContact(firstContact) : e->contactFuze.commit(firstContact);
            const bool armedContact=committed && (e->guidance || e->fuzeAdapter) && !e->origin.jettisoned;
            if (firstContact.contact && (!burst || firstContact.fraction<=fraction)) {
                mechanical=contactTransfer(*e,physicalVictim,firstContact);
                if (armedContact && (!burst || firstContact.fraction<fraction)) {
                    burst=true;fraction=firstContact.fraction;burstTarget=physicalVictim;contactInitiation=true;
                    cancelDelay();
                } else if (mechanical && burst && firstContact.fraction<fraction) {
                    // An earlier mechanical impulse invalidates a later
                    // captured free-flight encounter; do not detonate from it.
                    burst=false;
                    cancelDelay();
                }
            }
        }
        if(groundOffset && !e->fuzeAdapter->contactState().consumed() &&
           (!burst || *groundOffset<fraction*dt)) {
            groundWeaponContact(*e,groundContact,ageBefore+*groundOffset,*groundOffset);
            if(e->weaponEnded){ended.push_back(e->info.id);continue;}
            if(pendingGround())continue;
        }
        // Exact swept OBB site impact & proximity fuze against native ground SurfaceUnitModel targets
        // (SAM radar/TELAR complexes 20-22 m).
        if (!burst && !e->origin.jettisoned && ms::weapon::armed(ageBefore, spec) && e->engagementPath.size() >= 2) {
            const V p0 = e->engagementPath.front().position;
            const V p1 = e->engagementPath.back().position;
            double bestHitFrac = 2.0;
            std::uint32_t bestSurfaceTarget = 0;
            for (const auto& candidate : entries_) {
                if (!candidate || candidate->info.id == e->info.id || candidate->info.id == e->info.launcher) continue;
                const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(&pool_->vehicle(candidate->slot));
                if (!surf) continue;
                const auto& ts = pool_->states()[candidate->slot];
                const auto& sp = surf->spec();
                const double* R = ts.rotationBodyToEcef;
                auto toLocal = [&](V worldPt) {
                    const V rel = delta(worldPt, point(ts.positionEcef));
                    return V{R[0] * rel.x + R[3] * rel.y + R[6] * rel.z,
                             R[1] * rel.x + R[4] * rel.y + R[7] * rel.z,
                             R[2] * rel.x + R[5] * rel.y + R[8] * rel.z};
                };
                const V a = toLocal(p0);
                const V b = toLocal(p1);
                const double pad = (spec.seeker == "passive_rf" ||
                                    spec.seeker == "ins_gps" || spec.seeker == "semi_active_laser")
                                       ? std::max(3.0, std::min(spec.fuzeM, 14.0))
                                       : 2.0;
                const double hL = 0.5 * sp.lengthM + pad;
                const double hB = 0.5 * sp.beamM + pad;
                const double hH = 0.5 * sp.heightM + pad;
                const double lo[3] = {-hL, -hB, -hH};
                const double hi[3] = { hL,  hB,  hH};
                const double aArr[3] = {a.x, a.y, a.z};
                const double dArr[3] = {b.x - a.x, b.y - a.y, b.z - a.z};
                double tMin = 0.0, tMax = 1.0;
                bool hit = true;
                for (int axis = 0; axis < 3; ++axis) {
                    if (std::abs(dArr[axis]) < 1e-9) {
                        if (aArr[axis] < lo[axis] || aArr[axis] > hi[axis]) { hit = false; break; }
                    } else {
                        double t1 = (lo[axis] - aArr[axis]) / dArr[axis];
                        double t2 = (hi[axis] - aArr[axis]) / dArr[axis];
                        if (t1 > t2) std::swap(t1, t2);
                        tMin = std::max(tMin, t1);
                        tMax = std::min(tMax, t2);
                        if (tMin > tMax) { hit = false; break; }
                    }
                }
                if (hit && tMin >= 0.0 && tMin <= 1.0 && tMin < bestHitFrac) {
                    bestHitFrac = tMin;
                    bestSurfaceTarget = candidate->info.id;
                }
            }
            if (bestSurfaceTarget != 0u) {
                burst = true;
                fraction = bestHitFrac;
                burstTarget = bestSurfaceTarget;
                contactInitiation = true;
            }
        }
        // Armed surface-attack munitions (JDAM, LGB, ARM) detonate on live terrain impact.
        if (!burst && !e->origin.jettisoned && s.crashed && ms::weapon::armed(ageBefore, spec) &&
            (spec.seeker == "passive_rf" || spec.seeker == "ins_gps" || spec.seeker == "semi_active_laser")) {
            burst = true;
            fraction = std::clamp(liveEnd / std::max(dt, 1e-6), 0.0, 1.0);
            contactInitiation = true;
        }
        if (burst) {
            Detonation det;
            det.store=e->origin.store; det.weapon=e->info.id;
            det.stepFraction=fraction;
            const auto burstState=engagementStateAt(*e,fraction*dt);
            const auto burstPoint=weaponPointAt(*e,fraction*dt,e->burstFromOriginBodyM);
            if (!burstPoint || (e->fixedBurstRequired && !e->burstFromOriginBodyM)) {
                LOG_WARN("session") << "weapon burst material point unavailable for " << e->info.name;
                continue;
            }
            for(int k=0;k<3;++k) {
                det.positionEcef[k]=(&burstPoint->position.x)[k];
                det.axisEcef[k]=(&burstPoint->axis.x)[k];
                det.velocityEcef[k]=(&burstPoint->velocity.x)[k];
            }
            if (contactInitiation) if (const auto* victim=entry(burstTarget)) {
                const auto at=engagementStateAt(*victim,fraction*dt);
                e->origin.missM=length(delta(point(burstState.positionEcef),point(at.positionEcef)));
            }
            if (mechanical) contactReaction(*e,*mechanical);
            const auto damage=detonateAt(det,mechanical ? &*mechanical : nullptr,dynamic_cast<ms::damage::WarheadSceneExecutionV2*>(e->warheadAdapter.get())!=nullptr);
            recordEngagement("detonation",*e,burstTarget,contactInitiation?"contact":"");
            combatEvents_.back().positionEcef[0]=det.positionEcef[0];
            combatEvents_.back().positionEcef[1]=det.positionEcef[1];
            combatEvents_.back().positionEcef[2]=det.positionEcef[2];
            std::copy_n(det.velocityEcef,3,combatEvents_.back().velocityEcef);
            std::set<std::uint32_t> victims;
            for (const auto& hit : damage) if (hit.kind!=static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && hit.slot<entries_.size()) {
                const auto* victim=entries_[hit.slot].get();
                if (victim && victims.insert(victim->info.id).second)
                    recordEngagement("damage",*e,victim->info.id,"warhead",victim->crewLost);
            }
            auto endedState=burstState;
            std::copy_n(det.positionEcef,3,endedState.positionEcef);
            ms::geom::toBody(endedState,det.velocityEcef,endedState.velocityBodyMs);
            const auto pose=terminal(point(det.positionEcef));
            endedState.latitudeRad=pose.latitudeRad; endedState.longitudeRad=pose.longitudeRad; endedState.altitudeMslM=pose.heightM;
            const double sl=std::sin(pose.latitudeRad),cl=std::cos(pose.latitudeRad),so=std::sin(pose.longitudeRad),co=std::cos(pose.longitudeRad);
            const auto* v=det.velocityEcef;
            endedState.velocityNedMs[0]=-sl*co*v[0]-sl*so*v[1]+cl*v[2];
            endedState.velocityNedMs[1]=-so*v[0]+co*v[1]; endedState.velocityNedMs[2]=-cl*co*v[0]-cl*so*v[1]-sl*v[2];
            endWeapon(*e,ms::WeaponEnd::Detonated,endedState); ended.push_back(e->info.id);
        } else if (mechanical) {
            contactReaction(*e,*mechanical);
            contactDamage(*e,*mechanical);
        } else if ((e->guidance || e->fuzeAdapter) && !s.crashed && (age>=spec.lifeS || s.diverged)) {
            recordEngagement("expiry",*e,0,s.diverged?"flight_diverged":"battery_expired");
            endWeapon(*e,ms::WeaponEnd::Expired,s); ended.push_back(e->info.id);
        }
    }
    for (const auto id : ended) removeVehicle(id);
}

std::shared_ptr<const ms::weapon::LaunchZoneTableV1> World::launchZoneTable(const ms::StoreCard& card) const {
    if (card.model.empty()) return {};
    std::string modelName = card.model;
    if (modelName.rfind("jsbsim:", 0) == 0) modelName = modelName.substr(7);
    if (modelName.empty()) return {};
    const auto cached = launchZoneTables_.find(modelName);
    if (cached != launchZoneTables_.end()) return cached->second;

    io::AssetResolver resolver;
    const auto directory = resolver.findAircraft(modelName, {});
    if (directory.empty()) {
        launchZoneTables_[modelName] = {};
        return {};
    }
    const auto path = directory / modelName / (modelName + ".dlz-v1.json");
    if (!std::filesystem::is_regular_file(path)) {
        launchZoneTables_[modelName] = {};
        return {};
    }
    auto table = std::make_shared<ms::weapon::LaunchZoneTableV1>();
    std::string error;
    if (!ms::weapon::loadLaunchZoneTableV1(path, *table, error)) {
        LOG_WARN("session") << "ignoring invalid DLZ table " << path.string() << ": " << error;
        launchZoneTables_[modelName] = {};
        return {};
    }
    launchZoneTables_[modelName] = table;
    return table;
}

ms::LaunchZoneV2 World::launchZoneV2(std::uint32_t vehicle,const std::string& store,std::uint32_t target) const {
    ms::LaunchZoneV2 zone;
    const Entry* e=entry(vehicle); const auto* estimate=vehicleState(target);
    if (!e || !estimate) return zone;
    const ms::StoreCard* card=nullptr;
    for (const auto& s : e->ms.stores()) if (s.store==store) {card=e->ms.storeCard(s.index);break;}
    if (!card || card->storeClass!="aam" || card->model.empty()) return zone;
    const auto& own=pool_->states()[e->slot];
    ms::weapon::LaunchZoneQueryV1 q;
    std::copy_n(own.positionEcef,3,q.launchPosEcef);
    ms::geom::velocityEcef(own,q.launchVelEcef);
    q.launchForwardEcef[0]=own.rotationBodyToEcef[0];
    q.launchForwardEcef[1]=own.rotationBodyToEcef[3];
    q.launchForwardEcef[2]=own.rotationBodyToEcef[6];
    q.launchAltitudeM=own.altitudeMslM;
    q.launchAirspeedMs=own.airspeedTrueMs;
    std::copy_n(estimate->positionEcef,3,q.targetPosEcef);
    ms::geom::velocityEcef(*estimate,q.targetVelEcef);
    q.targetAltitudeM=estimate->altitudeMslM;
    if (const auto table=launchZoneTable(*card)) return ms::weapon::evaluateLaunchZoneV2(*table,q);
    return ms::weapon::evaluateLegacyLaunchZoneV2(*card,q);
}

ms::LaunchZoneWezV1 World::launchZoneWezV1(std::uint32_t vehicle,const std::string& store,std::uint32_t target) const {
    ms::LaunchZoneWezV1 wez;
    const Entry* e=entry(vehicle); const auto* estimate=vehicleState(target);
    if (!e || !estimate) return wez;
    const ms::StoreCard* card=nullptr;
    for (const auto& s : e->ms.stores()) if (s.store==store) {card=e->ms.storeCard(s.index);break;}
    if (!card || card->storeClass!="aam" || card->model.empty()) return wez;
    const auto& own=pool_->states()[e->slot];
    ms::weapon::LaunchZoneQueryV1 q;
    std::copy_n(own.positionEcef,3,q.launchPosEcef);
    ms::geom::velocityEcef(own,q.launchVelEcef);
    q.launchForwardEcef[0]=own.rotationBodyToEcef[0];
    q.launchForwardEcef[1]=own.rotationBodyToEcef[3];
    q.launchForwardEcef[2]=own.rotationBodyToEcef[6];
    q.launchAltitudeM=own.altitudeMslM;
    q.launchAirspeedMs=own.airspeedTrueMs;
    std::copy_n(estimate->positionEcef,3,q.targetPosEcef);
    ms::geom::velocityEcef(*estimate,q.targetVelEcef);
    q.targetAltitudeM=estimate->altitudeMslM;
    if (const auto table=launchZoneTable(*card)) return ms::weapon::evaluateLaunchZoneWezV1(*table,q);
    return ms::weapon::evaluateLegacyLaunchZoneWezV1(*card,q);
}

ms::LaunchZone World::launchZone(std::uint32_t vehicle,const std::string& store,std::uint32_t target) const {
    ms::LaunchZone zone;
    const auto v2=launchZoneV2(vehicle,store,target);
    if (!v2.valid) return zone;
    zone.maximumM=v2.maximumM;
    zone.noEscapeM=v2.noEscapeM;
    zone.minimumM=v2.minimumM;
    return zone;
}
std::uint32_t World::seekerTarget(std::uint32_t vehicle,const std::string& store) const {
    const Entry* e=entry(vehicle);
    if (!e) return 0;
    const ms::StoreCard* card=nullptr;std::uint16_t index=0;
    for (const auto& s : e->ms.stores()) if (s.store==store && ms::weapon::onRailObservationAvailable(s.status)) {card=e->ms.storeCard(s.index);index=s.index;break;}
    if (!card || !infrared(card->seeker)) return 0;
    return onRailSeekerObservation(*e,*card,index);
}

std::uint32_t World::onRailSeekerObservation(const Entry& launcher,const ms::StoreCard& card,std::uint16_t store) const {
    const auto& own=pool_->states()[launcher.slot];
    std::string error; const auto configured=configuredWeaponSpec(card,error);
    if (!configured) return 0;
    const auto profile=payloadProfile(card,error);if(!profile)return 0;
    if(const auto* descriptor=profile->find("seeker");descriptor&&descriptor->bindings.count("measurement_model")) {
        const auto* cached=sampleOnRailSeeker(launcher,card,store);
        if(!cached||!cached->result.tracking||!cached->result.attributionIndex||
           *cached->result.attributionIndex>=cached->attributions.size())return 0;
        return cached->attributions[*cached->result.attributionIndex];
    }
    ms::components::ProviderContextV1 context{card,*profile,*configured,std::nullopt};
    auto provider=profile->explicitProfile() ? payloadProviders_.seeker.create(*profile->find("seeker"),context,error)
        : ms::components::nativeSeekerProviderV1(configured->seekerModel);
    if(!provider)return 0;
    const auto& seeker=provider->config();
    double best=seeker.version==1 ? seeker.launchFovRad : card.value("launch_fov_deg",25.0)*ms::geom::kPi/180.0;
    std::uint32_t found=0;
    for (const auto& candidate : entries_) if (candidate && candidate->info.role==ms::Role::Aircraft && candidate->info.id!=launcher.info.id) {
        const auto& target=pool_->states()[candidate->slot];
        if (target.crashed || target.diverged) continue;
        const V r=delta(point(target.positionEcef),point(own.positionEcef)), tv=velocity(target);
        const double range=length(r);
        if (range<seeker.minimumRangeM) continue;
        double body[3], raw[3]={r.x,r.y,r.z}; ms::geom::toBody(own,raw,body);
        const double off=std::acos(std::clamp(body[0]/range,-1.0,1.0));
        const double aspect=dot(r,tv)/(range*std::max(length(tv),seeker.aspectSpeedFloorMs));
        const double reach=provider->infraredRange(configured->acquireM,aspect,maxAfterburner(target)>seeker.afterburnerThreshold);
        if (off>=best || range>reach) continue;
        const auto path=radioPath(launcher.info.id,candidate->info.id,{});
        if (path && path->terrainMasked) continue;
        best=off; found=candidate->info.id;
    }
    return found;
}

std::optional<ms::damage::AttachedGeometryView> World::seekerGeometryV1(const Entry& target) const {
    if(target.damage)return target.damage->attachedGeometry();
    const auto frame=airframes_.find(target.info.aircraft);
    if(frame==airframes_.end()||!frame->second)return std::nullopt;
    // Intact aircraft already have immutable admitted geometry. A sensor read
    // must not depend on, allocate or reseed the lazy damage-state instance.
    return ms::damage::AttachedGeometryView(*frame->second);
}
std::optional<ms::components::ImageExtentV2> World::projectedSeekerExtentWithCgV1(const Entry& target,
    const sim::VehicleState& observer,const double cg[3]) const {
    using namespace ms::components::measured;
    using ms::components::measured::dot;
    const auto attached=seekerGeometryV1(target);if(!attached)return std::nullopt;
    const auto& state=pool_->states()[target.slot];
    const V relOrigin=subtract(point(state.positionEcef),point(observer.positionEcef));
    const auto ray=unit(relOrigin);
    const V observerDown{observer.rotationBodyToEcef[2],observer.rotationBodyToEcef[5],observer.rotationBodyToEcef[8]};
    auto right=unit(cross(observerDown,ray));if(!(norm(right)>0))return std::nullopt;
    const auto up=unit(cross(ray,right));
    if(!std::all_of(cg,cg+3,[](double v){return std::isfinite(v);}))return std::nullopt;
    const auto* r=state.rotationBodyToEcef;
    // Combine body->ECEF and ECEF->(right, up, ray) into a single 3x3 matrix once
    // per target and use monotonicity of atan() to avoid 400+ atan2 calls per target.
    const double m00=right.x*r[0]+right.y*r[3]+right.z*r[6], m01=right.x*r[1]+right.y*r[4]+right.z*r[7], m02=right.x*r[2]+right.y*r[5]+right.z*r[8];
    const double m10=up.x*r[0]+up.y*r[3]+up.z*r[6],          m11=up.x*r[1]+up.y*r[4]+up.z*r[7],          m12=up.x*r[2]+up.y*r[5]+up.z*r[8];
    const double m20=ray.x*r[0]+ray.y*r[3]+ray.z*r[6],       m21=ray.x*r[1]+ray.y*r[4]+ray.z*r[7],       m22=ray.x*r[2]+ray.y*r[5]+ray.z*r[8];
    const double baseR=dot(relOrigin,right)-(m00*cg[0]+m01*cg[1]+m02*cg[2]);
    const double baseU=dot(relOrigin,up)-(m10*cg[0]+m11*cg[1]+m12*cg[2]);
    const double baseF=dot(relOrigin,ray)-(m20*cg[0]+m21*cg[1]+m22*cg[2]);
    double lowTx=std::numeric_limits<double>::infinity(),highTx=-lowTx,lowTy=lowTx,highTy=-lowTx;
    const auto project=[&](ms::damage::V3 pointBody) noexcept {
        const double px=pointBody.x,py=pointBody.y,pz=pointBody.z;
        const double forward=baseF+m20*px+m21*py+m22*pz;
        if(!(forward>0))return;
        const double rx=baseR+m00*px+m01*py+m02*pz;
        const double ry=baseU+m10*px+m11*py+m12*pz;
        if(!std::isfinite(rx)||!std::isfinite(ry)||!std::isfinite(forward))return;
        const double invF=1.0/forward;
        const double tx=rx*invF,ty=ry*invF;
        if (tx < lowTx) lowTx = tx;
        if (tx > highTx) highTx = tx;
        if (ty < lowTy) lowTy = ty;
        if (ty > highTy) highTy = ty;
    };
    const auto box=[&](ms::damage::V3 centre,ms::damage::V3 half) noexcept {
        for(int x:{-1,1})for(int y:{-1,1})for(int z:{-1,1})
            project(centre+ms::damage::V3{x*half.x,y*half.y,z*half.z});
    };
    const auto& frame=attached->airframe();
    for(const auto i:attached->panelIndices()) {
        const auto& p=frame.panels[i];if(p.surface)for(const auto& corner:p.corners)project(corner);
        else box(p.centre,p.half);
    }
    for(const auto i:attached->componentIndices()) {const auto& c=frame.components[i];box(c.centre,c.half);}
    if(!(highTx>=lowTx)||!(highTy>=lowTy))return std::nullopt;
    ms::components::ImageExtentV2 extent{std::atan(highTx)-std::atan(lowTx),std::atan(highTy)-std::atan(lowTy)};
    return validExtent(extent)?std::optional<ms::components::ImageExtentV2>{extent}:std::nullopt;
}

std::optional<ms::components::ImageExtentV2> World::projectedSeekerExtent(const Entry& target,
    const sim::VehicleState& observer) const {
    double cg[3];pool_->vehicle(target.slot).cgFromOriginBodyM(cg);
    return projectedSeekerExtentWithCgV1(target,observer,cg);
}

void World::evaluateOnRailSeekerV1(const Entry& launcher,std::uint16_t store,Entry::OnRailSeeker& cached,
    const std::vector<ms::countermeasure::Dispenser*>& activeDispensers,
    const std::vector<ThermalSnapshotV1>& thermalSnapshots) const {
    auto* sensor=dynamic_cast<ms::components::SeekerExecutionV2*>(cached.provider.get());
    const auto* descriptor=cached.seekerDescriptor;
    if(!sensor||!descriptor||!cached.configuredSpec)return;
    const auto& configured=*cached.configuredSpec;
    const auto& own=pool_->states()[launcher.slot];
    const auto& config=cached.provider->config();ms::components::SeekerFrameV2 frame;
    ms::components::ReceiverConfiguration receiverScratch;
    const auto* receiver=resolvedReceiver(cached.provider.get(),descriptor,receiverScratch);
    const auto* reticle=receiver&&receiver->reticle?&*receiver->reticle:nullptr;
    const auto* thermalScenePolicy=receiver?&receiver->primaryScene():nullptr;
    const bool dualThermal=receiver&&receiver->isDualThermal();
    const bool physicalThermal=receiver&&receiver->isThermal();
    const auto* sceneClock=dynamic_cast<const ms::components::SeekerSceneClockV1*>(cached.provider.get());
    const bool captureDue=!sceneClock||sceneClock->sceneCaptureDueV1(simTime_);
    const bool buildScene=!physicalThermal||captureDue||reticle!=nullptr;
    const bool finiteSensor=config.engineering.version==3;
    frame.receiverSeed=Rng::forVehicle(options_.seed,0x4F4E5241494Cull,(static_cast<std::uint64_t>(launcher.info.id)<<16)|store).next();
    frame.bodyAxes=std::array<V,3>{{{own.rotationBodyToEcef[0],own.rotationBodyToEcef[3],own.rotationBodyToEcef[6]},
        {own.rotationBodyToEcef[1],own.rotationBodyToEcef[4],own.rotationBodyToEcef[7]},
        {own.rotationBodyToEcef[2],own.rotationBodyToEcef[5],own.rotationBodyToEcef[8]}}};
    frame.timeS=simTime_;frame.ageS=std::max(0.,simTime_-cached.startedTimeS);frame.dtS=options_.dt*options_.frameSkip;
    frame.position=point(own.positionEcef);frame.velocity=velocity(own);
    frame.boresight={own.rotationBodyToEcef[0],own.rotationBodyToEcef[3],own.rotationBodyToEcef[6]};
    frame.up={std::cos(own.latitudeRad)*std::cos(own.longitudeRad),
              std::cos(own.latitudeRad)*std::sin(own.longitudeRad),std::sin(own.latitudeRad)};
    // Legal pylon-umbilical gimbal slaving from launcher's own radar/link designation
    // (never ground truth). Actual detection still requires physical IR receiver lock.
    {
        const double minCueCos=std::cos(config.launchFovRad);
        auto tryCueDesignation=[&](const Designation* d) -> bool {
            if(!d||d->owner!=launcher.info.id||!d->valid||d->retiredV1)return false;
            const auto rel=delta(point(d->estimate.positionEcef),frame.position);
            const double rng=length(rel);
            if(!(rng>1.0))return false;
            const auto ray=ms::components::measured::unit(rel);
            if(dot(ray,frame.boresight)<minCueCos)return false;
            frame.onRailCueDirection=ray;
            return true;
        };
        const std::uint32_t strikeTarget=launcher.ms.strikeTargetForStore(store);
        if(!tryCueDesignation(strikeTarget?designation(strikeTarget):nullptr)) {
            for(auto it=designations_.rbegin();it!=designations_.rend();++it) {
                if(tryCueDesignation(&*it))break;
            }
        }
    }
    ms::components::ThermalSceneFrameV1 thermalScene;
    ms::components::ThermalSceneFrameV1 secondThermalScene;
    if(physicalThermal) {
        if(captureDue) {
            thermalScene=thermalBackground(*thermalScenePolicy,own,simTime_,environment_,&frame.boresight);
            if(dualThermal)secondThermalScene=thermalBackground(*receiver->secondBandScene,own,simTime_,environment_,&frame.boresight);
        } else {
            thermalScene.timeS=simTime_;thermalScene.up=frame.up;
            if(dualThermal){secondThermalScene.timeS=simTime_;secondThermalScene.up=frame.up;}
        }
    }
    cached.attributions.clear();
    if(buildScene) {
    for(const auto& candidate:entries_)if(candidate&&candidate->info.role==ms::Role::Aircraft&&candidate.get()!=&launcher) {
        const auto& target=pool_->states()[candidate->slot];if(target.crashed||target.diverged)continue;
        const auto relative=delta(point(target.positionEcef),frame.position);const auto range=length(relative);
        if(range<config.minimumRangeM)continue;
        const auto ray=ms::components::measured::unit(relative);
        if(dot(ray,frame.boresight)<=std::cos(config.launchFovRad))continue;
        const auto tv=velocity(target);
        const V targetForward{target.rotationBodyToEcef[0],target.rotationBodyToEcef[3],target.rotationBodyToEcef[6]};
        const auto aspect=finiteSensor?ms::components::EngineeringSeekerV3::sourceAspectCosineV3(relative,targetForward):dot(relative,tv)/(range*std::max(length(tv),config.aspectSpeedFloorMs));
        const double optEff = physicalThermal
            ? 1.0
            : ([&]() {
                const double wTau = ms::optical::weatherOpticalTransmittance(range, own.altitudeMslM, target.altitudeMslM, environment_);
                const double losUnit[3] = {ray.x, ray.y, ray.z};
                const double ownUpUnit[3] = {std::cos(own.latitudeRad)*std::cos(own.longitudeRad),std::cos(own.latitudeRad)*std::sin(own.longitudeRad),std::sin(own.latitudeRad)};
                const double sGlare = ms::optical::solarGlareNoiseFactor(losUnit, ownUpUnit, own.altitudeMslM, 3.0, 5.0, environment_, simTime_);
                return wTau / sGlare;
              }());
        const auto reach=cached.provider->infraredRange(configured.acquireM,aspect,maxAfterburner(target)>config.afterburnerThreshold)*std::sqrt(optEff);
        if(!finiteSensor&&range>reach)continue;
        if(physicalThermal){if(!opticalClear(frame.position,point(target.positionEcef),ground_.get()))continue;}
        else {const auto path=radioPath(launcher.info.id,candidate->info.id,{});if(path&&path->terrainMasked)continue;}
        ms::components::SeekerSampleV2 sample;sample.direction=ray;sample.signal=config.aircraftSignal;
        if(finiteSensor){sample.scene=ms::components::SeekerSceneV3{};sample.scene->rangeM=range;
            if(configured.acquireM>0)sample.signal*=std::pow(reach/configured.acquireM,2);}
        else sample.signal*=optEff;
        const bool snapAvailable=candidate->slot<thermalSnapshots.size()&&thermalSnapshots[candidate->slot].hasCg;
        std::optional<ms::components::ImageExtentV2> cachedExtent;
        if(snapAvailable&&(configured.seeker=="imaging_infrared"||physicalThermal)) {
            cachedExtent=projectedSeekerExtentWithCgV1(*candidate,own,thermalSnapshots[candidate->slot].cg);
            if(configured.seeker=="imaging_infrared")sample.imageExtent=cachedExtent;
        }
        if(physicalThermal&&snapAvailable&&cachedExtent) {
            const auto& snap=thermalSnapshots[candidate->slot];
            if(snap.hasThermal)if(const auto geometry=seekerGeometryV1(*candidate)) {
                appendThermalAircraftFromSnapshot(thermalScene,*thermalScenePolicy,own,target,
                    snap.thermal,snap.hasCg,snap.cg,*geometry,*cachedExtent,environment_,frame.samples.size());
                if(dualThermal)appendThermalAircraftFromSnapshot(secondThermalScene,*receiver->secondBandScene,own,target,
                    snap.thermal,snap.hasCg,snap.cg,*geometry,*cachedExtent,environment_,frame.samples.size());
            }
        }
        frame.samples.push_back(sample);cached.attributions.push_back(candidate->info.id);
    }
    for(const auto* dispenser:activeDispensers)for(const auto& decoy:dispenser->decoys()) {
        if(decoy.kind!=ms::countermeasure::Kind::Flare)continue;
        const V at{decoy.position.x,decoy.position.y,decoy.position.z};
        const auto relative=delta(at,frame.position);const auto range=length(relative);
        if(range<config.minimumRangeM||(!finiteSensor&&range>configured.acquireM))continue;
        const auto ray=ms::components::measured::unit(relative);
        if(dot(ray,frame.boresight)<=std::cos(config.launchFovRad))continue;
        ms::rf::PathOptions path;path.ground=ground_.get();
        if(physicalThermal){if(!opticalClear(frame.position,at,ground_.get()))continue;}
        else if(ms::rf::computePath({own.latitudeRad,own.longitudeRad,own.altitudeMslM},terminal(at),path).terrainMasked)continue;
        ms::components::SeekerSampleV2 sample;sample.direction=ray;
        const double flareWeatherTau=ms::optical::weatherOpticalTransmittance(range,own.altitudeMslM,terminal(at).heightM,environment_);
        sample.signal=cached.provider->decoySignal(std::max(0.,simTime_-decoy.launchTimeS),true)*flareWeatherTau;
        if(finiteSensor){sample.scene=ms::components::SeekerSceneV3{};sample.scene->rangeM=range;}
        if(physicalThermal) {
            const double age=std::max(0.,simTime_-decoy.launchTimeS);
            const auto rate=directionRate(relative,delta(V{decoy.velocity.x,decoy.velocity.y,decoy.velocity.z},frame.velocity));
            appendThermalFlare(thermalScene,*thermalScenePolicy,decoy,ray,rate,range,age,own.altitudeMslM,environment_,frame.samples.size());
            if(dualThermal)appendThermalFlare(secondThermalScene,*receiver->secondBandScene,decoy,ray,rate,range,age,own.altitudeMslM,environment_,frame.samples.size());
        }
        // Cartridge flame geometry/signatures are not invented. An absent
        // extent is unavailable imagery, never a semantic flare discriminator.
        frame.samples.push_back(sample);cached.attributions.push_back(decoy.id);
    }
    cached.sceneAttributionsV3[simTime_]=std::move(cached.attributions);
    }
    if(physicalThermal) {
        ms::components::SeekerNavigationPoseV1 aligned;aligned.valid=true;aligned.timeS=simTime_;
        aligned.position=frame.position;aligned.velocity=frame.velocity;aligned.bodyToEcef=*frame.bodyAxes;
        thermalScene.navigation=aligned;
        if(reticle) {
            if(auto* detector=dynamic_cast<ms::components::ThermalReticleSeekerExecutionV1*>(cached.provider.get())) {
                cached.result=detector->sampleThermalReticleV1(frame,thermalScene);
                // Scalar reticle raw features carry no referee attribution; World
                // performs referee-only attribution after the seeker returns.
                if(cached.result.tracking&&cached.result.track&&!cached.result.attributionIndex&&
                   thermalScene.patches.size()==thermalScene.refereeAttributionIndices.size()) {
                    using namespace ms::components::measured;
                    const double dtMid=simTime_-cached.result.measurementTimeS.value_or(simTime_);
                    const double gate=std::max(reticle->policy.detector.associationGateRad,
                        std::sqrt(std::max(0.,cached.result.angularVarianceRad2.value_or(0.))));
                    double bestScore=0;std::optional<std::size_t> bestId;
                    for(std::size_t i=0;i<thermalScene.patches.size();++i) {
                        if(!thermalScene.refereeAttributionIndices[i])continue;
                        const auto& patch=thermalScene.patches[i];
                        const V dir=unit(subtract(patch.direction,scale(patch.directionRate,dtMid)));
                        const double halfPatch=.5*std::hypot(patch.widthRad,patch.heightRad);
                        const double sep=std::acos(std::clamp(dot(dir,cached.result.track->direction),-1.,1.));
                        if(sep>gate+halfPatch)continue;
                        const double score=std::max(0.,patch.radianceWm2Sr)*std::max(1e-12,patch.widthRad*patch.heightRad)/(sep+1e-6);
                        if(score>bestScore){bestScore=score;bestId=thermalScene.refereeAttributionIndices[i];}
                    }
                    cached.result.attributionIndex=bestId;
                }
            } else cached.result={};
        } else if(dualThermal) {
            secondThermalScene.navigation=aligned;
            if(auto* detector=dynamic_cast<ms::components::ThermalDualBandSeekerExecutionV1*>(cached.provider.get()))
                cached.result=detector->sampleThermalDualBandV1(frame,{{thermalScene,secondThermalScene}});
            else cached.result={};
        } else if(auto* detector=dynamic_cast<ms::components::ThermalSeekerExecutionV1*>(cached.provider.get())) {
            cached.result=detector->sampleThermalV1(frame,thermalScene);
        }
        else cached.result={};
    } else if(!descriptor->bindings.count("receiver_model"))cached.result=sensor->sample(frame);
    else cached.result={};
    const double attributionEpoch=cached.result.measurementTimeS.value_or(simTime_);
    auto original=cached.sceneAttributionsV3.find(attributionEpoch);
    if(original==cached.sceneAttributionsV3.end()&&reticle) {
        const double span=std::max(options_.dt*options_.frameSkip,config.engineering.samplePeriodS)+1e-9;
        const auto candidate=cached.sceneAttributionsV3.lower_bound(attributionEpoch);
        if(candidate!=cached.sceneAttributionsV3.end()&&candidate->first-attributionEpoch<=span)original=candidate;
    }
    cached.attributions=original==cached.sceneAttributionsV3.end()?std::vector<std::uint32_t>{}:original->second;
    const double retention=std::max(3.,config.engineering.processingDelayS+config.engineering.memoryS+2*config.engineering.samplePeriodS);
    while(!cached.sceneAttributionsV3.empty()&&(cached.sceneAttributionsV3.begin()->first<simTime_-retention||cached.sceneAttributionsV3.size()>2048))
        cached.sceneAttributionsV3.erase(cached.sceneAttributionsV3.begin());
    cached.timeS=simTime_;
}

const World::Entry::OnRailSeeker* World::sampleOnRailSeeker(const Entry& launcher,
    const ms::StoreCard& card,std::uint16_t store) const {
    if(const auto existing=launcher.onRailSeekers.find(store);
       existing!=launcher.onRailSeekers.end()&&existing->second.card==&card&&
       existing->second.timeS==simTime_&&existing->second.provider) {
        return dynamic_cast<const ms::components::SeekerExecutionV2*>(existing->second.provider.get())?&existing->second:nullptr;
    }
    auto& cached=launcher.onRailSeekers[store];
    if(cached.card!=&card) {
        std::string error;const auto configured=configuredWeaponSpec(card,error);if(!configured)return nullptr;
        const auto profile=payloadProfile(card,error);if(!profile)return nullptr;
        const auto* descriptor=profile->find("seeker");
        if(!descriptor||!descriptor->bindings.count("measurement_model"))return nullptr;
        cached={};cached.card=&card;cached.startedTimeS=simTime_;
        cached.configuredSpec=configured;cached.profile=profile;cached.seekerDescriptor=descriptor;
        ms::components::ProviderContextV1 context{card,*profile,*configured,std::nullopt};
        cached.provider=payloadProviders_.seeker.create(*descriptor,context,error);
    }
    if(!dynamic_cast<ms::components::SeekerExecutionV2*>(cached.provider.get()))return nullptr;
    if(cached.timeS==simTime_)return &cached;
    const auto activeDispensers=dispensers();
    std::vector<ThermalSnapshotV1> thermalSnapshots(entries_.size());
    for(std::size_t slot=0;slot<entries_.size();++slot) {
        const auto& cand=entries_[slot];
        if(!cand||cand->info.role!=ms::Role::Aircraft)continue;
        auto& snap=thermalSnapshots[slot];
        auto& model=pool_->vehicle(slot);
        if(model.cgFromOriginBodyM(snap.cg)&&std::all_of(snap.cg,snap.cg+3,[](double v){return std::isfinite(v);}))
            snap.hasCg=true;
        if(const auto* native=dynamic_cast<const sim::NativeThermalSourceV1*>(&model))
            snap.hasThermal=native->nativeThermalSnapshotV1(snap.thermal)&&snap.thermal.ambientAvailable;
    }
    evaluateOnRailSeekerV1(launcher,store,cached,activeDispensers,thermalSnapshots);
    return &cached;
}

void World::sampleOnRailSeekers() {
    struct OnRailJob {
        const Entry* launcher=nullptr;
        std::uint16_t store=0;
        Entry::OnRailSeeker* cached=nullptr;
        bool isReticle=false;
    };
    std::vector<OnRailJob> jobs;
    unsigned reticleJobCount=0u;
    bool anyCaptureDue=false;
    bool anyNeedsScene=false;
    for(const auto& launcher:entries_)if(launcher) {
        const auto& stores=launcher->ms.stores();
        if(stores.empty()) {
            if(!launcher->onRailSeekers.empty())launcher->onRailSeekers.clear();
            launcher->hasIrStores = false;
            launcher->irStoresRev = launcher->ms.storeRevision();
            continue;
        }
        const std::uint64_t curStoreRev = launcher->ms.storeRevision();
        if(launcher->irStoresRev != curStoreRev) {
            bool anyIr = false;
            for(const auto& s : stores) {
                const auto* c = launcher->ms.storeCard(s.index);
                if(c && infrared(c->seeker)) { anyIr = true; break; }
            }
            launcher->hasIrStores = anyIr;
            launcher->irStoresRev = curStoreRev;
        }
        if(!launcher->hasIrStores && launcher->onRailSeekers.empty()) continue;
        const auto& payloads=launcher->ms.payloads();
        const auto stationOperating=[&](std::uint16_t payloadIndex) noexcept -> bool {
            if(payloadIndex<payloads.size()&&payloads[payloadIndex].index==payloadIndex)
                return payloads[payloadIndex].state==ms::PayloadState::Operate;
            for(const auto& p:payloads)if(p.index==payloadIndex)return p.state==ms::PayloadState::Operate;
            return false;
        };
        const bool hadExisting=!launcher->onRailSeekers.empty();
        auto& installed = onRailInstalledBuf_;
        installed.clear();
        // Authentic fighter SMS cools only the priority (first) Loaded rail per IR store card
        // when StoreStation is Operate, plus any store explicitly PoweringUp/Ready/Releasing
        // or already observed via seekerTarget(). Spare Loaded rails stay uncooled until
        // promoted by release or selected for a multi-missile salvo.
        auto& activeIrCards = onRailActiveCardsBuf_;
        activeIrCards.clear();
        for(const auto& s:stores) {
            const bool obs=ms::weapon::onRailObservationAvailable(s.status);
            const bool act=s.status==ms::StoreStatus::PoweringUp||
                s.status==ms::StoreStatus::Ready||
                s.status==ms::StoreStatus::Releasing||
                s.status==ms::StoreStatus::PoweringDown;
            if(!(obs||act))continue;
            const auto* c=launcher->ms.storeCard(s.index);
            if(!c||!infrared(c->seeker))continue;
            const auto it=launcher->onRailSeekers.find(s.index);
            if(act||(it!=launcher->onRailSeekers.end()&&it->second.card==c)) {
                if(std::find(activeIrCards.begin(),activeIrCards.end(),c)==activeIrCards.end())
                    activeIrCards.push_back(c);
            }
        }
        for(const auto& store:stores) {
            const bool observable=ms::weapon::onRailObservationAvailable(store.status);
            const bool storeActive=store.status==ms::StoreStatus::PoweringUp||
                store.status==ms::StoreStatus::Ready||
                store.status==ms::StoreStatus::Releasing||
                store.status==ms::StoreStatus::PoweringDown;
            const bool attached=observable||storeActive;
            if(!attached)continue;
            // A missile sealed inside a shut internal stealth weapon bay cannot passively
            // receive external optical IR radiation until the bay doors open or a strike activates it.
            if(!storeActive&&launcher->ms.storeInWeaponBay(store.index)&&store.bayDoors<=0.0)continue;
            const auto* card=launcher->ms.storeCard(store.index);if(!card||!infrared(card->seeker))continue;
            auto existingIt=launcher->onRailSeekers.find(store.index);
            const bool alreadyObserved=existingIt!=launcher->onRailSeekers.end()&&existingIt->second.card==card;
            if(!alreadyObserved&&!storeActive) {
                if(!stationOperating(store.payload))continue;
                if(std::find(activeIrCards.begin(),activeIrCards.end(),card)!=activeIrCards.end())continue;
                activeIrCards.push_back(card);
            }
            if(alreadyObserved) {
                if(!observable&&(!existingIt->second.seekerDescriptor||!existingIt->second.seekerDescriptor->bindings.count("receiver_model")))
                    continue;
                if(hadExisting)installed.push_back(store.index);
                if(existingIt->second.timeS!=simTime_&&
                   dynamic_cast<ms::components::SeekerExecutionV2*>(existingIt->second.provider.get())) {
                    const auto* clock=dynamic_cast<const ms::components::SeekerSceneClockV1*>(existingIt->second.provider.get());
                    const bool due=!clock||clock->sceneCaptureDueV1(simTime_);
                    ms::components::ReceiverConfiguration receiverScratch;
                    const auto* receiver=resolvedReceiver(existingIt->second.provider.get(),existingIt->second.seekerDescriptor,receiverScratch);
                    const bool isReticle=receiver&&receiver->reticle.has_value();
                    const bool needsScene=due||isReticle;
                    anyCaptureDue=anyCaptureDue||due;
                    anyNeedsScene=anyNeedsScene||needsScene;
                    if(isReticle)++reticleJobCount;
                    jobs.push_back({launcher.get(),store.index,&existingIt->second,isReticle});
                }
                continue;
            }
            std::string error;const auto profile=payloadProfile(*card,error);
            const auto* descriptor=profile?profile->find("seeker"):nullptr;
            if(!observable&&(!descriptor||!descriptor->bindings.count("receiver_model")))continue;
            // Read availability is not component lifetime or processing time.
            // Keep the powered receiver's optical/servo/processing clocks
            // running while preparation gates its public on-rail query.
            if(hadExisting)installed.push_back(store.index);
            if(!descriptor||!descriptor->bindings.count("measurement_model"))continue;
            const auto configured=configuredWeaponSpec(*card,error);if(!configured)continue;
            auto& cached=launcher->onRailSeekers[store.index];
            cached={};cached.card=card;cached.startedTimeS=simTime_;
            cached.configuredSpec=configured;cached.profile=profile;cached.seekerDescriptor=descriptor;
            ms::components::ProviderContextV1 context{*card,*profile,*configured,std::nullopt};
            cached.provider=payloadProviders_.seeker.create(*descriptor,context,error);
            if(dynamic_cast<ms::components::SeekerExecutionV2*>(cached.provider.get())) {
                ms::components::ReceiverConfiguration receiverScratch;
                const auto* receiver=resolvedReceiver(cached.provider.get(),cached.seekerDescriptor,receiverScratch);
                const bool isReticle=receiver&&receiver->reticle.has_value();
                if(isReticle)++reticleJobCount;
                anyCaptureDue=true;
                anyNeedsScene=true;
                jobs.push_back({launcher.get(),store.index,&cached,isReticle});
            }
        }
        if(hadExisting) {
            for(auto it=launcher->onRailSeekers.begin();it!=launcher->onRailSeekers.end();) {
                if(std::find(installed.begin(),installed.end(),it->first)==installed.end())
                    it=launcher->onRailSeekers.erase(it);
                else ++it;
            }
        }
    }
    if(jobs.empty())return;
    std::vector<ms::countermeasure::Dispenser*> activeDispensers;
    std::vector<ThermalSnapshotV1> thermalSnapshots;
    if(anyNeedsScene) {
        activeDispensers=dispensers();
        thermalSnapshots.resize(entries_.size());
        for(std::size_t slot=0;slot<entries_.size();++slot) {
            const auto& cand=entries_[slot];
            if(!cand||cand->info.role!=ms::Role::Aircraft)continue;
            auto& snap=thermalSnapshots[slot];
            auto& model=pool_->vehicle(slot);
            if(model.cgFromOriginBodyM(snap.cg)&&std::all_of(snap.cg,snap.cg+3,[](double v){return std::isfinite(v);}))
                snap.hasCg=true;
            if(const auto* native=dynamic_cast<const sim::NativeThermalSourceV1*>(&model))
                snap.hasThermal=native->nativeThermalSnapshotV1(snap.thermal)&&snap.thermal.ambientAvailable;
        }
    }
    if(reticleJobCount>0u&&reticleJobCount<jobs.size()) {
        std::stable_partition(jobs.begin(),jobs.end(),[](const OnRailJob& j){return j.isReticle;});
    }
    const bool useParallel=anyNeedsScene&&jobs.size()>1u&&pool_->workers()>1u;
    const bool allowDualParallel=useParallel&&pool_->workers()>jobs.size();
    std::atomic<unsigned> remainingReticleJobs{reticleJobCount};
    const auto runJob=[&](std::size_t ji) {
        const auto& job=jobs[ji];
        struct JobDoneGuard {
            std::atomic<unsigned>* counter;
            ~JobDoneGuard() noexcept { if(counter)counter->fetch_sub(1u, std::memory_order_relaxed); }
        } doneGuard{job.isReticle ? &remainingReticleJobs : nullptr};
        ms::components::ReticleNestedPoolGuard nestedGuard((useParallel && job.isReticle && reticleJobCount > 1u) ? &remainingReticleJobs : nullptr, pool_->workers());
        ms::components::DualBandParallelGuardV1 dualGuard(allowDualParallel);
        evaluateOnRailSeekerV1(*job.launcher,job.store,*job.cached,activeDispensers,thermalSnapshots);
    };
    if(useParallel) {
        pool_->forEach(jobs.size(),runJob);
    } else {
        for(std::size_t ji=0;ji<jobs.size();++ji)runJob(ji);
    }
}
} // namespace fsim::session
