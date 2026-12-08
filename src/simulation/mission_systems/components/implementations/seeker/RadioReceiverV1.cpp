#include "RadioReceiverV1.h"
#include "simulation/mission_systems/components/support/MeasuredSeekerV2.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <tuple>
#include <chrono>

namespace fsim::ms::components {
using namespace measured;
namespace {
constexpr double pi=3.14159265358979323846,light=299792458.,boltzmann=1.380649e-23;
constexpr double kFourPiCubed=(4.*pi)*(4.*pi)*(4.*pi);
constexpr double kLn10Over10=0.23025850929940456840179914546844;
bool positive(double x){return std::isfinite(x)&&x>0;}
bool nonnegative(double x){return std::isfinite(x)&&x>=0;}
double linear(double db){return std::exp(db*kLn10Over10);}
void resetResultPreserveCapacity(RadioReceiverResultV1& r) noexcept {
    r.valid=false;r.semiActive=false;r.homeOnJam=false;r.timeS=0;
    r.totalInterferencePowerW=0;
    r.observationStartTimeS=0;r.observationEndTimeS=0;r.integratedTimeS=0;
    r.coincidenceFirstTimeS=0;r.coincidenceLastTimeS=0;r.coincidenceIntervals=0;
    r.programIntervals.clear();r.intervalStartTimeS.clear();
    r.intervalEndTimeS.clear();r.intervalEnergyFraction.clear();
    r.pointing={};r.waveform={};r.config={};r.stats={};
    r.spectrum.interval=0;r.spectrum.kept=false;r.spectrum.rows=0;r.spectrum.filters=0;r.spectrum.firstGate=0;
    r.spectrum.prfHz=0;r.spectrum.gateM=0;r.spectrum.ambiguousRangeM=0;r.spectrum.ambiguousRateMs=0;
    r.spectrum.mainBeamRateMs=std::numeric_limits<double>::quiet_NaN();
    r.spectrum.notchMs=0;
    r.spectrum.altitudeM=std::numeric_limits<double>::quiet_NaN();
    r.spectrum.power.clear();r.spectrum.peaks.clear();
    r.cells.kept=false;r.cells.interval=0;r.cells.rows=0;r.cells.filters=0;
    r.cells.tested.clear();r.cells.thermalNoiseRelative.clear();r.cells.localNoiseRelative.clear();
    r.cells.cfarThresholdRelative.clear();r.cells.clutterThresholdRelative.clear();r.cells.decisionThresholdRelative.clear();
    r.hits.clear();r.measurements.clear();
}
bool close(double a,double b){return std::abs(a-b)<=1e-6*std::max(std::abs(b),1.);}
struct Beam {V forward,right,down;};
Beam beamFor(V pointing,const std::array<V,3>& axes) {
    Beam b;b.forward=unit(pointing);b.right=unit(subtract(axes[1],scale(b.forward,dot(axes[1],b.forward))));
    if(norm(b.right)<.5)b.right=unit(cross(axes[2],b.forward));
    b.down=unit(cross(b.forward,b.right));return b;
}
V measuredBeamRay(const Beam& beam,double az,double el) {
    // The difference channels encode azimuth in the forward/right plane and
    // elevation above that plane. Invert those spherical coordinates in
    // this physical beam before any navigation-frame reconstruction.
    return unit(add(scale(beam.forward,std::cos(el)*std::cos(az)),
        add(scale(beam.right,std::cos(el)*std::sin(az)),scale(beam.down,-std::sin(el)))));
}
auto physicalKey(const RadioEchoSceneV1& e) {
    return std::tuple{e.direction.x,e.direction.y,e.direction.z,e.receiverRangeM,e.transmitterRangeM,e.delayRangeM,
        e.dopplerHz,e.rcsM2,e.receiverExcessLossDb,e.transmitterExcessLossDb,e.transmitterPowerW,e.transmitterGainLinear,e.fluctuation};
}
auto jammerKey(const RadioJammerSceneV1& j) {
    return std::tuple{j.direction.x,j.direction.y,j.direction.z,j.rangeM,j.incidentDensityWHz,j.bandwidthHz,j.noiseJamming};
}
bool sameProgram(const radar::signal::Waveform& a,const radar::signal::Waveform& b) {
    if(a.m!=b.m||a.gateM!=b.gateM||a.wavelengthM!=b.wavelengthM||a.intervals.size()!=b.intervals.size())return false;
    for(std::size_t i=0;i<a.intervals.size();++i) {
        const auto& x=a.intervals[i];const auto& y=b.intervals[i];
        if(std::tie(x.prfHz,x.pulses,x.gates,x.blankedGates,x.ambiguousRangeM,x.ambiguousRateMs,x.pulseS)!=
            std::tie(y.prfHz,y.pulses,y.gates,y.blankedGates,y.ambiguousRangeM,y.ambiguousRateMs,y.pulseS))return false;
    }
    return true;
}
V navigationRay(V ray,const std::array<V,3>& actual,const SeekerNavigationPoseV1& nav) {
    V result{};for(unsigned i=0;i<3;++i)result=add(result,scale(nav.bodyToEcef[i],dot(actual[i],ray)));return unit(result);
}
}
double RadioReceiverV1::durationS(const radar::signal::Waveform& w) noexcept {
    double result=0;for(const auto& interval:w.intervals)result+=interval.pulses/interval.prfHz;return result;
}
static bool validWaveformDomainV1(const radar::signal::Waveform& w,const radar::signal::Settings& p,std::size_t maximumIntervals) noexcept {
    if(w.intervals.empty()||w.intervals.size()>maximumIntervals||w.m<1||static_cast<std::size_t>(w.m)>w.intervals.size()||
        !positive(w.gateM)||w.gateM<.01||w.gateM>5000||!positive(w.rateResolutionMs)||w.rateResolutionMs<1e-6||!positive(w.wavelengthM)||
        !positive(p.rangeScaleM)||p.rangeScaleM>500000||!std::isfinite(p.minRateMs)||!std::isfinite(p.maxRateMs)||
        p.minRateMs>=p.maxRateMs||std::abs(p.minRateMs)>10000||std::abs(p.maxRateMs)>10000||
        !positive(p.pfaInterval)||p.pfaInterval>=.1||p.cfarCells<4||p.cfarCells>62||p.cfarCells%2||
        p.cfarGuard<0||p.cfarGuard>8||p.coincidence<0||p.coincidence>2||p.knownNoiseThreshold||
        !nonnegative(p.notchMs)||p.notchMs>1000)return false;
    std::uint64_t cells=0;
    for(const auto& iv:w.intervals) {
        if(!positive(iv.prfHz)||iv.prfHz>1e7||iv.pulses<4||iv.pulses>256||iv.gates<8||iv.gates>2048||
            iv.blankedGates<0||iv.blankedGates>iv.gates-8||!positive(iv.pulseS)||iv.pulseS*iv.prfHz>=1||
            !positive(iv.ambiguousRangeM)||!positive(iv.ambiguousRateMs)||
            !close(iv.ambiguousRangeM,light/(2*iv.prfHz))||!close(iv.ambiguousRateMs,w.wavelengthM*iv.prfHz/2))return false;
        const double expectedGates=std::floor(iv.ambiguousRangeM/w.gateM);
        const double expectedBlank=std::ceil(light*iv.pulseS/(2*w.gateM));
        if(!close(iv.gates,expectedGates)||!close(iv.blankedGates,expectedBlank))return false;
        cells+=static_cast<std::uint64_t>(iv.gates-iv.blankedGates)*static_cast<std::uint64_t>(iv.pulses);
    }
    const double grid=std::ceil(p.rangeScaleM/w.gateM)*std::ceil((p.maxRateMs-p.minRateMs)/w.rateResolutionMs)*
        std::pow(2*p.coincidence+1,2);
    return cells<=131072&&std::isfinite(grid)&&grid<=64.*1024*1024&&positive(RadioReceiverV1::durationS(w))&&RadioReceiverV1::durationS(w)<=.25;
}
bool RadioReceiverV1::validWaveform(const radar::signal::Waveform& w,const radar::signal::Settings& p) noexcept {return validWaveformDomainV1(w,p,5);}
bool RadioReceiverV1::validObservedWaveform(const radar::signal::Waveform& w,const radar::signal::Settings& p) noexcept {return validWaveformDomainV1(w,p,32);}
bool RadioReceiverV1::validConfig(const RadioReceiverConfigV1& c) noexcept {
    const auto& a=c.aperture;
    const bool taper=a.shape==rf::ApertureShape::Rectangular?
        a.taper==rf::Taper::Uniform||a.taper==rf::Taper::Cosine||a.taper==rf::Taper::CosineSquared||a.taper==rf::Taper::Taylor:
        a.shape==rf::ApertureShape::Circular&&(a.taper==rf::Taper::Uniform||a.taper==rf::Taper::Parabolic||a.taper==rf::Taper::ParabolicSquared);
    return c.version==1&&positive(c.frequencyHz)&&c.frequencyHz>=1e6&&c.frequencyHz<=1e12&&
        positive(c.temperatureK)&&c.temperatureK>=1&&c.temperatureK<=2000&&nonnegative(c.noiseFigureDb)&&c.noiseFigureDb<=100&&
        nonnegative(c.systemLossDb)&&c.systemLossDb<=100&&positive(c.transmitAveragePowerW)&&c.transmitAveragePowerW<=1e7&&
        positive(c.bandwidthHz)&&c.bandwidthHz>=1&&c.bandwidthHz<=1e10&&positive(c.monopulseSlope)&&c.monopulseSlope>=1e-6&&c.monopulseSlope<=100&&
        positive(c.clutterRateSigmaMs)&&c.clutterRateSigmaMs>=1e-6&&c.clutterRateSigmaMs<=1000&&positive(c.associationGateRad)&&c.associationGateRad<1.5&&
        positive(c.temporalMemoryS)&&c.temporalMemoryS<=5&&
        positive(c.observationWindowS)&&c.observationWindowS<=.25&&
        taper&&positive(a.widthM)&&a.widthM<=2&&positive(a.heightM)&&a.heightM<=2&&
        nonnegative(a.pedestal)&&a.pedestal<=1&&positive(a.efficiency)&&a.efficiency<=1&&
        positive(a.taylorSidelobeDb)&&a.taylorSidelobeDb<=100&&a.taylorNbar>=2&&a.taylorNbar<=16&&
        std::isfinite(a.peakGainDbi)&&a.peakGainDbi<=70&&std::isfinite(a.floorDbi)&&a.floorDbi>=-150&&a.floorDbi<=30&&
        std::isfinite(a.backDbi)&&a.backDbi>=-150&&a.backDbi<=30&&nonnegative(a.scanExponent)&&a.scanExponent<=10&&
        validWaveform(c.waveform,c.processing)&&close(c.waveform.wavelengthM,light/c.frequencyHz);
}
bool RadioReceiverV1::validIlluminationProgram(const radar::signal::Waveform& w) noexcept {
    if(w.intervals.empty()||w.intervals.size()>32||!positive(w.wavelengthM)||!positive(w.gateM)||
        w.m<1||static_cast<std::size_t>(w.m)>w.intervals.size())return false;
    for(const auto& iv:w.intervals) {
        if(!positive(iv.prfHz)||iv.prfHz>1e7||iv.pulses<4||iv.pulses>65536||iv.gates<8||iv.gates>2048||
            iv.blankedGates<0||iv.blankedGates>iv.gates-8||!positive(iv.pulseS)||iv.pulseS*iv.prfHz>=1||
            !close(iv.ambiguousRangeM,light/(2*iv.prfHz))||!close(iv.ambiguousRateMs,w.wavelengthM*iv.prfHz/2)||
            !close(iv.gates,std::floor(iv.ambiguousRangeM/w.gateM))||
            !close(iv.blankedGates,std::ceil(light*iv.pulseS/(2*w.gateM))))return false;
    }
    for(std::size_t i=0;i<w.intervals.size();++i)for(std::size_t j=0;j<i;++j)
        if(w.intervals[i].prfHz==w.intervals[j].prfHz)return false;
    return positive(durationS(w))&&durationS(w)<=5;
}
bool RadioReceiverV1::validScene(const RadioSceneFrameV1& s,const RadioReceiverConfigV1& c,bool semi) noexcept {
    if(!nonnegative(s.timeS)||!positive(s.frequencyHz)||s.frequencyHz<1e6||s.frequencyHz>1e12||
        (!semi&&!close(s.frequencyHz,c.frequencyHz))||
        !nonnegative(s.interferencePowerW)||s.interferencePowerW>1e7||!finite(s.up)||std::abs(norm(s.up)-1)>1e-6||
        s.echoes.size()>128||s.groundPatches.size()>512||s.refereeAttributionIndices.size()!=s.echoes.size()||
        (s.mainBeamClutterRateMs&&!std::isfinite(*s.mainBeamClutterRateMs))||
        (s.altitudeM&&(!nonnegative(*s.altitudeM)||*s.altitudeM>1e6)))return false;
    if(semi&&s.illuminationAvailable&&(!s.illuminationWaveform||!validIlluminationProgram(*s.illuminationWaveform)||
        !close(s.illuminationWaveform->wavelengthM,light/s.frequencyHz)||!s.illuminationClock||!s.illuminationClock->illuminating||
        !std::isfinite(s.illuminationClock->epochS)||s.illuminationClock->epochS<0||
        !positive(s.illuminationClock->periodS)||s.illuminationClock->periodS>5||
        !s.navigation||!s.navigation->valid||s.navigation->timeS!=s.timeS||!finite(s.navigation->position)||!finite(s.navigation->velocity)))return false;
    if(semi&&s.illuminationAvailable) {
        const auto& axes=s.navigation->bodyToEcef;
        for(const auto axis:axes)if(!finite(axis)||std::abs(norm(axis)-1)>1e-6)return false;
        if(std::abs(dot(axes[0],axes[1]))>1e-6||norm(subtract(cross(axes[0],axes[1]),axes[2]))>1e-6)return false;
    }
    const auto valid=[&](const auto& e){return finite(e.direction)&&std::abs(norm(e.direction)-1)<=1e-6&&
        positive(e.receiverRangeM)&&nonnegative(e.delayRangeM)&&std::isfinite(e.dopplerHz)&&std::abs(e.dopplerHz)<=1e8&&
        nonnegative(e.rcsM2)&&e.rcsM2<=1e12&&nonnegative(e.receiverExcessLossDb)&&e.receiverExcessLossDb<=1000&&
        nonnegative(e.transmitterExcessLossDb)&&e.transmitterExcessLossDb<=1000&&e.fluctuation<=2&&
        nonnegative(e.transmitterRangeM)&&nonnegative(e.transmitterPowerW)&&nonnegative(e.transmitterGainLinear)&&
        (!semi||!s.illuminationAvailable||(positive(e.transmitterRangeM)&&positive(e.transmitterPowerW)&&positive(e.transmitterGainLinear)));};
    if(s.jammers.size()>64||(!s.refereeJammerAttributionIndices.empty()&&s.refereeJammerAttributionIndices.size()!=s.jammers.size()))return false;
    const auto validJam=[&](const RadioJammerSceneV1& j){return finite(j.direction)&&std::abs(norm(j.direction)-1)<=1e-6&&
        positive(j.rangeM)&&nonnegative(j.incidentDensityWHz)&&j.incidentDensityWHz<=1e6&&nonnegative(j.bandwidthHz);};
    return std::all_of(s.echoes.begin(),s.echoes.end(),valid)&&std::all_of(s.groundPatches.begin(),s.groundPatches.end(),valid)&&
        std::all_of(s.jammers.begin(),s.jammers.end(),validJam);
}
double RadioReceiverV1::energySnr(const RadioReceiverConfigV1& c,const RadioEchoSceneV1& e,
    double receiveGain,double frequency,double dwell,bool semi) noexcept {
    if(!positive(receiveGain)||!positive(frequency)||!positive(dwell)||!positive(e.receiverRangeM)||!positive(e.rcsM2))return 0;
    const double txRange=semi?e.transmitterRangeM:e.receiverRangeM;
    const double txGain=semi?e.transmitterGainLinear:receiveGain;
    const double power=semi?e.transmitterPowerW:c.transmitAveragePowerW;
    if(!positive(txRange)||!positive(txGain)||!positive(power))return 0;
    const double wavelength=light/frequency;
    const double loss=c.systemLossDb+e.receiverExcessLossDb+(semi?e.transmitterExcessLossDb:e.receiverExcessLossDb);
    const double value=power*txGain*receiveGain*e.rcsM2*wavelength*wavelength*dwell/
        (kFourPiCubed*txRange*txRange*e.receiverRangeM*e.receiverRangeM*linear(loss)*
         boltzmann*c.temperatureK*linear(c.noiseFigureDb));
    return nonnegative(value)?value:std::numeric_limits<double>::quiet_NaN();
}
bool RadioReceiverV1::configure(const RadioReceiverConfigV1& c,std::string& error) {
    if(!validConfig(c)){error="invalid explicit pulse-domain RF receiver policy";return false;}
    rf::Pattern pattern(c.aperture,c.frequencyHz);
    if(!positive(pattern.beamwidthRad(false))||!positive(pattern.beamwidthRad(true))||
        pattern.beamwidthRad(false)>=pi/2||pattern.beamwidthRad(true)>=pi/2){error="invalid RF aperture pattern";return false;}
    config_=c;pattern_=std::move(pattern);patternFrequencyHz_=c.frequencyHz;reset();return true;
}
void RadioReceiverV1::reset() noexcept {
    lastTimeS_=-1;seeded_=false;cached_={};scratch_={};temporal_.reset();illuminationProgram_.reset();illuminationClock_.reset();
    firstIlluminationS_=lastIlluminationS_=-1;
    terminalShortPulse_=false;lastTerminalRangeTimeS_=-1;
}
void RadioReceiverV1::observeIlluminationV1(const RadioSceneFrameV1& scene) {
    if(!scene.illuminationAvailable) {
        temporal_.reset();illuminationProgram_.reset();illuminationClock_.reset();firstIlluminationS_=lastIlluminationS_=-1;return;
    }
    if(!validScene(scene,config_,true)||scene.timeS<lastIlluminationS_)return;
    bool changed=!illuminationProgram_||!illuminationClock_||!sameProgram(*illuminationProgram_,*scene.illuminationWaveform);
    if(!changed) {
        const auto& old=*illuminationClock_;const auto& current=*scene.illuminationClock;
        const double cycles=(current.epochS-old.epochS)/current.periodS;
        const double residual=current.epochS-old.epochS-std::round(cycles)*current.periodS;
        // Native Radar::step accepts/clamps equality within 1e-12 s. This
        // tolerance identifies the same scheduler phase; pulse endpoints
        // themselves still use exact causal inequalities in the cropper.
        changed=current.periodS!=old.periodS||std::abs(residual)>1e-12+
            32*std::numeric_limits<double>::epsilon()*std::max({1.,std::abs(current.epochS),std::abs(old.epochS)})||
            scene.timeS-lastIlluminationS_>config_.temporalMemoryS;
    }
    if(changed){temporal_.reset();firstIlluminationS_=scene.timeS;illuminationProgram_=scene.illuminationWaveform;}
    illuminationClock_=scene.illuminationClock;lastIlluminationS_=scene.timeS;
}
RadioReceiverResultV1 RadioReceiverV1::expose(const RadioSceneFrameV1& scene,V pointing,
    const std::array<V,3>& axes,std::uint64_t seed,bool semi) {
    const auto* res=exposeInPlace(scene,pointing,axes,seed,semi);
    return res?*res:RadioReceiverResultV1{};
}
const RadioReceiverResultV1* RadioReceiverV1::exposeInPlace(const RadioSceneFrameV1& scene,V pointing,
    const std::array<V,3>& axes,std::uint64_t seed,bool semi) {
    const auto& c=config_;
    if(!validConfig(c)||!validScene(scene,c,semi)||scene.timeS<lastTimeS_||!finite(pointing)||!positive(norm(pointing)))return nullptr;
    for(const auto axis:axes)if(!finite(axis)||std::abs(norm(axis)-1)>1e-6)return nullptr;
    if(std::abs(dot(axes[0],axes[1]))>1e-6||norm(subtract(cross(axes[0],axes[1]),axes[2]))>1e-6)return nullptr;
    if(scene.timeS==lastTimeS_)return &cached_;
    if(semi)observeIlluminationV1(scene);
    if(patternFrequencyHz_!=scene.frequencyHz){pattern_=rf::Pattern(c.aperture,scene.frequencyHz);patternFrequencyHz_=scene.frequencyHz;}
    std::optional<RadioPulseWindowV1> observed;
    if(semi&&scene.illuminationAvailable) {
        observed=radioPulseWindowV1(*scene.illuminationWaveform,*scene.illuminationClock,firstIlluminationS_,scene.timeS,c.observationWindowS);
        if(!observed)return nullptr;
        if(observed->waveform.intervals.empty()) {
            resetResultPreserveCapacity(scratch_);
            scratch_.valid=true;scratch_.semiActive=true;scratch_.timeS=scene.timeS;
            scratch_.pointing=pointing;scratch_.config=c;scratch_.waveform=observed->waveform;
            scratch_.observationStartTimeS=observed->observationStartTimeS;scratch_.observationEndTimeS=scene.timeS;
            lastTimeS_=scene.timeS;std::swap(cached_,scratch_);return &cached_;
        }
    }
    auto waveform=observed?observed->waveform:c.waveform;
    auto activeConfig=c;
    const double wavelength=light/scene.frequencyHz,ratio=wavelength/waveform.wavelengthM;
    waveform.wavelengthM=wavelength;waveform.rateResolutionMs*=ratio;
    for(auto& iv:waveform.intervals)iv.ambiguousRateMs=wavelength*iv.prfHz/2;
    // Monostatic active-radar terminal short-pulse waveform transition (Stimson /
    // Skolnik): driven strictly by the receiver's own prior measured range, never
    // target truth. Shortening pulse width reduces monostatic T/R transmit-blanking
    // blind range from ~750 m to ~25 m while conserving peak transmitter power
    // (average power scales proportionally to duty ratio).
    bool usingTerminalShortPulse=false;
    if(!semi&&!observed&&terminalShortPulse_&&!waveform.intervals.empty()) {
        double totalRaPulses=0,minPrf=waveform.intervals.front().prfHz;
        const double origDuty=waveform.intervals.front().pulseS*waveform.intervals.front().prfHz;
        for(const auto& iv:waveform.intervals) {
            totalRaPulses+=iv.ambiguousRangeM*static_cast<double>(iv.pulses);
            minPrf=std::min(minPrf,iv.prfHz);
        }
        const double termGateM=std::min(waveform.gateM,std::max(25.,std::ceil(totalRaPulses/90000.)));
        const double termDuty=(origDuty>0&&minPrf>0)?std::min(origDuty,std::max(1e-4,0.95*2.*termGateM*minPrf/light)):origDuty;
        if((termGateM<waveform.gateM||termDuty<origDuty*0.99)&&origDuty>0&&minPrf>0) {
            auto candidate=waveform;candidate.gateM=termGateM;
            bool ok=true;
            for(auto& iv:candidate.intervals) {
                iv.gates=std::max(1,static_cast<int>(std::floor(iv.ambiguousRangeM/termGateM)));
                iv.pulseS=termDuty/iv.prfHz;
                iv.blankedGates=std::min(iv.gates,static_cast<int>(std::ceil(light*iv.pulseS/(2.*termGateM))));
                if(iv.gates>2048||iv.blankedGates>iv.gates-8){ok=false;break;}
            }
            auto termProc=activeConfig.processing;
            termProc.rangeScaleM=std::min(termProc.rangeScaleM,6000.);
            if(ok&&validWaveform(candidate,termProc)) {
                waveform=std::move(candidate);
                activeConfig.transmitAveragePowerW=c.transmitAveragePowerW*(termDuty/origDuty);
                activeConfig.bandwidthHz=light/(2.*termGateM);
                activeConfig.processing=termProc;
                usingTerminalShortPulse=true;
            }
        }
    }
    // The physical short window may not contain M distinct transmitter PRFs.
    // Validate its cells with a feasible local count; M is enforced by the
    // measured temporal processor, never silently reduced for homing.
    auto shape=waveform;shape.m=std::min(shape.m,static_cast<int>(shape.intervals.size()));
    if(observed?!validObservedWaveform(shape,activeConfig.processing):!validWaveform(shape,activeConfig.processing))return nullptr;
    if(observed)waveform.m=c.waveform.m;
    // A passive bistatic SARH receiver has no local transmitter or T/R duplexer,
    // so the illuminator's monostatic transmit blanking does not gate its front end.
    const bool passiveBistatic=semi&&observed.has_value();
    if(passiveBistatic) {
        std::uint64_t passiveCells=0;
        for(auto& iv:waveform.intervals) {
            iv.blankedGates=0;
            passiveCells+=static_cast<std::uint64_t>(iv.gates)*static_cast<std::uint64_t>(iv.pulses);
        }
        if(passiveCells>131072)return nullptr;
    }
    const double dwell=durationS(waveform);const auto beam=beamFor(pointing,axes);
    const double bwAz=pattern_.beamwidthRad(false),bwEl=pattern_.beamwidthRad(true);
    if(bwAz>=pi/2||bwEl>=pi/2)return nullptr;
    const auto gain=[&](V direction){
        const double face[3]={dot(direction,c.aperture.electronic?axes[0]:beam.forward),
            dot(direction,c.aperture.electronic?axes[1]:beam.right),dot(direction,c.aperture.electronic?axes[2]:beam.down)};
        return pattern_.gain(face,c.aperture.electronic?dot(beam.forward,axes[1]):0,
            c.aperture.electronic?dot(beam.forward,axes[2]):0);
    };
    const double noiseFigureLin=linear(activeConfig.noiseFigureDb);
    const double energyFactor=(wavelength*wavelength*dwell)/(kFourPiCubed*boltzmann*activeConfig.temperatureK*noiseFigureLin);
    const auto fastEnergySnr=[&](const RadioEchoSceneV1& e,double receiveGain) noexcept -> double {
        if(!positive(receiveGain)||!positive(e.receiverRangeM)||!positive(e.rcsM2))return 0;
        const double txRange=semi?e.transmitterRangeM:e.receiverRangeM;
        const double txGain=semi?e.transmitterGainLinear:receiveGain;
        const double power=semi?e.transmitterPowerW:activeConfig.transmitAveragePowerW;
        if(!positive(txRange)||!positive(txGain)||!positive(power))return 0;
        const double loss=activeConfig.systemLossDb+e.receiverExcessLossDb+(semi?e.transmitterExcessLossDb:e.receiverExcessLossDb);
        const double value=power*txGain*receiveGain*e.rcsM2*energyFactor/
            (txRange*txRange*e.receiverRangeM*e.receiverRangeM*linear(loss));
        return nonnegative(value)?value:std::numeric_limits<double>::quiet_NaN();
    };
    thread_local std::vector<std::size_t> order;
    order.resize(scene.echoes.size());std::iota(order.begin(),order.end(),0);
    std::sort(order.begin(),order.end(),[&](auto a,auto b){return physicalKey(scene.echoes[a])<physicalKey(scene.echoes[b]);});
    thread_local std::vector<radar::signal::Echo> echoes;
    thread_local std::vector<std::size_t> original;
    echoes.clear();original.clear();
    if(!semi||scene.illuminationAvailable)for(const auto index:order) {
        const auto& source=scene.echoes[index];
        const double snr=fastEnergySnr(source,gain(source.direction));
        if(!std::isfinite(snr)||snr>1e25)return nullptr;
        if(!(snr>0))continue;
        radar::signal::Echo e;e.rangeM=source.delayRangeM;e.rangeRateMs=-source.dopplerHz*wavelength/2;e.snr=snr;
        e.fluctuation=static_cast<int>(source.fluctuation);
        const double forward=dot(source.direction,beam.forward),right=dot(source.direction,beam.right),down=dot(source.direction,beam.down);
        e.monopulseAz=c.monopulseSlope*std::atan2(right,forward)/bwAz;
        e.monopulseEl=c.monopulseSlope*std::atan2(-down,std::hypot(forward,right))/bwEl;
        e.truth=static_cast<std::uint32_t>(original.size()+1);echoes.push_back(e);original.push_back(index);
    }
    const auto clutterStarted=std::chrono::steady_clock::now();
    thread_local radar::signal::ClutterMap clutter;
    clutter.resize(waveform.intervals.size());
    const double actualBandwidth=(observed||usingTerminalShortPulse)?light/(2*waveform.gateM):c.bandwidthHz;
    const double thermalNoise=boltzmann*c.temperatureK*noiseFigureLin*actualBandwidth;
    // Aperture-weighted in-band noise jammer power (evaluated against the actual
    // steered antenna pattern) plus any direct external scene.interferencePowerW.
    double jammerPowerW=0;
    thread_local std::vector<std::size_t> jammerOrder;
    jammerOrder.resize(scene.jammers.size());
    std::iota(jammerOrder.begin(),jammerOrder.end(),0);
    std::sort(jammerOrder.begin(),jammerOrder.end(),[&](auto a,auto b){return jammerKey(scene.jammers[a])<jammerKey(scene.jammers[b]);});
    std::optional<std::size_t> bestHojIdx;
    double bestHojPowerW=0;
    const double hojConeCos=std::cos(std::max(bwAz,bwEl));
    for(const auto jIdx:jammerOrder) {
        const auto& j=scene.jammers[jIdx];
        if(!j.noiseJamming||!(j.incidentDensityWHz>0))continue;
        const double rxGainLin=gain(j.direction);
        if(!(rxGainLin>0)||!std::isfinite(rxGainLin))continue;
        const double pW=j.incidentDensityWHz*rxGainLin*actualBandwidth;
        if(!(pW>0)||!std::isfinite(pW))continue;
        jammerPowerW+=pW;
        if(dot(j.direction,beam.forward)>=hojConeCos&&pW>bestHojPowerW) {
            bestHojPowerW=pW;
            bestHojIdx=jIdx;
        }
    }
    const double totalInterferencePowerW=scene.interferencePowerW+jammerPowerW;
    const double jamRatio=totalInterferencePowerW/thermalNoise;
    for(std::size_t j=0;j<waveform.intervals.size();++j) {
        const auto& iv=waveform.intervals[j];const int rows=iv.gates-iv.blankedGates;
        auto& map=clutter[j];map.resize(static_cast<std::size_t>(rows)*static_cast<std::size_t>(iv.pulses));
        if(jamRatio==0.) {
            std::fill(map.begin(),map.end(),0.);
        } else {
            const double chips=iv.pulseS*light/(2*waveform.gateM),period=iv.ambiguousRangeM/waveform.gateM;
            for(int row=0;row<rows;++row) {
                const double value=iv.pulses*(passiveBistatic?1.:radar::signal::noiseShare(row+iv.blankedGates,chips,period))*jamRatio;
                std::fill_n(map.data()+static_cast<std::size_t>(row)*static_cast<std::size_t>(iv.pulses),iv.pulses,value);
            }
        }
    }
    thread_local std::vector<std::size_t> groundOrder;
    groundOrder.resize(scene.groundPatches.size());std::iota(groundOrder.begin(),groundOrder.end(),0);
    std::sort(groundOrder.begin(),groundOrder.end(),[&](auto a,auto b){return physicalKey(scene.groundPatches[a])<physicalKey(scene.groundPatches[b]);});
    thread_local std::vector<double> profile;
    if(!semi||scene.illuminationAvailable)for(const auto index:groundOrder) {
        const auto& patch=scene.groundPatches[index];
        const double snr=fastEnergySnr(patch,gain(patch.direction));
        if(!std::isfinite(snr)||snr>1e25)return nullptr;
        if(!(snr>1e-16))continue; // strictly below 1 ULP of thermal noise variance in binary64
        for(std::size_t j=0;j<waveform.intervals.size();++j) {
            const auto& iv=waveform.intervals[j];const int m=iv.pulses;
            const double range=std::fmod(patch.delayRangeM,iv.ambiguousRangeM)/waveform.gateM;
            const int first=static_cast<int>(std::floor(range));
            const double centre=(patch.dopplerHz/iv.prfHz-std::floor(patch.dopplerHz/iv.prfHz))*m;
            const double sigma=2*c.clutterRateSigmaMs/wavelength/iv.prfHz*m;
            profile.resize(static_cast<std::size_t>(m));
            double total=0;
            int activeLo=0,activeHi=m-1;
            if(sigma<m) {
                std::fill(profile.begin(),profile.end(),0.);
                const int images=static_cast<int>(std::ceil(8*sigma/m));
                const double denom=std::sqrt(2.)*sigma;
                const double invDenom=1.0/denom;
                // In binary64, std::erf(x) == +-1 identically for |x| >= 6.5, so erf(right) - erf(left) == 0 outside this band.
                const double halfSpan=6.5*denom;
                activeLo=m;activeHi=-1;
                for(int image=-images;image<=images;++image) {
                    const double shift=centre-static_cast<double>(image)*m;
                    const int kLo=std::max(0,static_cast<int>(std::floor(shift-halfSpan-0.5)));
                    const int kHi=std::min(m-1,static_cast<int>(std::ceil(shift+halfSpan+0.5)));
                    if(kLo>kHi)continue;
                    if(kLo<activeLo)activeLo=kLo;
                    if(kHi>activeHi)activeHi=kHi;
                    double prevErf=std::erf((kLo-.5-shift)*invDenom);
                    for(int k=kLo;k<=kHi;++k) {
                        const double curErf=std::erf((k+.5-shift)*invDenom);
                        profile[static_cast<std::size_t>(k)]+=.5*(curErf-prevErf);
                        prevErf=curErf;
                    }
                }
                for(int k=activeLo;k<=activeHi;++k) {
                    const double v=std::max(0.,profile[static_cast<std::size_t>(k)]);
                    profile[static_cast<std::size_t>(k)]=v;
                    total+=v;
                }
            } else {
                const double uniformFrac=1./m;
                std::fill(profile.begin(),profile.end(),uniformFrac);
                total=static_cast<double>(m)*uniformFrac;
            }
            if(!(total>0)||activeLo>activeHi)continue;
            const double invTotal=1./total;
            const double chips=iv.pulseS*light/(2*waveform.gateM),period=iv.ambiguousRangeM/waveform.gateM;
            if(passiveBistatic) {
                int gates[2]={first,first+1};double weights[2]={0.,0.};
                if(first>=0&&first<iv.gates)weights[0]=std::max(0.,1.-std::abs(static_cast<double>(first)-range));
                if(first+1>=0&&first+1<iv.gates)weights[1]=std::max(0.,1.-std::abs(static_cast<double>(first+1)-range));
                else if(first+1>=iv.gates&&iv.gates>0) {
                    gates[1]=0;weights[1]=std::max(0.,1.-std::abs(period-range));
                    if(gates[0]==0)weights[1]=0.;
                }
                for(int s=0;s<2;++s)if(weights[s]>0&&gates[s]>=0&&gates[s]<iv.gates) {
                    const double energyScale=snr*observed->energyFraction.at(j)*m*weights[s]*weights[s]*invTotal;
                    double* dst=clutter[j].data()+static_cast<std::size_t>(gates[s])*static_cast<std::size_t>(m);
                    for(int k=activeLo;k<=activeHi;++k)dst[k]+=energyScale*profile[static_cast<std::size_t>(k)];
                }
            } else {
                for(int gate=first;gate<=first+1;++gate)if(gate>=iv.blankedGates&&gate<iv.gates) {
                    const double response=radar::signal::gateResponse(range,gate,chips,period);
                    const double energyScale=(observed?snr*observed->energyFraction.at(j)*m*response*response:
                        snr/static_cast<double>(waveform.intervals.size())*m*response*response)*invTotal;
                    double* dst=clutter[j].data()+static_cast<std::size_t>(gate-iv.blankedGates)*static_cast<std::size_t>(m);
                    for(int k=activeLo;k<=activeHi;++k)dst[k]+=energyScale*profile[static_cast<std::size_t>(k)];
                }
            }
        }
    }
    auto settings=activeConfig.processing;
    settings.passiveBistatic=passiveBistatic;
    // A high-PRF receiver can coincide directly in its unambiguous Doppler
    // domain. With medium PRFs, use the actual measured path-delay cells to
    // resolve Doppler aliases; that delay is never a passive Cartesian range.
    const double rateSpan=2*std::max(std::abs(settings.minRateMs),std::abs(settings.maxRateMs));
    const auto& ambiguityProgram=observed?scene.illuminationWaveform->intervals:waveform.intervals;
    settings.velocityOnly=semi&&std::all_of(ambiguityProgram.begin(),ambiguityProgram.end(),
        [&](const auto& interval){return interval.ambiguousRateMs>=rateSpan;});
    settings.reportAmbiguities=true;
    settings.mainBeamRateMs=scene.mainBeamClutterRateMs.value_or(std::numeric_limits<double>::quiet_NaN());
    settings.altitudeM=scene.altitudeM.value_or(std::numeric_limits<double>::quiet_NaN());
    const auto streamBefore=stream_;const bool seededBefore=seeded_;
    if(!seeded_){stream_.reseed(seed^0x52465349474e414cull);seeded_=true;}
    resetResultPreserveCapacity(scratch_);
    auto& result=scratch_;
    result.valid=true;result.semiActive=semi;result.timeS=scene.timeS;
    result.totalInterferencePowerW=totalInterferencePowerW;
    result.pointing=pointing;result.waveform=waveform;
    result.config=activeConfig;result.config.bandwidthHz=actualBandwidth;
    result.observationStartTimeS=observed?observed->observationStartTimeS:scene.timeS-dwell;
    result.observationEndTimeS=scene.timeS;result.integratedTimeS=dwell;
    if(observed){result.programIntervals=observed->programIntervals;result.intervalStartTimeS=observed->startTimeS;
        result.intervalEndTimeS=observed->endTimeS;result.intervalEnergyFraction=observed->energyFraction;}
    result.stats.clutterS=std::chrono::duration<double>(std::chrono::steady_clock::now()-clutterStarted).count();
    auto tryEmitHomeOnJam=[&](bool reconstructNavigation) {
        // Passive monopulse Home-on-Jam (HOJ): only when coherent active/SARH
        // detections are absent (jammed out or illumination lost) and an in-beam
        // noise jammer exceeds +10 dB J/N above receiver thermal noise.
        if(!result.measurements.empty()||!bestHojIdx||!(bestHojPowerW>=10.*thermalNoise))return;
        const auto& j=scene.jammers[*bestHojIdx];
        const double otherNoise=thermalNoise+std::max(0.,totalInterferencePowerW-bestHojPowerW);
        const double btGain=std::sqrt(std::max(1.,actualBandwidth*dwell));
        const double hojSnr=std::min((bestHojPowerW/std::max(otherNoise,1e-30))*btGain,1e8);
        if(!(hojSnr>=10.)||!std::isfinite(hojSnr))return;
        const double forward=dot(j.direction,beam.forward),right=dot(j.direction,beam.right),down=dot(j.direction,beam.down);
        if(!(forward>0))return;
        const double azTrue=std::atan2(right,forward),elTrue=std::atan2(-down,std::hypot(forward,right));
        const double sigmaAz=std::hypot(bwAz/(c.monopulseSlope*std::sqrt(2*hojSnr)),0.02*bwAz);
        const double sigmaEl=std::hypot(bwEl/(c.monopulseSlope*std::sqrt(2*hojSnr)),0.02*bwEl);
        const double azMeas=std::clamp(azTrue+stream_.normal()*sigmaAz,-bwAz,bwAz);
        const double elMeas=std::clamp(elTrue+stream_.normal()*sigmaEl,-bwEl,bwEl);
        const auto physical=measuredBeamRay(beam,azMeas,elMeas);
        RadioMeasurementV1 m;
        if(reconstructNavigation&&scene.navigation&&scene.navigation->valid) {
            m.direction=navigationRay(physical,axes,*scene.navigation);
            m.navigationReconstructed=true;
        } else {
            m.direction=physical;
            m.navigationReconstructed=false;
        }
        m.signalToNoise=hojSnr;
        m.angularVarianceRad2=std::max(sigmaAz*sigmaAz,sigmaEl*sigmaEl);
        m.homeOnJam=true;
        if(*bestHojIdx<scene.refereeJammerAttributionIndices.size()) {
            m.refereeAttributionIndex=scene.refereeJammerAttributionIndices[*bestHojIdx];
        }
        result.measurements.push_back(m);
        result.homeOnJam=true;
    };
    if(observed) {
        radar::signal::DwellObservationV1 measured;
        measured.intervalEnergyFraction=observed->energyFraction;measured.intervalTimeS.assign(waveform.intervals.size(),scene.timeS);
        if(!radar::signal::dwellObservedV1(waveform,echoes,settings,stream_,&result.stats,&clutter,&result.spectrum,&result.cells,measured)) {
            stream_=streamBefore;seeded_=seededBefore;return nullptr;
        }
        const auto coincidenceStarted=std::chrono::steady_clock::now();
        std::vector<RadioTemporalSegmentV1> segments;
        for(std::size_t j=0;j<waveform.intervals.size();++j) {
            RadioTemporalSegmentV1 segment;segment.programInterval=observed->programIntervals.at(j);segment.timeS=scene.timeS;
            segment.waveform=waveform.intervals[j];segment.rateResolutionMs=wavelength*segment.waveform.prfHz/(2*segment.waveform.pulses);
            for(const auto& peak:measured.peaks)if(peak.interval==j&&positive(peak.snr)&&
                std::isfinite(peak.monopulseAz)&&std::isfinite(peak.monopulseEl)) {
                const double az=std::clamp(peak.monopulseAz/c.monopulseSlope,-1.,1.)*bwAz;
                const double el=std::clamp(peak.monopulseEl/c.monopulseSlope,-1.,1.)*bwEl;
                RadioTemporalPeakV1 p;p.foldedRangeM=peak.rangeM;p.foldedRateMs=peak.rateMs;p.snr=peak.snr;
                const auto physical=measuredBeamRay(beam,az,el);
                p.direction=navigationRay(physical,axes,*scene.navigation);
                p.angularVarianceRad2=std::max(bwAz*bwAz,bwEl*bwEl)/(2*c.monopulseSlope*c.monopulseSlope*peak.snr);
                if(peak.truth>0&&peak.truth<=original.size())p.refereeAttributionIndex=scene.refereeAttributionIndices[original[peak.truth-1]];
                segment.peaks.push_back(p);
            }
            segments.push_back(std::move(segment));
        }
        std::vector<RadioTemporalDetectionV1> detections;
        if(!temporal_.update(scene.timeS,c.temporalMemoryS,c.associationGateRad,static_cast<unsigned>(c.waveform.m),
            settings,waveform.gateM,segments,detections)){stream_=streamBefore;seeded_=seededBefore;return nullptr;}
        result.coincidenceFirstTimeS=scene.timeS;result.coincidenceLastTimeS=scene.timeS;
        for(const auto& detection:detections) {
            RadioMeasurementV1 m;m.direction=detection.direction;m.navigationReconstructed=true;
            m.signalToNoise=detection.snr;m.angularVarianceRad2=detection.angularVarianceRad2;
            m.refereeAttributionIndex=detection.refereeAttributionIndex;
            // Neither a measured bistatic path-delay alias nor its derivative
            // is a Cartesian passive range/range-rate channel.
            result.measurements.push_back(m);
            radar::signal::Hit hit;hit.snr=detection.snr;hit.intervals=static_cast<int>(detection.intervals);hit.hypotheses=detection.hypotheses;
            if(!hit.hypotheses.empty()){hit.rangeM=hit.hypotheses.front()[0];hit.rangeRateMs=hit.hypotheses.front()[1];}
            result.hits.push_back(std::move(hit));
            result.coincidenceFirstTimeS=std::min(result.coincidenceFirstTimeS,detection.firstObservationS);
            result.coincidenceIntervals=std::max(result.coincidenceIntervals,detection.intervals);
        }
        tryEmitHomeOnJam(true);
        result.stats.processS+=std::chrono::duration<double>(std::chrono::steady_clock::now()-coincidenceStarted).count();
        result.stats.hits=result.hits.size();lastTimeS_=scene.timeS;std::swap(cached_,scratch_);return &cached_;
    }
    result.hits=radar::signal::dwellWithDiagnosticsV1(waveform,echoes,settings,stream_,&result.stats,&clutter,&result.spectrum,&result.cells);
    for(const auto& hit:result.hits) {
        if(!positive(hit.snr)||!std::isfinite(hit.monopulseAz)||!std::isfinite(hit.monopulseEl))continue;
        const double az=std::clamp(hit.monopulseAz/c.monopulseSlope,-1.,1.)*bwAz;
        const double el=std::clamp(hit.monopulseEl/c.monopulseSlope,-1.,1.)*bwEl;
        RadioMeasurementV1 measurement;measurement.direction=measuredBeamRay(beam,az,el);
        measurement.signalToNoise=hit.snr;
        measurement.angularVarianceRad2=std::max(bwAz*bwAz,bwEl*bwEl)/(2*c.monopulseSlope*c.monopulseSlope*hit.snr);
        if(!semi&&hit.hypotheses.size()<=1){measurement.rangeM=hit.rangeM;measurement.rangeRateMs=hit.rangeRateMs;}
        if(hit.truth>0&&hit.truth<=original.size())measurement.refereeAttributionIndex=scene.refereeAttributionIndices[original[hit.truth-1]];
        result.measurements.push_back(measurement);
    }
    tryEmitHomeOnJam(false);
    // Update monostatic terminal short-pulse state strictly from receiver-measured
    // range detections (never from scene truth).
    if(!semi) {
        double minMeasuredRangeM=std::numeric_limits<double>::infinity();
        for(const auto& m:result.measurements) {
            if(!m.homeOnJam&&m.rangeM&&positive(*m.rangeM))minMeasuredRangeM=std::min(minMeasuredRangeM,*m.rangeM);
        }
        if(std::isfinite(minMeasuredRangeM)) {
            if(minMeasuredRangeM<2500.) {
                terminalShortPulse_=true;lastTerminalRangeTimeS_=scene.timeS;
            } else if(minMeasuredRangeM>3200.) {
                terminalShortPulse_=false;lastTerminalRangeTimeS_=-1;
            } else if(terminalShortPulse_) {
                lastTerminalRangeTimeS_=scene.timeS;
            }
        } else if(terminalShortPulse_&&lastTerminalRangeTimeS_>=0&&
                  scene.timeS-lastTerminalRangeTimeS_>std::max(c.temporalMemoryS,0.5)) {
            terminalShortPulse_=false;lastTerminalRangeTimeS_=-1;
        }
    }
    lastTimeS_=scene.timeS;std::swap(cached_,scratch_);return &cached_;
}
} // namespace fsim::ms::components
