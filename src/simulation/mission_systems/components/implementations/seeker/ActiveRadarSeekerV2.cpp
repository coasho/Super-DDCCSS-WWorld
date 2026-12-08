#include "ActiveRadarSeekerV2.h"
#include <algorithm>
#include <cmath>
#include <limits>
namespace fsim::ms::components {
using namespace measured;
ActiveRadarSeekerV2::ActiveRadarSeekerV2(weapon::Spec s,std::optional<weapon::Observation> initial)
    :MeasuredSeekerV2(std::move(s)) {
    if(initial&&finite(initial->position)&&finite(initial->velocity))
        estimate_=LauncherEstimateV2{initial->position,initial->velocity,0};
}
void ActiveRadarSeekerV2::resetTracking() noexcept {
    MeasuredSeekerV2::resetTracking();
    active_=false;initialEpoch_=true;estimate_.reset();
}
ActiveRadarSeekerV2::PhasePreviewV1 ActiveRadarSeekerV2::previewPhaseV1(const SeekerFrameV2& f) const {
    auto estimate=estimate_;
    if(estimate&&initialEpoch_)estimate->sampleTimeS=f.timeS-f.ageS;
    if(spec_.launcherUpdates&&f.supported&&f.launcherEstimate) {
        const auto& e=*f.launcherEstimate;
        if(!std::isfinite(e.sampleTimeS)||e.sampleTimeS>f.timeS||!finite(e.position)||!finite(e.velocity))return {};
        if(!estimate||e.sampleTimeS>=estimate->sampleTimeS)estimate=e;
    }
    std::optional<LauncherEstimateV2> prediction=estimate;
    if(prediction) {
        prediction->position=add(prediction->position,scale(prediction->velocity,f.timeS-prediction->sampleTimeS));
        prediction->sampleTimeS=f.timeS;
        if(!finite(prediction->position))return {};
    }
    const auto activationRange=spec_.acquireM*spec_.activationRatio;
    if(!std::isfinite(activationRange))return {};
    const auto range=prediction?norm(subtract(prediction->position,f.position)):0;
    if(!std::isfinite(range))return {};
    const bool active=active_||!prediction||range<=activationRange;
    return {true,active,range,activationRange,estimate,prediction};
}
SeekerResultV2 ActiveRadarSeekerV2::sample(const SeekerFrameV2& f) {
    const auto admission=admit(f);
    if(admission==Admission::Repeated)return cached_;
    if(admission==Admission::Invalid)return {};
    const auto phase=previewPhaseV1(f);if(!phase.valid)return {};
    const auto& estimate=phase.estimate;const auto& prediction=phase.prediction;
    const auto range=phase.rangeM,activationRange=phase.activationRangeM;const bool active=phase.active;
    auto candidates=active?eligible(f):std::vector<std::size_t>{};
    auto selected=nearest(f,candidates);
    if(selected&&track_&&cached_.tracking&&(track_->rangeRateMs||track_->rangeM)) {
        const auto cue=reference(f);
        const double dt=std::max(0.0,f.timeS-track_->sampleTimeS);
        const double ccmScale=std::max(0.5,config().decoyResistance/1.6);
        const double angGate=std::max(1e-4,std::acos(std::clamp(config().associationCosine,-1.0,1.0)));
        const double velScale=std::max(15.0,6.0*config().engineering.rangeRateNoiseMs+100.0*dt)/ccmScale;
        const double rangeScale=std::max(30.0,6.0*config().engineering.rangeNoiseM+80.0*dt)/ccmScale;
        std::vector<std::size_t> gated;
        bool hasKinematic=false;
        for(auto i:candidates) {
            if(dot(cue,unit(f.samples[i].direction))>=config().associationCosine) {
                gated.push_back(i);
                if((track_->rangeRateMs&&f.samples[i].rangeRateMs)||(track_->rangeM&&f.samples[i].rangeM))
                    hasKinematic=true;
            }
        }
        if(hasKinematic&&gated.size()>1) {
            double bestCost=std::numeric_limits<double>::infinity();
            double bestAlign=-2.0;
            for(auto i:gated) {
                const auto& s=f.samples[i];
                const double alignment=dot(cue,unit(s.direction));
                const double angErr=std::acos(std::clamp(alignment,-1.0,1.0))/angGate;
                double dopplerErr=0.0,rangeErr=0.0;
                if(track_->rangeRateMs&&s.rangeRateMs)
                    dopplerErr=std::abs(*s.rangeRateMs-*track_->rangeRateMs)/velScale;
                if(track_->rangeM&&s.rangeM) {
                    const double predR=*track_->rangeM+track_->rangeRateMs.value_or(0.0)*dt;
                    rangeErr=std::abs(*s.rangeM-predR)/rangeScale;
                }
                const double cost=angErr+2.5*dopplerErr+1.5*rangeErr;
                if(cost<bestCost||(cost==bestCost&&alignment>bestAlign)) {
                    selected=i;bestCost=cost;bestAlign=alignment;
                }
            }
        }
    }
    if(prediction&&(!track_||!cached_.tracking)&&active) {
        const auto rel=subtract(prediction->position,f.position);
        const double predRange=norm(rel);
        const auto cue=unit(rel);
        const auto boresight=unit(f.boresight);
        const bool cueAhead=predRange>1e-3&&dot(cue,boresight)>=std::cos(config().gimbalRad);
        if(cueAhead) {
            selected.reset();
            const double coastS=estimate?std::max(0.0,f.timeS-estimate->sampleTimeS):0.0;
            const double effCueRad=std::min(config().gimbalRad,
                std::max(spec_.cueRad,spec_.cueRad+std::atan2(220.0*coastS,std::max(predRange,1.0))));
            const double minCos=std::cos(effCueRad);
            const double rangeTol=std::max(4500.0,0.35*predRange+320.0*coastS);
            double bestCost=std::numeric_limits<double>::infinity();
            double bestAlign=-2.0;
            for(auto i:candidates) {
                const auto& s=f.samples[i];
                const double alignment=dot(cue,unit(s.direction));
                if(alignment<minCos)continue;
                double rangeErr=0.0;
                if(s.rangeM&&!s.homeOnJam) {
                    const double dr=std::abs(*s.rangeM-predRange);
                    if(dr>rangeTol)continue;
                    rangeErr=dr/rangeTol;
                }
                const double angErr=std::acos(std::clamp(alignment,-1.0,1.0))/std::max(effCueRad,1e-4);
                const double cost=angErr+0.6*rangeErr;
                if(cost<bestCost||(cost==bestCost&&alignment>bestAlign)) {
                    selected=i;bestCost=cost;bestAlign=alignment;
                }
            }
        }
    }
    auto result=finish(f,selected);if(!result.valid)return {};
    active_=active;estimate_=estimate;initialEpoch_=false;
    result.active=active;
    if(spec_.inertialMidcourse)result.midcourseEstimate=prediction;
    if(active)result.timeToActiveS=0;
    else if(prediction&&range>0) {
        const auto closing=-dot(subtract(prediction->velocity,f.velocity),unit(subtract(prediction->position,f.position)));
        if(closing>0&&std::isfinite(closing))result.timeToActiveS=std::max(0.,range-activationRange)/closing;
    }
    cached_=result;return result;
}
}
