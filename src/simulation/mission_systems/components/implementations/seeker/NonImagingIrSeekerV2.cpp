#include "NonImagingIrSeekerV2.h"
#include <algorithm>
#include <cmath>
namespace fsim::ms::components {
using namespace measured;
NonImagingIrSeekerV2::NonImagingIrSeekerV2(weapon::Spec s):MeasuredSeekerV2(std::move(s)) {}
void NonImagingIrSeekerV2::seedTrack(const SeekerTrackV2& t) {
    if(trackedSignalId_!=t.localId) {trackedSignal_.reset();trackedSignalId_=t.localId;}
    MeasuredSeekerV2::seedTrack(t);
}
void NonImagingIrSeekerV2::resetTracking() noexcept {
    MeasuredSeekerV2::resetTracking();
    trackedSignal_.reset();trackedSignalId_=0;
}
SeekerResultV2 NonImagingIrSeekerV2::sample(const SeekerFrameV2& raw) {
    const auto admission=admit(raw);
    if(admission==Admission::Repeated)return cached_;
    if(admission==Admission::Invalid)return {};
    if(!track_||!cached_.tracking) {trackedSignal_.reset();trackedSignalId_=0;}
    auto f=raw;
    for(auto& s:f.samples) {s.rangeM.reset();s.rangeRateMs.reset();s.imageExtent.reset();}
    const auto candidates=eligible(f);const auto anchor=nearest(f,candidates);
    if(!anchor) {
        trackedSignal_.reset();trackedSignalId_=0;
        return finish(f,std::nullopt);
    }
    const auto direction=unit(f.samples[*anchor].direction);
    const double resistance=std::max(1.0,config().decoyResistance);
    const bool applySurgeCcm=track_&&cached_.tracking&&trackedSignal_&&*trackedSignal_>0.0&&resistance>1.0;
    const double surgeFloor=applySurgeCcm?2.0*(*trackedSignal_):0.0;
    const double surgeDiv=applySurgeCcm?std::pow(resistance,1.5):1.0;
    const auto effectiveWeight=[&](double sig) noexcept -> double {
        if(applySurgeCcm&&sig>surgeFloor) {
            return (*trackedSignal_)*(1.0+(sig/(*trackedSignal_)-1.0)/surgeDiv);
        }
        return sig;
    };
    double maximum=0;
    for(auto i:candidates)if(dot(direction,unit(f.samples[i].direction))>=config().associationCosine)
        maximum=std::max(maximum,effectiveWeight(f.samples[i].signal));
    V sum{};auto dominant=*anchor;double bestWeight=effectiveWeight(f.samples[dominant].signal);
    for(auto i:candidates)if(dot(direction,unit(f.samples[i].direction))>=config().associationCosine) {
        const double w=effectiveWeight(f.samples[i].signal);
        sum=add(sum,scale(unit(f.samples[i].direction),w/maximum));
        if(w>bestWeight) {dominant=i;bestWeight=w;}
    }
    // Reduced-order unresolved angular cell with rise-rate surge IRCCM compression.
    // Referee attribution never drives this ray.
    auto result=finish(f,dominant,sum);
    if(result.valid&&result.tracking&&result.track) {
        const double anchorSig=f.samples[*anchor].signal;
        if(std::isfinite(anchorSig)&&anchorSig>0.0) {
            if(!trackedSignal_||trackedSignalId_!=result.track->localId) {
                trackedSignal_=anchorSig;trackedSignalId_=result.track->localId;
            } else if(anchorSig<=2.0*(*trackedSignal_)) {
                trackedSignal_=0.7*(*trackedSignal_)+0.3*anchorSig;
            }
        }
    } else if(!result.tracking) {
        trackedSignal_.reset();trackedSignalId_=0;
    }
    return result;
}
}
