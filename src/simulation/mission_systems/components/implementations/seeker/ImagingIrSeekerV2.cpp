#include "ImagingIrSeekerV2.h"
#include <algorithm>
#include <cmath>
#include <limits>
namespace fsim::ms::components {
using namespace measured;
ImagingIrSeekerV2::ImagingIrSeekerV2(weapon::Spec s):MeasuredSeekerV2(std::move(s)) {}
void ImagingIrSeekerV2::seedTrack(const SeekerTrackV2& t) {
    if(trackedSignalId_!=t.localId) {trackedSignal_.reset();trackedSignalId_=t.localId;}
    MeasuredSeekerV2::seedTrack(t);
}
void ImagingIrSeekerV2::resetTracking() noexcept {
    MeasuredSeekerV2::resetTracking();
    trackedSignal_.reset();trackedSignalId_=0;
}
SeekerResultV2 ImagingIrSeekerV2::sample(const SeekerFrameV2& raw) {
    const auto admission=admit(raw);
    if(admission==Admission::Repeated)return cached_;
    if(admission==Admission::Invalid)return {};
    if(!track_||!cached_.tracking) {trackedSignal_.reset();trackedSignalId_=0;}
    auto f=raw;for(auto& s:f.samples) {s.rangeM.reset();s.rangeRateMs.reset();}
    const auto candidates=eligible(f);auto chosen=nearest(f,candidates);
    bool spatial=chosen&&f.samples[*chosen].imageExtent.has_value();
    std::vector<std::size_t> gated;
    const auto cue=reference(f);
    for(auto i:candidates)if(dot(cue,unit(f.samples[i].direction))>=config().associationCosine) {
        gated.push_back(i);spatial=spatial&&f.samples[i].imageExtent.has_value();
    }
    if(chosen&&spatial&&track_&&cached_.tracking&&track_->imageExtent&&!gated.empty()) {
        const auto old=*track_->imageExtent;
        const auto oldWidth=old.widthRad/std::hypot(old.widthRad,old.heightRad);
        const double oldArea=std::max(1e-12,old.widthRad*old.heightRad);
        const double resistance=std::max(1.0,config().decoyResistance);
        double residual=std::numeric_limits<double>::infinity(),angular=-2;
        for(auto i:gated) {
            const auto& sample=f.samples[i];
            const auto e=*sample.imageExtent;
            const double aspectErr=std::abs(e.widthRad/std::hypot(e.widthRad,e.heightRad)-oldWidth);
            const double area=std::max(1e-12,e.widthRad*e.heightRad);
            const double areaErr=std::abs(std::log(area/oldArea));
            // Measured-only compact high-surface-brightness flare rejection (IRCM):
            // a pyrotechnic decoy shrinks angular area abruptly while spiking
            // radiance per steradian above the tracked airframe's continuity envelope.
            double sbPenalty=0.0;
            if(trackedSignal_&&*trackedSignal_>0.0&&area<0.5*oldArea) {
                const double sbRatio=(sample.signal/area)/(*trackedSignal_/oldArea);
                if(std::isfinite(sbRatio)&&sbRatio>resistance)
                    sbPenalty=0.5*std::log(sbRatio)*std::clamp(resistance/1.6,0.5,3.0);
            }
            const double error=2.0*aspectErr+0.65*areaErr+sbPenalty;
            const auto alignment=dot(cue,unit(sample.direction));
            if(error<residual||(error==residual&&alignment>angular)) {
                chosen=i;residual=error;angular=alignment;
            }
        }
    }
    auto result=finish(f,chosen);
    if(!result.valid)return {};
    if(result.tracking&&result.track&&chosen) {
        const double sig=f.samples[*chosen].signal;
        if(std::isfinite(sig)&&sig>0.0) {
            if(!trackedSignal_||trackedSignalId_!=result.track->localId) {
                trackedSignal_=sig;trackedSignalId_=result.track->localId;
            } else {
                const double capped=std::min(sig,2.0*(*trackedSignal_));
                trackedSignal_=0.7*(*trackedSignal_)+0.3*capped;
            }
        }
    } else if(!result.tracking) {
        trackedSignal_.reset();trackedSignalId_=0;
    }
    // Measured spatial/extent + radiometric continuity classification (no semantic decoy flags).
    // Missing competing extent data never becomes evidence of a flare.
    result.spatialFeaturesAvailable=spatial;cached_=result;return result;
}
}
