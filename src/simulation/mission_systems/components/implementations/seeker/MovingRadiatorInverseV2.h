#pragma once
#include "ThermalReticleReceiverV1.h"
#include <functional>
#include <memory>
#include <unordered_map>

namespace fsim::ms::components::moving_radiator_v2 {
struct WorkerPool;
struct OpticsCache;
/// Per-call immutable memo of projected ground null waveforms already computed
/// by fitHorizon() for the exact same (policy, pointing, up). Borrowed only
/// during the synchronous infer() call; zero state is retained.
struct ProjectedNullMemoV5 {
    unsigned count=0;
    std::vector<double> waves;
    std::vector<double> dotUnif;
    std::vector<double> dotTran;
    std::unordered_map<std::uint64_t,std::size_t> index;
};
using V=weapon::V3;
using Shape=std::array<double,7>; ///< xFirst,yFirst,xLast,yLast,width,height,cutoff.
struct RayPath {
    V readDirection{},readDerivative{};
    bool stationary=false,domainBoundary=false;
    unsigned branch=0;
    double endpointRoundoffRad=0; ///< Certified endpoint reconstruction arithmetic radius.
};
/// Independent analytic seam: times are relative to the read epoch.
/// Only physically canonical, finite, renderer-admitted rates are returned.
std::optional<RayPath> endpointPath(V first,V last,double firstRelativeReadS,
    double lastRelativeReadS,double integrationTimeS,unsigned branch) noexcept;
V directionAt(const RayPath&,double relativeReadS) noexcept;
V derivativeAt(const RayPath&,double relativeReadS) noexcept;

/// Borrowed only for this synchronous pure inverse call. No state is retained.
struct Optics {
    const ThermalReticleConfigV1& policy;
    const std::vector<double>& weights;
    const std::vector<double>& timeWeights;
    const std::vector<double>& solidAngles;
    const std::vector<double>& flat;
    const std::vector<std::vector<double>>& nuisance;
    std::function<std::vector<double>(const std::array<double,4>&)> staticSourceRaw;
    WorkerPool* workerPool=nullptr;
    std::shared_ptr<const OpticsCache> opticsCache{};
    std::function<bool(V pointing,V up,double cutoff,std::vector<double>& scratchMixed,std::vector<double>& outRawWave)> fastGroundRawWave{};
    const std::vector<double>* projWeightedWeights=nullptr;
    const std::vector<double>* projSymWeightedWeights=nullptr;
    std::function<bool(V pointing,V up,double cutoff,std::vector<double>& scratchMixed,double* outWave,double& outDotUnif,double& outDotTran)> fastGroundProjectedNull{};
    std::function<bool(V pointing,V up,double low,double high,std::vector<double>& outWaves,std::vector<double>& outDotUnif,std::vector<double>& outDotTran,std::vector<unsigned char>& outOk)> fastCoarseNullTable{};
    const ProjectedNullMemoV5* nullMemo=nullptr;
};
/// Reusable per-receiver worker pool and immutable per-optics V5 sparse/row cache.
std::shared_ptr<WorkerPool> makeWorkerPoolV5();
void runWorkerPoolV5(WorkerPool& pool,unsigned workers,void (*fn)(const void*,unsigned),const void* context);
std::shared_ptr<const OpticsCache> makeOpticsCacheV5(const Optics&);
/// Pure numeric calibration of the production fixed-mode certificate. All
/// error radii and the native-score-derived allowed norm are caller bounds.
/// False means uncertain/not refused and requires the full native likelihood.
bool subsetCertificateArithmeticV2() noexcept;
bool certifiedSubsetRefusalV2(const std::vector<double>& target,
    const std::array<std::vector<double>,2>& columns,double targetError,
    const std::array<double,2>& columnErrors,double allowedResidualNorm);
void infer(const Optics&,ThermalReticleResultV1&,V pointing,V up,ThermalReticleMovingDiagnostic*);
void infer(const Optics&,ThermalReticleResultV1&,V pointing,V up,ThermalReticleMovingDiagnostic*,
    const ThermalReticleMeasuredPrior* prior);
std::optional<std::array<std::vector<double>,2>> calibrateBasis(const Optics&,
    const ThermalReticleResultV1&,V pointing,V up,const Shape&,unsigned branch);
/// Explicit V4 continuous numerical operator; retained calibration stays V2 exact.
std::optional<std::array<std::vector<double>,2>> calibrateBasisV4(const Optics&,
    const ThermalReticleResultV1&,V pointing,V up,const Shape&,unsigned branch);
/// Explicit version5 fast arithmetic; the V2/V4 calibration operators stay retained.
std::optional<std::array<std::vector<double>,2>> calibrateBasisV5(const Optics&,
    const ThermalReticleResultV1&,V pointing,V up,const Shape&,unsigned branch);
}
