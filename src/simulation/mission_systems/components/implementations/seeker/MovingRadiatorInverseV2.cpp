#include "MovingRadiatorInverseV2.h"
#include "simulation/mission_systems/components/support/SourceWaveSumV5.h"
#include "simulation/mission_systems/components/support/MovingConicMomentsV4.h"
#include "simulation/mission_systems/components/support/MeasuredSeekerV2.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <chrono>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cfenv>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <system_error>
#include <exception>
#include <unordered_map>
#include <unordered_set>
#include <deque>
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
#include <xmmintrin.h>
#endif
#if (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__)
#include <immintrin.h>
#define FSIM_MOVING_INV_HAS_AVX2 1
#else
#define FSIM_MOVING_INV_HAS_AVX2 0
#endif

namespace fsim::ms::components::moving_radiator_v2 {
namespace {
using namespace measured;

inline bool movingInvHasAvx2() noexcept {
#if FSIM_MOVING_INV_HAS_AVX2
    static const bool supported=__builtin_cpu_supports("avx2");
    return supported;
#else
    return false;
#endif
}

#if FSIM_MOVING_INV_HAS_AVX2
__attribute__((target("avx2")))
void accumulateSparseDiffAvx2(double& value,const double* __restrict fullPtr,const double* __restrict occPtr,
    const std::uint16_t* __restrict pixPtr,const double* __restrict solPtr,const double* __restrict wgtPtr,
    std::size_t beginIdx,std::size_t endIdx,double pixelArea,double invExposure) noexcept {
    const __m256d vZero=_mm256_setzero_pd();
    const __m256d vArea=_mm256_set1_pd(pixelArea);
    const __m256d vInv=_mm256_set1_pd(invExposure);
    std::size_t idx=beginIdx;
    for(;idx+8u<=endIdx;idx+=8u) {
        const unsigned p0=pixPtr[idx],p1=pixPtr[idx+1],p2=pixPtr[idx+2],p3=pixPtr[idx+3];
        const unsigned p4=pixPtr[idx+4],p5=pixPtr[idx+5],p6=pixPtr[idx+6],p7=pixPtr[idx+7];
        const __m256d fA=_mm256_sub_pd(
            _mm256_set_pd(fullPtr[p3],fullPtr[p2],fullPtr[p1],fullPtr[p0]),
            _mm256_set_pd(occPtr[p3],occPtr[p2],occPtr[p1],occPtr[p0]));
        const __m256d fB=_mm256_sub_pd(
            _mm256_set_pd(fullPtr[p7],fullPtr[p6],fullPtr[p5],fullPtr[p4]),
            _mm256_set_pd(occPtr[p7],occPtr[p6],occPtr[p5],occPtr[p4]));
        const int mA=_mm256_movemask_pd(_mm256_cmp_pd(fA,vZero,_CMP_NEQ_OQ));
        const int mB=_mm256_movemask_pd(_mm256_cmp_pd(fB,vZero,_CMP_NEQ_OQ));
        if((mA|mB)==0)continue;
        if(mA!=0) {
            const __m256d tA=_mm256_mul_pd(_mm256_div_pd(_mm256_mul_pd(_mm256_mul_pd(fA,_mm256_loadu_pd(solPtr+idx)),_mm256_loadu_pd(wgtPtr+idx)),vArea),vInv);
            alignas(32) double outA[4];
            _mm256_store_pd(outA,tA);
            if(mA&1)value+=outA[0];
            if(mA&2)value+=outA[1];
            if(mA&4)value+=outA[2];
            if(mA&8)value+=outA[3];
        }
        if(mB!=0) {
            const __m256d tB=_mm256_mul_pd(_mm256_div_pd(_mm256_mul_pd(_mm256_mul_pd(fB,_mm256_loadu_pd(solPtr+idx+4)),_mm256_loadu_pd(wgtPtr+idx+4)),vArea),vInv);
            alignas(32) double outB[4];
            _mm256_store_pd(outB,tB);
            if(mB&1)value+=outB[0];
            if(mB&2)value+=outB[1];
            if(mB&4)value+=outB[2];
            if(mB&8)value+=outB[3];
        }
    }
    for(;idx<endIdx;++idx) {
        const auto pix=pixPtr[idx];
        const double field=fullPtr[pix]-occPtr[pix];
        if(field==0.0)continue;
        value+=field*solPtr[idx]*wgtPtr[idx]/pixelArea*invExposure;
    }
}
#endif

inline void accumulateSparseDiffV5(double& value,const double* fullPtr,const double* occPtr,
    const std::uint16_t* pixPtr,const double* solPtr,const double* wgtPtr,
    std::size_t beginIdx,std::size_t endIdx,double pixelArea,double invExposure) noexcept {
#if FSIM_MOVING_INV_HAS_AVX2
    if(movingInvHasAvx2()) {
        accumulateSparseDiffAvx2(value,fullPtr,occPtr,pixPtr,solPtr,wgtPtr,beginIdx,endIdx,pixelArea,invExposure);
        return;
    }
#endif
    for(std::size_t idx=beginIdx;idx<endIdx;++idx) {
        const auto pix=pixPtr[idx];
        const double field=fullPtr[pix]-occPtr[pix];
        if(field==0.0)continue;
        value+=field*solPtr[idx]*wgtPtr[idx]/pixelArea*invExposure;
    }
}

#if FSIM_MOVING_INV_HAS_AVX2
__attribute__((target("avx2")))
void waveAddExactAvx2(double* __restrict dst,const double* __restrict src,unsigned count) noexcept {
    unsigned j=0;
    for(;j+16u<=count;j+=16u) {
        _mm256_storeu_pd(dst+j,   _mm256_add_pd(_mm256_loadu_pd(dst+j),   _mm256_loadu_pd(src+j)));
        _mm256_storeu_pd(dst+j+4, _mm256_add_pd(_mm256_loadu_pd(dst+j+4), _mm256_loadu_pd(src+j+4)));
        _mm256_storeu_pd(dst+j+8, _mm256_add_pd(_mm256_loadu_pd(dst+j+8), _mm256_loadu_pd(src+j+8)));
        _mm256_storeu_pd(dst+j+12,_mm256_add_pd(_mm256_loadu_pd(dst+j+12),_mm256_loadu_pd(src+j+12)));
    }
    for(;j+4u<=count;j+=4u)
        _mm256_storeu_pd(dst+j,_mm256_add_pd(_mm256_loadu_pd(dst+j),_mm256_loadu_pd(src+j)));
    for(;j<count;++j)dst[j]+=src[j];
}
__attribute__((target("avx2")))
void waveScaledAddExactAvx2(double* __restrict dst,const double* __restrict src,double scale,unsigned count) noexcept {
    const __m256d vs=_mm256_set1_pd(scale);
    unsigned j=0;
    for(;j+16u<=count;j+=16u) {
        _mm256_storeu_pd(dst+j,   _mm256_add_pd(_mm256_loadu_pd(dst+j),   _mm256_mul_pd(vs,_mm256_loadu_pd(src+j))));
        _mm256_storeu_pd(dst+j+4, _mm256_add_pd(_mm256_loadu_pd(dst+j+4), _mm256_mul_pd(vs,_mm256_loadu_pd(src+j+4))));
        _mm256_storeu_pd(dst+j+8, _mm256_add_pd(_mm256_loadu_pd(dst+j+8), _mm256_mul_pd(vs,_mm256_loadu_pd(src+j+8))));
        _mm256_storeu_pd(dst+j+12,_mm256_add_pd(_mm256_loadu_pd(dst+j+12),_mm256_mul_pd(vs,_mm256_loadu_pd(src+j+12))));
    }
    for(;j+4u<=count;j+=4u)
        _mm256_storeu_pd(dst+j,_mm256_add_pd(_mm256_loadu_pd(dst+j),_mm256_mul_pd(vs,_mm256_loadu_pd(src+j))));
    for(;j<count;++j)dst[j]+=scale*src[j];
}
#endif

#if FSIM_MOVING_INV_HAS_AVX2
__attribute__((target("avx2,fma")))
double dotAvx2FmaV5(const double* __restrict a,const double* __restrict b,unsigned count) noexcept {
    __m256d s0=_mm256_setzero_pd(),s1=_mm256_setzero_pd();
    unsigned i=0;
    for(;i+8u<=count;i+=8u) {
        s0=_mm256_fmadd_pd(_mm256_loadu_pd(a+i),_mm256_loadu_pd(b+i),s0);
        s1=_mm256_fmadd_pd(_mm256_loadu_pd(a+i+4),_mm256_loadu_pd(b+i+4),s1);
    }
    for(;i+4u<=count;i+=4u)
        s0=_mm256_fmadd_pd(_mm256_loadu_pd(a+i),_mm256_loadu_pd(b+i),s0);
    s0=_mm256_add_pd(s0,s1);
    alignas(32) double tmp[4];
    _mm256_store_pd(tmp,s0);
    double sum=(tmp[0]+tmp[1])+(tmp[2]+tmp[3]);
    for(;i<count;++i)sum+=a[i]*b[i];
    return sum;
}
#endif
#if FSIM_MOVING_INV_HAS_AVX2
__attribute__((target("avx2")))
void waveAddDiffExactAvx2(double* __restrict dst,const double* __restrict hi,const double* __restrict lo,unsigned count) noexcept {
    unsigned j=0;
    for(;j+16u<=count;j+=16u) {
        _mm256_storeu_pd(dst+j,   _mm256_add_pd(_mm256_loadu_pd(dst+j),   _mm256_sub_pd(_mm256_loadu_pd(hi+j),   _mm256_loadu_pd(lo+j))));
        _mm256_storeu_pd(dst+j+4, _mm256_add_pd(_mm256_loadu_pd(dst+j+4), _mm256_sub_pd(_mm256_loadu_pd(hi+j+4), _mm256_loadu_pd(lo+j+4))));
        _mm256_storeu_pd(dst+j+8, _mm256_add_pd(_mm256_loadu_pd(dst+j+8), _mm256_sub_pd(_mm256_loadu_pd(hi+j+8), _mm256_loadu_pd(lo+j+8))));
        _mm256_storeu_pd(dst+j+12,_mm256_add_pd(_mm256_loadu_pd(dst+j+12),_mm256_sub_pd(_mm256_loadu_pd(hi+j+12),_mm256_loadu_pd(lo+j+12))));
    }
    for(;j+4u<=count;j+=4u)
        _mm256_storeu_pd(dst+j,_mm256_add_pd(_mm256_loadu_pd(dst+j),_mm256_sub_pd(_mm256_loadu_pd(hi+j),_mm256_loadu_pd(lo+j))));
    for(;j<count;++j)dst[j]+=hi[j]-lo[j];
}
#endif
inline void waveAddExactV5(double* dst,const double* src,unsigned count) noexcept {
#if FSIM_MOVING_INV_HAS_AVX2
    if(movingInvHasAvx2()){waveAddExactAvx2(dst,src,count);return;}
#endif
    for(unsigned j=0;j<count;++j)dst[j]+=src[j];
}
inline void waveAddDiffExactV5(double* dst,const double* hi,const double* lo,unsigned count) noexcept {
#if FSIM_MOVING_INV_HAS_AVX2
    if(movingInvHasAvx2()){waveAddDiffExactAvx2(dst,hi,lo,count);return;}
#endif
    for(unsigned j=0;j<count;++j)dst[j]+=hi[j]-lo[j];
}
inline void waveScaledAddExactV5(double* dst,const double* src,double scale,unsigned count) noexcept {
#if FSIM_MOVING_INV_HAS_AVX2
    if(movingInvHasAvx2()){waveScaledAddExactAvx2(dst,src,scale,count);return;}
#endif
    for(unsigned j=0;j<count;++j)dst[j]+=scale*src[j];
}

// L1-resident branchless quintic Hermite table for P(z) = z * Phi(z) + phi(z) on [-9.5, 9.5]
// with h = 1/32 (609 nodes = 29.2 KB, 100% L1d-resident, zero libm erfc/exp calls).
// Max error: P(z) < 2.5e-14, Phi(z) < 5e-12; for z <= -9.5, P(-9.5) = 1.1e-22 -> 0.0.
struct GaussianPrimQuinticTable {
    static constexpr double kLo=-9.5;
    static constexpr double kHi=9.5;
    static constexpr double kInvH=32.0;
    static constexpr double kH=1.0/kInvH;
    static constexpr unsigned kNodes=static_cast<unsigned>((kHi-kLo)*kInvH)+1u;
    struct Poly {double c0=0.,c1=0.,c2=0.,c3=0.,c4=0.,c5=0.;};
    std::array<Poly,kNodes> polys{};
    GaussianPrimQuinticTable() {
        const double invSqrt2=1.0/std::sqrt(2.0);
        const double invSqrt2Pi=1.0/std::sqrt(2.0*3.14159265358979323846);
        struct Node {double p=0.,d=0.,s=0.;};
        std::array<Node,kNodes> nodes{};
        for(unsigned i=0;i<kNodes;++i) {
            const double z=kLo+static_cast<double>(i)*kH;
            const double phiCdf=0.5*std::erfc(-z*invSqrt2);
            const double pdf=std::exp(-0.5*z*z)*invSqrt2Pi;
            nodes[i].p=z*phiCdf+pdf;
            nodes[i].d=phiCdf*kH;
            nodes[i].s=pdf*(kH*kH);
        }
        for(unsigned i=0;i+1u<kNodes;++i) {
            const auto& n0=nodes[i];
            const auto& n1=nodes[i+1u];
            const double c2=0.5*n0.s;
            const double d0=n1.p-n0.p-n0.d-c2;
            const double d1=n1.d-n0.d-n0.s;
            const double d2=n1.s-n0.s;
            polys[i]={n0.p,n0.d,c2,10.0*d0-4.0*d1+0.5*d2,-15.0*d0+7.0*d1-d2,6.0*d0-3.0*d1+0.5*d2};
        }
        polys[kNodes-1u]={kHi,kH,0.,0.,0.,0.};
    }
    inline double evalInRange(double z) const noexcept {
        const double u=(z-kLo)*kInvH;
        const unsigned i=static_cast<unsigned>(u);
        const double t=u-static_cast<double>(i);
        const auto& c=polys[i];
        return ((((c.c5*t+c.c4)*t+c.c3)*t+c.c2)*t+c.c1)*t+c.c0;
    }
    inline double eval(double z) const noexcept {
        if(z<=kLo)return 0.0;
        if(z>=kHi)return z;
        return evalInRange(z);
    }
    inline double evalCdfInRange(double z) const noexcept {
        const double u=(z-kLo)*kInvH;
        const unsigned i=static_cast<unsigned>(u);
        const double t=u-static_cast<double>(i);
        const auto& c=polys[i];
        return ((((5.0*c.c5*t+4.0*c.c4)*t+3.0*c.c3)*t+2.0*c.c2)*t+c.c1)*kInvH;
    }
    inline double evalCdf(double z) const noexcept {
        if(z<=kLo)return 0.0;
        if(z>=kHi)return 1.0;
        return evalCdfInRange(z);
    }
    inline double evalPdf(double z) const noexcept {
        if(z<=kLo||z>=kHi)return 0.0;
        const double u=(z-kLo)*kInvH;
        const unsigned i=static_cast<unsigned>(u);
        const double t=u-static_cast<double>(i);
        const auto& c=polys[i];
        return (((20.0*c.c5*t+12.0*c.c4)*t+6.0*c.c3)*t+2.0*c.c2)*(kInvH*kInvH);
    }
    inline void evalPrimAndCdf(double z,double& outPrim,double& outCdf) const noexcept {
        if(z<=kLo){outPrim=0.0;outCdf=0.0;return;}
        if(z>=kHi){outPrim=z;outCdf=1.0;return;}
        const double u=(z-kLo)*kInvH;
        const unsigned i=static_cast<unsigned>(u);
        const double t=u-static_cast<double>(i);
        const auto& c=polys[i];
        outPrim=((((c.c5*t+c.c4)*t+c.c3)*t+c.c2)*t+c.c1)*t+c.c0;
        outCdf=((((5.0*c.c5*t+4.0*c.c4)*t+3.0*c.c3)*t+2.0*c.c2)*t+c.c1)*kInvH;
    }
    inline double evalDiff(double za,double zb) const noexcept {
        if(za<=kLo)return 0.0;
        const double pa=(za>=kHi)?za:evalInRange(za);
        if(zb<=kLo)return pa;
        const double pb=(zb>=kHi)?zb:evalInRange(zb);
        return pa-pb;
    }
};
inline const GaussianPrimQuinticTable& gaussianPrimQuinticV5() noexcept {
    static const GaussianPrimQuinticTable table;
    return table;
}
inline double fastAtanV5(double t) noexcept {
    if(std::abs(t)<=0.125) {
        const double t2=t*t;
        return t*(1.0+t2*(-1.0/3.0+t2*(1.0/5.0+t2*(-1.0/7.0+t2*(1.0/9.0+t2*(-1.0/11.0+t2*(1.0/13.0)))))));
    }
    return std::atan(t);
}
static constexpr double kGl3XV5[3]={-0.77459666924148337704,0.0,0.77459666924148337704};
static constexpr double kGl3WV5[3]={ 0.55555555555555555556,0.88888888888888888889,0.55555555555555555556};


struct LocalProfile {
    using Clock=std::chrono::steady_clock;
    enum Part {FullGround,GroundWave,Lookup,Prepare,BasisWork,Regional,Qp,Trust,Information,ModeWork,SubsetWork,PartCount};
    bool enabled=false;Clock::time_point began{};
    std::array<std::size_t,PartCount> calls{};std::array<double,PartCount> micros{};
    std::size_t probes=0,hits=0,prepareHits=0,groundHits=0,faces=0,iterations=0,trials=0,modes=0,admittedModes=0;
    std::size_t subsetChecks=0,subsetRefusals=0,subsetFallbacks=0,phaseHits=0;
    std::size_t regionalAccelerated=0,regionalNative=0;double groundAttemptUs=0,groundOriginalUs=0;
    std::size_t conicRequests=0,conicBanks=0,conicFields=0,conicFallbacks=0;
    std::size_t parallelBatches=0,parallelFields=0,parallelWorkersPeak=0;
    double conicSetupUs=0,conicRenderUs=0,conicMaximumError=0;
    unsigned conicVersion=4;
    std::array<std::size_t,8> fallbackReasons{};
    ThermalGroundWork groundWork;
    unsigned hotFields=0;std::array<unsigned,3> hotBucketCounts{};
    double readTime=0,captureTime=0;
    LocalProfile(){const auto* value=std::getenv("FSIM_MOVING_RETICLE_PROFILE");enabled=value&&value[0]=='1';if(enabled)began=Clock::now();}
    void checkpoint(const char* stage,double cost=std::numeric_limits<double>::quiet_NaN(),bool coarse=false) const {
        if(!enabled)return;
        const double us=std::chrono::duration<double,std::micro>(Clock::now()-began).count();
        char costJson[64];if(std::isfinite(cost))std::snprintf(costJson,sizeof(costJson),"%.17g",cost);else std::snprintf(costJson,sizeof(costJson),"null");
        std::fprintf(stderr,"MOVING_RETICLE_PROFILE {\"stage\":\"%s\",\"read\":%.17g,\"capture\":%.17g,\"elapsed_us\":%.3f,\"cost\":%s,\"coarse\":%d,\"basis_calls\":%zu,\"regions\":%zu,\"lookup_probes\":%zu,\"qp_calls\":%zu,\"qp_faces\":%zu,\"iterations\":%zu,\"trials\":%zu,\"modes\":%zu,\"admitted_modes\":%zu,\"ground_us\":%.3f,\"regional_us\":%.3f,\"qp_us\":%.3f,\"information_us\":%.3f,\"lookup_us\":%.3f,\"prepare_us\":%.3f,\"ground_hits\":%zu,\"prepare_hits\":%zu,\"subset_checks\":%zu,\"subset_refusals\":%zu,\"subset_fallbacks\":%zu,\"phase_hits\":%zu}\n",
            stage,readTime,captureTime,us,costJson,coarse?1:0,calls[BasisWork],calls[Regional]-parallelBatches+parallelFields,probes,calls[Qp],faces,iterations,trials,modes,admittedModes,
            micros[FullGround],micros[Regional],micros[Qp],micros[Information],micros[Lookup],micros[Prepare],groundHits,prepareHits,subsetChecks,subsetRefusals,subsetFallbacks,phaseHits);
        std::fprintf(stderr,"MOVING_GROUND_PROFILE {\"stage\":\"%s\",\"read\":%.17g,\"accelerated\":%zu,\"native\":%zu,\"attempt_us\":%.3f,\"original_us\":%.3f,\"at\":%zu,\"at_repeats\":%zu,\"rules\":%zu,\"recursions\":%zu,\"max_depth\":%u,\"active_rows\":%zu,\"memo_queries\":%zu,\"memo_hits\":%zu,\"memo_capacity_misses\":%zu,\"memo_max_nodes\":%zu,\"roots_built\":%zu,\"y_hits\":%zu,\"y_evaluations\":%zu,\"probability_hits\":%zu,\"probability_evaluations\":%zu,\"fallback_reasons\":[%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu]}\n",
            stage,readTime,regionalAccelerated,regionalNative,groundAttemptUs,groundOriginalUs,groundWork.atEvaluations,groundWork.repeatedAtSamples,
            groundWork.ruleEvaluations,groundWork.adaptiveCalls,groundWork.maxRefinementDepth,groundWork.activeRowVisits,
            groundWork.memo.queries,groundWork.memo.hits,groundWork.memo.capacityMisses,groundWork.memo.maxNodes,groundWork.memo.rootsBuilt,
            groundWork.memo.yHits,groundWork.memo.yEvaluations,groundWork.memo.probabilityHits,groundWork.memo.probabilityEvaluations,
            fallbackReasons[0],fallbackReasons[1],fallbackReasons[2],fallbackReasons[3],fallbackReasons[4],fallbackReasons[5],fallbackReasons[6],fallbackReasons[7]);
        std::fprintf(stderr,"MOVING_CONIC_V%u_PROFILE {\"stage\":\"%s\",\"read\":%.17g,\"requests\":%zu,\"banks\":%zu,\"fields\":%zu,\"fallbacks\":%zu,\"setup_us\":%.3f,\"render_us\":%.3f,\"maximum_error\":%.17g}\n",
            conicVersion,stage,readTime,conicRequests,conicBanks,conicFields,conicFallbacks,conicSetupUs,conicRenderUs,conicMaximumError);
        if(conicVersion==5)std::fprintf(stderr,
            "MOVING_PARALLEL_PHASE_PROFILE {\"stage\":\"%s\",\"read\":%.17g,\"batches\":%zu,\"fields\":%zu,\"peak_workers\":%zu,\"render_us_kind\":\"sum_of_worker_elapsed_us\",\"detailed_ground_work\":\"serial_requests_only\"}\n",
            stage,readTime,parallelBatches,parallelFields,parallelWorkersPeak);
        std::fflush(stderr);
    }
    void captureGround(const ThermalGroundWork& work,bool accelerated,const ThermalImageConfigV1& policy,
        V pointing,V up,double cutoff,const std::array<double,4>& region,const std::vector<double>& field,
        const std::array<double,7>& q,unsigned branch,unsigned phase,unsigned innerSample) {
        // Observe at most three fields in each independent bucket: costly
        // accelerated calls, sensitive-edge native fallback (reason 2), and
        // regional-nonconvergence native fallback (reason 5). Only diagnostic
        // counters are changed; selection never controls an inverse branch.
        if(!enabled)return;
        unsigned bucket=0;
        if(accelerated) {
            if(work.atEvaluations<static_cast<std::size_t>(policy.width)*policy.height)return;
        } else if(work.originalCalls>0&&work.fallbackReason==2)bucket=1;
        else if(work.originalCalls>0&&work.fallbackReason==5)bucket=2;
        else return;
        if(hotBucketCounts[bucket]>=3)return;
        // Process-wide diagnostic budget, independent for all three roles.
        // These counters never publish simulation data or synchronize an
        // inverse/provider. Relaxed atomic tickets only bound stderr records.
        static std::atomic<unsigned> acceleratedCaptures{0};
        static std::atomic<unsigned> edgeCaptures{0};
        static std::atomic<unsigned> nonconvergenceCaptures{0};
        auto& processCounter=bucket==0?acceleratedCaptures:bucket==1?edgeCaptures:nonconvergenceCaptures;
        unsigned ticket=processCounter.load(std::memory_order_relaxed);
        while(ticket<3) {
            if(processCounter.compare_exchange_strong(ticket,ticket+1,std::memory_order_relaxed,std::memory_order_relaxed))break;
        }
        if(ticket>=3)return;
        // Strong CAS has no spurious failure. Each failed attempt observes a
        // strictly larger counter, so at most three attempts are possible.
        const unsigned processIndex=3*bucket+ticket+1;
        ++hotBucketCounts[bucket];++hotFields;
        std::ostringstream out;out<<std::setprecision(17);
        const auto bits=[&](double value){std::uint64_t raw;std::memcpy(&raw,&value,sizeof(raw));char text[17];std::snprintf(text,sizeof(text),"%016llx",static_cast<unsigned long long>(raw));out<<'"'<<text<<'"';};
        const auto bitsArray=[&](const auto& values){out<<'[';bool comma=false;for(const auto value:values){if(comma)out<<',';comma=true;bits(value);}out<<']';};
        out<<"MOVING_GROUND_CAPTURE {\"read\":"<<readTime<<",\"capture\":"<<captureTime<<",\"index\":"<<hotFields
           <<",\"accelerated\":"<<(accelerated?"true":"false")<<",\"fallback_reason\":"<<work.fallbackReason
           <<",\"bucket\":"<<bucket<<",\"bucket_index\":"<<hotBucketCounts[bucket]
           <<",\"process_index\":"<<processIndex<<",\"process_bucket_index\":"<<ticket+1
           <<",\"branch\":"<<branch<<",\"phase\":"<<phase<<",\"inner_sample\":"<<innerSample
           <<",\"total_us\":"<<work.totalMicros<<",\"original_us\":"<<work.originalMicros
           <<",\"at\":"<<work.atEvaluations<<",\"recursions\":"<<work.adaptiveCalls<<",\"max_depth\":"<<work.maxRefinementDepth;
        out<<",\"pointing_bits\":";bitsArray(std::array<double,3>{{pointing.x,pointing.y,pointing.z}});
        out<<",\"up_bits\":";bitsArray(std::array<double,3>{{up.x,up.y,up.z}});
        out<<",\"cutoff_bits\":";bits(cutoff);out<<",\"region_bits\":";bitsArray(region);
        out<<",\"hypothesis_bits\":";bitsArray(q);
        out<<",\"policy\":{\"version\":"<<policy.version<<",\"width\":"<<policy.width<<",\"height\":"<<policy.height
           <<",\"adcBits\":"<<policy.adcBits<<",\"exposureSamples\":"<<policy.exposureSamples
           <<",\"pixelPitchRad\":"<<policy.pixelPitchRad<<",\"psfSigmaRad\":"<<policy.psfSigmaRad
           <<",\"apertureAreaM2\":"<<policy.apertureAreaM2<<",\"opticalTransmission\":"<<policy.opticalTransmission
           <<",\"quantumEfficiency\":"<<policy.quantumEfficiency<<",\"effectiveWavelengthM\":"<<policy.effectiveWavelengthM
           <<",\"integrationTimeS\":"<<policy.integrationTimeS<<",\"pixelResponseTimeS\":"<<policy.pixelResponseTimeS
           <<",\"readNoiseElectrons\":"<<policy.readNoiseElectrons<<",\"darkCurrentElectronsS\":"<<policy.darkCurrentElectronsS
           <<",\"fullWellElectrons\":"<<policy.fullWellElectrons<<",\"detectionSigma\":"<<policy.detectionSigma
           <<",\"backgroundRadiusPixels\":"<<policy.backgroundRadiusPixels<<",\"minimumFeaturePixels\":"<<policy.minimumFeaturePixels
           <<",\"associationGateRad\":"<<policy.associationGateRad<<"},\"field_bits\":";
        bitsArray(field);out<<"}\n";const auto text=out.str();std::fwrite(text.data(),1,text.size(),stderr);std::fflush(stderr);
    }
    void addGround(const ThermalGroundWork& work,bool accelerated) {
        if(!enabled)return;
        if(accelerated)++regionalAccelerated;else ++regionalNative;
        groundAttemptUs+=std::max(0.,work.totalMicros-work.originalMicros);groundOriginalUs+=work.originalMicros;
        ++fallbackReasons[std::min<std::size_t>(7,work.fallbackReason)];
        groundWork.activeColumns+=work.activeColumns;groundWork.activeRowVisits+=work.activeRowVisits;
        groundWork.atEvaluations+=work.atEvaluations;groundWork.ruleEvaluations+=work.ruleEvaluations;
        groundWork.adaptiveCalls+=work.adaptiveCalls;groundWork.repeatedAtSamples+=work.repeatedAtSamples;
        groundWork.maxRefinementDepth=std::max(groundWork.maxRefinementDepth,work.maxRefinementDepth);
        auto& a=groundWork.memo;const auto& b=work.memo;
        a.queries+=b.queries;a.hits+=b.hits;a.capacityMisses+=b.capacityMisses;a.maxNodes=std::max(a.maxNodes,b.maxNodes);
        a.rootsBuilt+=b.rootsBuilt;a.yHits+=b.yHits;a.yEvaluations+=b.yEvaluations;
        a.probabilityHits+=b.probabilityHits;a.probabilityEvaluations+=b.probabilityEvaluations;
    }
    ~LocalProfile(){if(!enabled)return;checkpoint("exit");for(unsigned i=0;i<PartCount;++i)std::fprintf(stderr,"MOVING_RETICLE_PART {\"part\":%u,\"read\":%.17g,\"calls\":%zu,\"us\":%.3f}\n",i,readTime,calls[i],micros[i]);std::fflush(stderr);}
};
struct LocalTimer {
    LocalProfile* profile;LocalProfile::Part part;LocalProfile::Clock::time_point began{};
    LocalTimer(LocalProfile* target,LocalProfile::Part category):profile(target),part(category){if(profile&&profile->enabled){++profile->calls[part];began=LocalProfile::Clock::now();}}
    ~LocalTimer(){if(profile&&profile->enabled)profile->micros[part]+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();}
};

constexpr double infinity=std::numeric_limits<double>::infinity();
constexpr double epsilon=std::numeric_limits<double>::epsilon();
bool exactScalar(double a,double b) noexcept {return a==b&&std::signbit(a)==std::signbit(b);}
template<std::size_t N> bool exactCoordinates(const std::array<double,N>& a,const std::array<double,N>& b) noexcept {
    return std::equal(a.begin(),a.end(),b.begin(),exactScalar);
}
double inner(const std::vector<double>& a,const std::vector<double>& b) {
    return std::inner_product(a.begin(),a.end(),b.begin(),0.);
}
std::vector<double> filter(std::vector<double> values,double alpha) {
    double previous=0;for(auto& value:values){previous+=alpha*(value-previous);value=previous;}return values;
}
void project(std::vector<double>& values,const std::vector<std::vector<double>>& nuisance) {
    for(const auto& column:nuisance) {
        const double coefficient=inner(values,column);
        for(std::size_t j=0;j<values.size();++j)values[j]-=coefficient*column[j];
    }
}
V opticalRay(double x,double y) {return unit(V{1,std::tan(x),std::tan(y)});}
}

std::optional<RayPath> endpointPath(V first,V last,double firstRelativeReadS,
    double lastRelativeReadS,double integrationTimeS,unsigned branch) noexcept {
    if(!finite(first)||!finite(last)||!(norm(first)>0)||!(norm(last)>0)||
       !std::isfinite(firstRelativeReadS)||!std::isfinite(lastRelativeReadS)||
       !(lastRelativeReadS>firstRelativeReadS)||!std::isfinite(integrationTimeS)||integrationTimeS<=0||branch>1)return std::nullopt;
    first=unit(first);last=unit(last);
    if(first.x==last.x&&first.y==last.y&&first.z==last.z) {
        if(branch)return std::nullopt;
        RayPath stationary;stationary.readDirection=first;stationary.stationary=true;return stationary;
    }
    const double timeScale=std::max(std::abs(firstRelativeReadS),std::abs(lastRelativeReadS));
    if(!(timeScale>0))return std::nullopt;
    const double a=firstRelativeReadS/timeScale,c=lastRelativeReadS/timeScale;
    const double cosine=dot(first,last),b=-(a+c)*cosine;
    const double discriminant=b*b-4*a*c;
    // Negative/indeterminate discriminants are numerical unavailability, never
    // clamped into an invented finite-precision ray branch.
    if(!std::isfinite(discriminant)||discriminant<0)return std::nullopt;
    const double q=-.5*(b+std::copysign(std::sqrt(discriminant),b));
    std::array<double,2> ratios{{infinity,infinity}};
    if(a!=0&&q!=0)ratios={{q/a,c/q}};
    else if(a!=0)ratios[0]=-b/(2*a);
    else if(b!=0)ratios[0]=-c/b;
    std::array<RayPath,2> admitted{};unsigned count=0;
    for(unsigned index=0;index<2;++index) {
        const double ratio=ratios[index];if(!std::isfinite(ratio)||ratio<=0)continue;
        if(index&&ratio==ratios[0])continue;
        // Compute in dimensionless time: the tangent roundoff certificate
        // must not lose the inverse-duration factor for short exposures.
        const double interval=c-a;
        const auto read=scale(subtract(scale(first,c),scale(last,a*ratio)),1/interval);
        const auto rate=scale(subtract(scale(last,ratio),first),1/interval);
        const double length=norm(read);
        const double cancellation=(std::abs(c)+std::abs(a*ratio))/interval;
        if(!std::isfinite(length)||length<=128*epsilon*cancellation)continue;
        RayPath path;path.readDirection=scale(read,1/length);
        auto scaledRate=scale(rate,1/length);
        const double readScale=cancellation/length;
        const double rateScale=(std::abs(ratio)+1)/(interval*length);
        const double polynomial=(std::abs(a)*ratio*ratio+std::abs(a+c)*std::abs(ratio)+std::abs(c))/
            (interval*interval*length*length);
        constexpr double gamma=256*epsilon/(1-256*epsilon);
        const double radial=dot(path.readDirection,scaledRate);
        const double radialBound=gamma*(polynomial+readScale*rateScale);
        if(!std::isfinite(radial)||!std::isfinite(radialBound)||std::abs(radial)>radialBound)continue;
        // Orthogonal projection removes only the certified arithmetic radial
        // component; it cannot repair an inconsistent endpoint polynomial.
        scaledRate=subtract(scaledRate,scale(path.readDirection,radial));
        path.readDerivative=scale(scaledRate,1/timeScale);
        if(!finite(path.readDirection)||!finite(path.readDerivative))continue;
        const double rateError=(gamma*(rateScale+norm(scaledRate)*readScale)+std::abs(radial))/timeScale;
        const double dimensionless=norm(path.readDerivative)*integrationTimeS;
        const double rateRadius=rateError*integrationTimeS;
        const double originalDomainRoundoff=128*epsilon*std::max(.5,dimensionless);
        if(!std::isfinite(dimensionless)||!std::isfinite(rateRadius)||dimensionless>.5+originalDomainRoundoff)continue;
        const double minimumNorm=std::min(1.,ratio)/length*std::sqrt(std::max(0.,.5*(1+cosine)));
        const double endpointError=gamma*(readScale+std::max(std::abs(a),std::abs(c))*rateScale)+
            std::abs(radial)*std::max(std::abs(a),std::abs(c));
        const double relativeError=endpointError/minimumNorm;
        if(!(relativeError>=0&&relativeError<1))continue;
        path.endpointRoundoffRad=std::asin(relativeError);
        path.domainBoundary=dimensionless+rateRadius>=.5||
            discriminant<=128*epsilon*(b*b+std::abs(4*a*c));
        path.stationary=norm(path.readDerivative)==0;
        admitted[count++]=path;
    }
    if(count==2&&norm(admitted[1].readDerivative)<norm(admitted[0].readDerivative))std::swap(admitted[0],admitted[1]);
    if(branch>=count)return std::nullopt;
    admitted[branch].branch=branch;return admitted[branch];
}
V directionAt(const RayPath& path,double relativeReadS) noexcept {
    return unit(add(path.readDirection,scale(path.readDerivative,relativeReadS)));
}
V derivativeAt(const RayPath& path,double relativeReadS) noexcept {
    const auto raw=add(path.readDirection,scale(path.readDerivative,relativeReadS));const double length=norm(raw);
    if(!(length>0))return {};
    const auto direction=scale(raw,1/length);
    return scale(subtract(path.readDerivative,scale(direction,dot(direction,path.readDerivative))),1/length);
}

namespace {
bool boxStep(const std::array<std::vector<double>,7>& jacobian,const std::vector<double>& residual,
    const Shape& low,const Shape& high,double damping,Shape& result,LocalProfile* profile=nullptr) {
    LocalTimer timer(profile,LocalProfile::Qp);
    constexpr unsigned faceCount=2187;
    const auto count=residual.size(),rows=count+7;
    if(!(damping>0)||!std::isfinite(damping))return false;
    Shape norms{};for(unsigned column=0;column<7;++column) {
        if(jacobian[column].size()!=count)return false;
        for(const auto value:jacobian[column])norms[column]=std::hypot(norms[column],value);
        if(!std::isfinite(norms[column]))return false;
        if(norms[column]==0)norms[column]=1;
    }
    std::vector<Shape> design(rows);std::vector<double> target(rows);
    const double regularizer=std::sqrt(damping);
    for(std::size_t row=0;row<count;++row) {
        target[row]=-residual[row];if(!std::isfinite(target[row]))return false;
        for(unsigned column=0;column<7;++column)design[row][column]=jacobian[column][row]/norms[column];
    }
    for(unsigned column=0;column<7;++column)design[count+column][column]=regularizer;
    Shape scaledLow{},scaledHigh{};
    for(unsigned axis=0;axis<7;++axis) {
        scaledLow[axis]=low[axis]*norms[axis];scaledHigh[axis]=high[axis]*norms[axis];
        if(!std::isfinite(scaledLow[axis])||!std::isfinite(scaledHigh[axis])||scaledLow[axis]>scaledHigh[axis])return false;
    }
    // Single initial Householder QR reduces the (count + 7) x 7 least-squares
    // system to an exact orthogonal 7 x 7 upper-triangular system R * x = cTop
    // without squaring the condition number: ||A*x - b||^2 = ||R*x - cTop||^2 + const.
    std::array<Shape,7> R{};
    Shape cTop{};
    {
        auto workA=design;
        auto workB=target;
        std::vector<double> reflector(rows,0.);
        for(unsigned col=0;col<7;++col) {
            double colNorm=0;
            for(std::size_t row=col;row<rows;++row)colNorm=std::hypot(colNorm,workA[row][col]);
            if(!(colNorm>0)||!std::isfinite(colNorm))return false;
            const double diagonal=-std::copysign(colNorm,workA[col][col]);
            for(std::size_t row=col;row<rows;++row)reflector[row]=workA[row][col];
            reflector[col]-=diagonal;
            double norm2=0;for(std::size_t row=col;row<rows;++row)norm2+=reflector[row]*reflector[row];
            if(!(norm2>0)||!std::isfinite(norm2))return false;
            const double beta=2/norm2;
            for(unsigned dst=col+1;dst<7;++dst) {
                double d=0;for(std::size_t row=col;row<rows;++row)d+=reflector[row]*workA[row][dst];
                for(std::size_t row=col;row<rows;++row)workA[row][dst]-=beta*reflector[row]*d;
            }
            double db=0;for(std::size_t row=col;row<rows;++row)db+=reflector[row]*workB[row];
            for(std::size_t row=col;row<rows;++row)workB[row]-=beta*reflector[row]*db;
            workA[col][col]=diagonal;
            for(unsigned dst=col;dst<7;++dst)R[col][dst]=workA[col][dst];
            cTop[col]=workB[col];
        }
    }
    const auto solveFace=[&](unsigned face,Shape& step,bool& feasible) -> bool {
        if(profile&&profile->enabled)++profile->faces;
        unsigned encoded=face,freeCount=0;std::array<unsigned,7> free{};step={};
        Shape rhs=cTop;
        for(unsigned axis=0;axis<7;++axis) {
            const auto state=encoded%3;encoded/=3;
            if(state==0)free[freeCount++]=axis;
            else {
                step[axis]=state==1?scaledLow[axis]:scaledHigh[axis];
                for(unsigned row=0;row<=axis;++row)rhs[row]-=R[row][axis]*step[axis];
            }
        }
        std::array<Shape,7> matrix{};
        for(unsigned row=0;row<7;++row)for(unsigned column=0;column<freeCount;++column)
            matrix[row][column]=R[row][free[column]];
        bool valid=true;
        if(face>0) {
            for(unsigned column=0;column<freeCount&&valid;++column) {
                unsigned pivot=column;double largest=-1;
                for(unsigned candidate=column;candidate<freeCount;++candidate) {
                    double sum2=0.,maxAbs=0.;
                    for(unsigned row=column;row<7;++row) {
                        const double v=std::abs(matrix[row][candidate]);
                        if(v>maxAbs)maxAbs=v;
                        sum2+=v*v;
                    }
                    double length=0.;
                    if(maxAbs>0.) {
                        if(maxAbs>1e-150&&maxAbs<1e150)length=std::sqrt(sum2);
                        else {
                            double scaled=0.;
                            for(unsigned row=column;row<7;++row){const double t=matrix[row][candidate]/maxAbs;scaled+=t*t;}
                            length=maxAbs*std::sqrt(scaled);
                        }
                    }
                    if(length>largest){largest=length;pivot=candidate;}
                }
                if(!(largest>0)||!std::isfinite(largest)){valid=false;break;}
                if(pivot!=column) {
                    std::swap(free[pivot],free[column]);
                    for(unsigned row=0;row<7;++row)std::swap(matrix[row][pivot],matrix[row][column]);
                }
                const double diagonal=-std::copysign(largest,matrix[column][column]);
                Shape reflector{};
                for(unsigned row=column;row<7;++row)reflector[row]=matrix[row][column];
                reflector[column]-=diagonal;
                double norm2=0;for(unsigned row=column;row<7;++row)norm2+=reflector[row]*reflector[row];
                if(!(norm2>0)||!std::isfinite(norm2)){valid=false;break;}
                const double beta=2/norm2;
                for(unsigned destination=column;destination<freeCount;++destination) {
                    double d=0;for(unsigned row=column;row<7;++row)d+=reflector[row]*matrix[row][destination];
                    for(unsigned row=column;row<7;++row)matrix[row][destination]-=beta*reflector[row]*d;
                }
                double d=0;for(unsigned row=column;row<7;++row)d+=reflector[row]*rhs[row];
                for(unsigned row=column;row<7;++row)rhs[row]-=beta*reflector[row]*d;
                matrix[column][column]=diagonal;
            }
        }
        if(!valid)return false;
        Shape solved{};
        for(unsigned reverse=freeCount;reverse>0;--reverse) {
            const auto row=reverse-1;double value=rhs[row];
            for(unsigned column=row+1;column<freeCount;++column)value-=matrix[row][column]*solved[column];
            solved[row]=value/matrix[row][row];if(!std::isfinite(solved[row])){valid=false;break;}
        }
        if(!valid)return false;
        for(unsigned column=0;column<freeCount;++column)step[free[column]]=solved[column];
        feasible=true;
        for(unsigned axis=0;axis<7;++axis) {
            const double tolerance=256*std::numeric_limits<double>::epsilon()*
                std::max({1.,std::abs(scaledLow[axis]),std::abs(scaledHigh[axis])});
            if(step[axis]<scaledLow[axis]-tolerance||step[axis]>scaledHigh[axis]+tolerance){feasible=false;break;}
        }
        return true;
    };
    {
        Shape step0{};bool feas0=false;
        if(solveFace(0,step0,feas0)) {
            if(feas0) {
                for(unsigned axis=0;axis<7;++axis)result[axis]=std::clamp(step0[axis],scaledLow[axis],scaledHigh[axis])/norms[axis];
                return true;
            }
            // Strictly convex QP KKT-certified active-set fast path: finds the unique
            // global minimizer in ~2-6 face solves instead of enumerating all 2187 faces,
            // falling back to exhaustive face enumeration whenever KKT is near-degenerate.
            std::array<unsigned,7> active{};
            for(unsigned axis=0;axis<7;++axis) {
                if(step0[axis]<scaledLow[axis])active[axis]=1u;
                else if(step0[axis]>scaledHigh[axis])active[axis]=2u;
                else active[axis]=0u;
            }
            static constexpr unsigned pow3[7]={1u,3u,9u,27u,81u,243u,729u};
            double rScale=1.;
            for(unsigned r=0;r<7;++r)for(unsigned c=r;c<7;++c)rScale=std::max(rScale,std::abs(R[r][c]));
            double cScale=1.;
            for(unsigned r=0;r<7;++r)cScale=std::max(cScale,std::abs(cTop[r]));
            const double kktTol=1e-9*rScale*std::max(cScale,rScale);
            for(unsigned iter=0;iter<16;++iter) {
                unsigned code=0;
                for(unsigned axis=0;axis<7;++axis)code+=active[axis]*pow3[axis];
                Shape step{};bool feas=false;
                if(!solveFace(code,step,feas))break;
                if(!feas) {
                    unsigned worstAxis=7;double worstViol=0.;unsigned newState=0;
                    for(unsigned axis=0;axis<7;++axis) {
                        if(active[axis]!=0u)continue;
                        if(step[axis]<scaledLow[axis]&&scaledLow[axis]-step[axis]>worstViol) {
                            worstViol=scaledLow[axis]-step[axis];worstAxis=axis;newState=1u;
                        } else if(step[axis]>scaledHigh[axis]&&step[axis]-scaledHigh[axis]>worstViol) {
                            worstViol=step[axis]-scaledHigh[axis];worstAxis=axis;newState=2u;
                        }
                    }
                    if(worstAxis>=7u)break;
                    active[worstAxis]=newState;
                    continue;
                }
                for(unsigned axis=0;axis<7;++axis)step[axis]=std::clamp(step[axis],scaledLow[axis],scaledHigh[axis]);
                Shape res{};
                for(unsigned row=0;row<7;++row) {
                    double e=-cTop[row];
                    for(unsigned col=row;col<7;++col)e+=R[row][col]*step[col];
                    res[row]=e;
                }
                Shape grad{};
                for(unsigned col=0;col<7;++col) {
                    double g=0.;
                    for(unsigned row=0;row<=col;++row)g+=R[row][col]*res[row];
                    grad[col]=g;
                }
                bool kktStrict=true;
                unsigned releaseAxis=7;double worstDual=0.;
                for(unsigned axis=0;axis<7;++axis) {
                    if(active[axis]==0u) {
                        if(!(std::abs(grad[axis])<=kktTol))kktStrict=false;
                    } else if(active[axis]==1u) {
                        if(!(grad[axis]>kktTol)) {
                            kktStrict=false;
                            if(-grad[axis]>worstDual){worstDual=-grad[axis];releaseAxis=axis;}
                        }
                    } else {
                        if(!(grad[axis]<-kktTol)) {
                            kktStrict=false;
                            if(grad[axis]>worstDual){worstDual=grad[axis];releaseAxis=axis;}
                        }
                    }
                }
                if(kktStrict) {
                    for(unsigned axis=0;axis<7;++axis)result[axis]=step[axis]/norms[axis];
                    return true;
                }
                if(releaseAxis>=7u)break;
                active[releaseAxis]=0u;
            }
        }
    }
    double bestCost=std::numeric_limits<double>::infinity();Shape selected{};
    for(unsigned face=1;face<faceCount;++face) {
        Shape step{};bool feasible=false;
        if(!solveFace(face,step,feasible)||!feasible)continue;
        for(unsigned axis=0;axis<7;++axis)step[axis]=std::clamp(step[axis],scaledLow[axis],scaledHigh[axis]);
        double cost=0;
        for(unsigned row=0;row<7;++row) {
            double error=-cTop[row];for(unsigned column=row;column<7;++column)error+=R[row][column]*step[column];
            cost+=error*error;
        }
        if(std::isfinite(cost)&&cost<bestCost){bestCost=cost;selected=step;}
    }
    if(!std::isfinite(bestCost))return false;
    for(unsigned axis=0;axis<7;++axis)result[axis]=selected[axis]/norms[axis];
    return true;
}
// Finite-arithmetic certificate only. A false/uncertain certificate always
// falls back to the full native likelihood; it never changes that likelihood.
bool certifiedArithmeticV2() noexcept {
#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__>0)
    return false;
#endif
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
    // Actual runtime state, not a constant-foldable subnormal probe:
    // FTZ, DAZ, and non-nearest SSE rounding invalidate the tiny/gamma model.
    if((_mm_getcsr()&0xe040u)!=0)return false;
#else
    return false;
#endif
    if(std::fegetround()!=FE_TONEAREST)return false;
    return std::numeric_limits<double>::is_iec559&&std::numeric_limits<long double>::digits>=std::numeric_limits<double>::digits&&
        std::numeric_limits<long double>::min_exponent<2*(std::numeric_limits<double>::min_exponent-std::numeric_limits<double>::digits)&&
        std::numeric_limits<long double>::max_exponent>2*std::numeric_limits<double>::max_exponent;
}
double roundGamma(std::size_t operations) {
    if(operations>9007199254740992ull)return infinity;
    const double value=static_cast<double>(operations)*epsilon;
    return value<.5?value/(1-value):infinity;
}
double upperPositive(long double value,std::size_t operations=8) {
    if(!(value>=0)||!std::isfinite(value))return infinity;
    const auto gamma=roundGamma(operations);if(!std::isfinite(gamma)||!(gamma<1))return infinity;
    const long double bounded=value/(1-gamma);
    return std::nextafter(static_cast<double>(bounded),infinity);
}
double vectorUpper(const std::vector<double>& values) {
    if(!certifiedArithmeticV2())return infinity;
    long double square=0;for(const auto x:values){if(!std::isfinite(x))return infinity;square+=static_cast<long double>(x)*x;}
    return upperPositive(std::sqrt(square),2*values.size()+8);
}
double absoluteDotUpper(const std::vector<double>& a,const std::vector<double>& b) {
    if(!certifiedArithmeticV2())return infinity;
    long double sum=0,absolute=0;
    for(std::size_t row=0;row<a.size();++row){const auto term=static_cast<long double>(a[row])*b[row];sum+=term;absolute+=std::abs(term);}
    return upperPositive(std::abs(sum)+roundGamma(2*a.size()+4)*absolute);
}
double absoluteDotLower(const std::vector<double>& a,const std::vector<double>& b) {
    if(!certifiedArithmeticV2())return 0;
    long double sum=0,absolute=0;
    for(std::size_t row=0;row<a.size();++row){const auto term=static_cast<long double>(a[row])*b[row];sum+=term;absolute+=std::abs(term);}
    const auto lower=std::abs(sum)-roundGamma(2*a.size()+4)*absolute;
    return lower>0?std::max(0.,std::nextafter(static_cast<double>(lower),-infinity)):0;
}
struct SubsetMap {
    std::vector<unsigned> phases;
    std::vector<std::vector<double>> matrix;
    std::vector<double> target;
    double operatorBound=infinity,coefficientLeak=infinity;
    double matrixNorm=infinity,targetError=infinity;
    bool valid=false;
};
// All nuisance columns remain in this bound, including columns with zero or
// nearly dependent transformed residual. No numerical-rank truncation occurs.
SubsetMap makeSubsetMap(unsigned stride,double beta,const std::vector<double>& data,
    const std::vector<std::vector<double>>& nuisance,double rawBackgroundNormBound) {
    SubsetMap answer;
    const auto count=data.size();
    if(!certifiedArithmeticV2()||!(beta>=0&&beta<=1)||stride<2)return answer;
    for(unsigned phase=stride-1;phase<count;phase+=stride)answer.phases.push_back(phase);
    const auto rows=answer.phases.size();if(rows<3)return answer;
    const auto transformed=[&](const std::vector<double>& values) {
        std::vector<double> result(rows);
        for(std::size_t row=0;row<rows;++row){const auto j=answer.phases[row];result[row]=std::fma(-beta,values[j-1],values[j]);}
        return result;
    };
    std::vector<std::vector<double>> allNuisance,orthogonal;
    double intermediateBound=rawBackgroundNormBound;
    const double nativeTiny=std::numeric_limits<double>::denorm_min();
    std::vector<double> coefficientBounds;
    for(const auto& column:nuisance) {
        const double lengthBound=vectorUpper(column);
        if(!(lengthBound*lengthBound<=2))return answer;
        coefficientBounds.push_back(upperPositive((1+roundGamma(count+2))*lengthBound*intermediateBound+static_cast<double>(count)*nativeTiny));
        intermediateBound=upperPositive(intermediateBound*(1+4*roundGamma(count+6))+4*static_cast<double>(count)*nativeTiny);
        auto value=transformed(column);allNuisance.push_back(value);
        for(unsigned pass=0;pass<2;++pass)for(const auto& previous:orthogonal) {
            const auto a=inner(value,previous);for(std::size_t row=0;row<rows;++row)value[row]-=a*previous[row];
        }
        double length=0;for(const auto x:value)length=std::hypot(length,x);
        // This basis is only a chosen contraction, not an asserted nuisance
        // span. Even an exactly zero remainder stays in allNuisance/leak.
        if(length>0&&std::isfinite(length)) {
            for(auto& x:value)x/=length;
            if(std::all_of(value.begin(),value.end(),[](double x){return std::isfinite(x);}))orthogonal.push_back(std::move(value));
        }
    }
    std::vector<double> gramErrors;
    for(std::size_t i=0;i<orthogonal.size();++i)for(std::size_t j=0;j<orthogonal.size();++j) {
        long double sum=0,absolute=0;
        for(std::size_t row=0;row<rows;++row){const auto term=static_cast<long double>(orthogonal[i][row])*orthogonal[j][row];sum+=term;absolute+=std::abs(term);}
        gramErrors.push_back(upperPositive(std::abs(sum-(i==j?1:0))+roundGamma(2*rows+4)*absolute));
    }
    double theta=vectorUpper(gramErrors);
    // A poorly conditioned chosen basis is harmless: choose identity and
    // retain the resulting (usually unhelpful) full nuisance leakage bound.
    if(!(theta<1)){orthogonal.clear();theta=0;}
    answer.matrix.assign(rows,std::vector<double>(rows));std::vector<double> formationErrors;
    for(std::size_t row=0;row<rows;++row)for(std::size_t col=0;col<rows;++col) {
        double value=row==col?1:0;long double absolute=std::abs(value);
        for(const auto& q:orthogonal){value-=q[row]*q[col];absolute+=std::abs(static_cast<long double>(q[row])*q[col]);}
        answer.matrix[row][col]=value;
        formationErrors.push_back(upperPositive(roundGamma(2*orthogonal.size()+4)*absolute));
    }
    answer.operatorBound=upperPositive(std::max(1.,theta)+vectorUpper(formationErrors));
    std::vector<double> entries;for(const auto& row:answer.matrix)entries.insert(entries.end(),row.begin(),row.end());
    answer.matrixNorm=vectorUpper(entries);
    const auto apply=[&](const std::vector<double>& values) {
        std::vector<double> result(rows,0);for(std::size_t row=0;row<rows;++row)for(std::size_t col=0;col<rows;++col)result[row]+=answer.matrix[row][col]*values[col];
        return result;
    };
    long double leak=0;
    const double tiny=std::numeric_limits<double>::denorm_min();
    for(std::size_t i=0;i<allNuisance.size();++i) {
        const auto mapped=apply(allNuisance[i]);
        const double inputError=upperPositive(roundGamma(2)*vectorUpper(allNuisance[i])+static_cast<double>(rows)*tiny);
        const double applyError=upperPositive(roundGamma(2*rows+4)*answer.matrixNorm*vectorUpper(allNuisance[i])+static_cast<double>(rows*rows)*tiny);
        const double coupling=upperPositive(vectorUpper(mapped)+answer.operatorBound*inputError+applyError);
        leak+=static_cast<long double>(coupling)*coefficientBounds[i];
    }
    answer.coefficientLeak=upperPositive(leak);
    const auto changed=transformed(data);answer.target=apply(changed);
    const double lop=upperPositive(std::sqrt(1+static_cast<long double>(beta)*beta));
    const double targetInputError=upperPositive(roundGamma(2)*vectorUpper(changed)+static_cast<double>(rows)*tiny);
    answer.targetError=upperPositive(answer.operatorBound*(targetInputError+lop*roundGamma(5)*vectorUpper(data))+
        roundGamma(2*rows+4)*answer.matrixNorm*vectorUpper(changed)+static_cast<double>(rows*rows)*tiny+answer.operatorBound*lop*4*static_cast<double>(count)*tiny);
    answer.valid=std::isfinite(answer.operatorBound)&&std::isfinite(answer.coefficientLeak)&&
        std::isfinite(answer.targetError);
    return answer;
}

// A posteriori QR/inverse-residual certificate for TWO uncertain radiator
// columns. No normal-equation solve and no approximate-rank deletion.
bool certifiedTwoColumnRefusal(const std::vector<double>& y,std::array<std::vector<double>,2> columns,
    double targetError,std::array<double,2> columnErrors,double allowedNorm) {
    const auto rows=y.size();if(rows<3||columns[0].size()!=rows||columns[1].size()!=rows)return false;
    if(!(targetError>=0)||!std::isfinite(targetError)||std::any_of(columnErrors.begin(),columnErrors.end(),[](double x){return !(x>=0)||!std::isfinite(x);}))return false;
    if(!certifiedArithmeticV2()||!(allowedNorm>=0)||!std::isfinite(allowedNorm))return false;
    std::array<std::vector<double>,2> a=columns,q;
    std::array<std::array<double,2>,2> r{};
    std::vector<double> errors;
    for(unsigned i=0;i<2;++i) {
        const double scale=1/vectorUpper(a[i]);if(!(scale>0)||!std::isfinite(scale))return false;
        for(auto& x:a[i])x*=scale;
        errors.push_back(upperPositive(columnErrors[i]*scale+roundGamma(2)*vectorUpper(a[i])));
        q[i]=a[i];
        for(unsigned pass=0;pass<2;++pass)for(unsigned previous=0;previous<i;++previous) {
            const double coefficient=inner(q[i],q[previous]);r[previous][i]+=coefficient;
            for(std::size_t row=0;row<rows;++row)q[i][row]-=coefficient*q[previous][row];
        }
        double length=0;for(const auto x:q[i])length=std::hypot(length,x);
        if(!(length>0)||!std::isfinite(length))return false;
        r[i][i]=length;for(auto& x:q[i])x/=length;
    }
    std::vector<double> gramErrors,reconstruction;
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<2;++j) {
        long double sum=0,absolute=0;for(std::size_t row=0;row<rows;++row){const auto term=static_cast<long double>(q[i][row])*q[j][row];sum+=term;absolute+=std::abs(term);}
        gramErrors.push_back(upperPositive(std::abs(sum-(i==j?1:0))+roundGamma(2*rows+4)*absolute));
    }
    for(unsigned i=0;i<2;++i)for(std::size_t row=0;row<rows;++row) {
        long double value=a[i][row],absolute=std::abs(value);
        for(unsigned j=0;j<2;++j){const auto term=static_cast<long double>(q[j][row])*r[j][i];value-=term;absolute+=std::abs(term);}
        reconstruction.push_back(upperPositive(std::abs(value)+roundGamma(8)*absolute));
    }
    const double theta=vectorUpper(gramErrors),chi=vectorUpper(reconstruction);
    if(!(theta<1))return false;
    const std::array<std::array<double,2>,2> inverse{{{{1/r[0][0],-(r[0][1]/r[0][0])/r[1][1]}},{{0,1/r[1][1]}}}};
    std::vector<double> inverseEntries,inverseResidual;
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<2;++j) {
        inverseEntries.push_back(inverse[i][j]);
        long double sum=0,absolute=0;for(unsigned k=0;k<2;++k){const auto term=static_cast<long double>(r[i][k])*inverse[k][j];sum+=term;absolute+=std::abs(term);}
        inverseResidual.push_back(upperPositive(std::abs(sum-(i==j?1:0))+roundGamma(8)*absolute));
    }
    const double delta=vectorUpper(inverseResidual),inverseNorm=vectorUpper(inverseEntries);
    if(!(delta<1)||!(inverseNorm>0)||!std::isfinite(inverseNorm))return false;
    const long double approximate=std::sqrt(1-static_cast<long double>(theta))*(1-delta)/inverseNorm;
    const double singularLower=std::nextafter(static_cast<double>(approximate-chi-roundGamma(16)*std::abs(approximate)),-infinity);
    const double eta=vectorUpper(errors);
    if(!(singularLower>eta))return false;
    auto witness=y;
    for(const auto& direction:q) {
        const auto coefficient=inner(y,direction);
        for(std::size_t row=0;row<rows;++row)witness[row]-=coefficient*direction[row];
    }
    const double initialNorm=vectorUpper(witness);if(!(initialNorm>0)||!std::isfinite(initialNorm))return false;
    for(auto& x:witness)x/=initialNorm;
    const double witnessNorm=vectorUpper(witness),left=absoluteDotLower(witness,y);
    const std::vector<double> leakage{absoluteDotUpper(witness,a[0]),absoluteDotUpper(witness,a[1])};
    const double yNorm=vectorUpper(y),coefficientNorm=upperPositive((static_cast<long double>(yNorm)+targetError+allowedNorm)/(singularLower-eta));
    const long double right=static_cast<long double>(witnessNorm)*(allowedNorm+targetError)+
        (vectorUpper(leakage)+witnessNorm*eta)*coefficientNorm;
    return std::isfinite(left)&&left>upperPositive(right,64);
}

struct Basis {std::array<std::vector<double>,2> raw,projected;bool sourceRelativeGround=false;double raw0DotUnif=0,raw0DotTran=0;bool hasRaw0Dots=false;};
struct Fit {double cost=infinity,background=0,source=0;};
struct SourceWave {std::array<double,6> shape{};unsigned branch=0;std::vector<double> raw;};
enum class RegionalOperator {LegacyV2,ConicV4,ConicFastV5};

// Private per-Inverse worker pool for pure-optics V5 phase batches.
// Per-worker cache-line-padded slots with hybrid short spin-then-park avoid
// OS condition-variable wakeups across thousands of tight sub-millisecond
// prepare()/regional() calls, never wake idle helpers, and strictly join all
// worker threads before infer() returns.
class PhasePool {
public:
    static constexpr unsigned maximumHelpers=15u;
    ~PhasePool() {
        for(std::size_t i=0;i<threads_.size();++i) {
            slots_[i].stop.store(true,std::memory_order_seq_cst);
            {
                std::lock_guard<std::mutex> lock(slots_[i].mutex);
            }
            slots_[i].wake.notify_one();
        }
        for(auto& thread:threads_)if(thread.joinable())thread.join();
    }
    bool syncEnvironment() noexcept {
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
        const unsigned curCsr=_mm_getcsr();
#else
        const unsigned curCsr=0u;
#endif
#if defined(__GNUC__) && (defined(__i386__) || defined(__x86_64__))
        unsigned short curCw=0u;__asm__ __volatile__("fnstcw %0":"=m"(curCw));
#else
        const unsigned short curCw=0u;
#endif
        if(envValid_&&curCsr==csr_&&curCw==cw_)return true;
        if(std::fegetenv(&env_)!=0)return false;
        csr_=curCsr;
        cw_=curCw;
        envValid_=true;
        ++envEpoch_;
        return true;
    }
    template<typename Fn>
    void run(unsigned workers,Fn& fn) {
        if(workers<=1){fn(0);return;}
        const unsigned helpers=std::min<unsigned>(workers-1u,maximumHelpers);
        while(threads_.size()<helpers) {
            const unsigned idx=static_cast<unsigned>(threads_.size());
            try {threads_.emplace_back(&PhasePool::loop,this,idx);}
            catch(const std::system_error&){break;}
        }
        if(threads_.empty()){fn(0);return;}
        const unsigned useHelpers=std::min<unsigned>(helpers,static_cast<unsigned>(threads_.size()));
        const auto invoke=[](const void* context,unsigned id) noexcept {(*static_cast<const Fn*>(context))(id);};
        fn_=invoke;
        context_=&fn;
        std::array<std::uint64_t,maximumHelpers> targets{};
        for(unsigned i=0;i<useHelpers;++i) {
            auto& slot=slots_[i];
            const std::uint64_t nextGen=slot.workGen.load(std::memory_order_relaxed)+1u;
            targets[i]=nextGen;
            slot.workGen.store(nextGen,std::memory_order_seq_cst);
            if(slot.parked.load(std::memory_order_seq_cst)) {
                {
                    std::lock_guard<std::mutex> lock(slot.mutex);
                }
                slot.wake.notify_one();
            }
        }
        fn(0);
        for(unsigned i=0;i<useHelpers;++i) {
            auto& slot=slots_[i];
            const std::uint64_t target=targets[i];
            unsigned spin=0;
            while(slot.doneGen.load(std::memory_order_acquire)!=target) {
                if(spin<256u) {
                    ++spin;
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
                    _mm_pause();
#endif
                } else {
                    std::this_thread::yield();
                }
            }
        }
    }
private:
    struct alignas(64) WorkerSlot {
        std::mutex mutex;
        std::condition_variable wake;
        std::atomic<std::uint64_t> workGen{0};
        std::atomic<std::uint64_t> doneGen{0};
        std::atomic<bool> parked{false};
        std::atomic<bool> stop{false};
    };
    void loop(unsigned idx) noexcept {
        auto& slot=slots_[idx];
        const unsigned id=idx+1u;
        std::uint64_t seen=0;
        std::uint64_t appliedEnvEpoch=0;
        for(;;) {
            std::uint64_t gen=slot.workGen.load(std::memory_order_acquire);
            if(gen==seen&&!slot.stop.load(std::memory_order_acquire)) {
                for(unsigned spin=0;spin<512u;++spin) {
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
                    _mm_pause();
#endif
                    gen=slot.workGen.load(std::memory_order_acquire);
                    if(gen!=seen||slot.stop.load(std::memory_order_acquire))break;
                }
                if(gen==seen&&!slot.stop.load(std::memory_order_acquire)) {
                    std::unique_lock<std::mutex> lock(slot.mutex);
                    slot.parked.store(true,std::memory_order_seq_cst);
                    slot.wake.wait(lock,[&]{
                        return slot.stop.load(std::memory_order_seq_cst)||
                            slot.workGen.load(std::memory_order_seq_cst)!=seen;
                    });
                    slot.parked.store(false,std::memory_order_relaxed);
                    gen=slot.workGen.load(std::memory_order_acquire);
                }
            }
            if(slot.stop.load(std::memory_order_acquire))return;
            if(gen==seen)continue;
            seen=gen;
            if(envValid_&&appliedEnvEpoch!=envEpoch_) {
                if(std::fesetenv(&env_)==0) {
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
                    _mm_setcsr(csr_);
#endif
#if defined(__GNUC__) && (defined(__i386__) || defined(__x86_64__))
                    __asm__ __volatile__("fldcw %0"::"m"(cw_));
#endif
                    appliedEnvEpoch=envEpoch_;
                }
            }
            if(fn_)fn_(context_,id);
            slot.doneGen.store(seen,std::memory_order_release);
        }
    }
    std::array<WorkerSlot,maximumHelpers> slots_{};
    std::vector<std::thread> threads_;
    void (*fn_)(const void*,unsigned)=nullptr;
    const void* context_=nullptr;
    bool envValid_=false;
    std::fenv_t env_{};
    unsigned csr_=0u;
    unsigned short cw_=0u;
    std::uint64_t envEpoch_=0u;
};

struct ColMajorReticle {
    bool ready=false;
    unsigned width=0,height=0;
    std::size_t samples=0;
    std::vector<double> weights;         // Packed column-major (solid/area)*(tw/exposure)
    std::vector<double> colPrefix;       // Packed inclusive prefix sums along each column
    std::vector<std::uint32_t> colOffsets; // size = samples * width
    std::vector<std::uint16_t> rowBegin;   // size = samples * width
    std::vector<std::uint16_t> rowEnd;     // size = samples * width
    conic_moments_v4::ColumnWeightsView view(std::size_t ti) const noexcept {
        const std::size_t base=ti*width;
        return {weights.data(),colOffsets.data()+base,rowBegin.data()+base,rowEnd.data()+base,width,height};
    }
};

struct SharedGroundSubKeyV5 {
    const void* colReticlePtr=nullptr;
    unsigned width=0,height=0,count=0,exposureSamples=0;
    std::array<std::uint64_t,9> bits{};
    bool operator==(const SharedGroundSubKeyV5& o) const noexcept {
        return colReticlePtr==o.colReticlePtr&&width==o.width&&height==o.height&&
            count==o.count&&exposureSamples==o.exposureSamples&&bits==o.bits;
    }
};
struct SharedGroundSubHashV5 {
    std::size_t operator()(const SharedGroundSubKeyV5& k) const noexcept {
        std::uint64_t h=reinterpret_cast<std::uintptr_t>(k.colReticlePtr);
        h^=(static_cast<std::uint64_t>(k.width)<<32)^k.height;
        h^=(static_cast<std::uint64_t>(k.count)<<16)^k.exposureSamples;
        for(const auto b:k.bits) {
            std::uint64_t x=b+0x9e3779b97f4a7c15ull;
            x=(x^(x>>30))*0xbf58476d1ce4e5b9ull;
            x=(x^(x>>27))*0x94d049bb133111ebull;
            h^=x+(h<<6)+(h>>2);
        }
        return static_cast<std::size_t>(h);
    }
};
class SharedGroundSubCacheV5 {
public:
    static SharedGroundSubKeyV5 makeKey(const void* colReticlePtr,const ThermalImageConfigV1& p,
        unsigned count,const V& forward,const V& up,double cutoff) noexcept {
        SharedGroundSubKeyV5 k;
        k.colReticlePtr=colReticlePtr;
        k.width=p.width;k.height=p.height;k.count=count;k.exposureSamples=p.exposureSamples;
        const double raw[9]={p.pixelPitchRad,p.psfSigmaRad,forward.x,forward.y,forward.z,up.x,up.y,up.z,cutoff};
        double norm[9];
        for(unsigned i=0u;i<9u;++i)norm[i]=(raw[i]==0.0)?0.0:raw[i];
        std::memcpy(k.bits.data(),norm,sizeof(norm));
        return k;
    }
    static bool lookup(const SharedGroundSubKeyV5& key,std::vector<double>& out) {
        auto& inst=instance();
        std::lock_guard<std::mutex> lock(inst.mtx_);
        const auto it=inst.map_.find(key);
        if(it==inst.map_.end())return false;
        out=*it->second;
        return true;
    }
    static void store(const SharedGroundSubKeyV5& key,const std::vector<double>& sub) {
        auto val=std::make_shared<std::vector<double>>(sub);
        auto& inst=instance();
        std::lock_guard<std::mutex> lock(inst.mtx_);
        if(inst.map_.find(key)!=inst.map_.end())return;
        if(inst.order_.size()>=2048u) {
            inst.map_.erase(inst.order_.front());
            inst.order_.pop_front();
        }
        inst.order_.push_back(key);
        inst.map_.emplace(key,std::move(val));
    }
private:
    static SharedGroundSubCacheV5& instance() {
        static SharedGroundSubCacheV5 cache;
        return cache;
    }
    std::mutex mtx_;
    std::deque<SharedGroundSubKeyV5> order_;
    std::unordered_map<SharedGroundSubKeyV5,std::shared_ptr<const std::vector<double>>,SharedGroundSubHashV5> map_;
};

struct CachedOpticsData {
    const std::vector<double>* solidAnglesPtr=nullptr;
    const std::vector<double>* timeWeightsPtr=nullptr;
    bool sparseMaskReadyV5=false,powerOfTwoExposureV5=false;
    double invExposureV5=0;
    std::vector<std::size_t> sparseOffsetV5;
    std::vector<std::uint16_t> sparsePixelV5;
    std::vector<double> sparseSolidV5,sparseWeightV5;
    std::vector<double> rowFullWaveV5;
    std::vector<double> rowFullWavePrefixV5;
    std::vector<double> rowColPrefixV5;
    std::optional<source_wave_sum_v5::OpticsV5> sourceWaveOpticsV5;
    ColMajorReticle colReticleV5;
};

void populateCachedOpticsDataV5(const Optics& optics,CachedOpticsData& out) {
    out.solidAnglesPtr=&optics.solidAngles;
    out.timeWeightsPtr=&optics.timeWeights;
    const auto& c=optics.policy;
    const auto& p=c.detector;
    const unsigned count=c.samplesPerScan;
    const std::size_t pixels=static_cast<std::size_t>(p.width)*p.height;
    const double pixelArea=p.pixelPitchRad*p.pixelPitchRad;
    if(!ThermalReticleReceiverV1::validConfig(c)||optics.weights.size()!=pixels*count||
       optics.timeWeights.size()!=pixels*count*p.exposureSamples||optics.solidAngles.size()!=pixels)return;
    out.sourceWaveOpticsV5.emplace(optics.solidAngles,optics.timeWeights,p.width,p.height,count,p.exposureSamples,pixelArea);
    out.powerOfTwoExposureV5=p.exposureSamples>0&&(p.exposureSamples&(p.exposureSamples-1u))==0;
    out.invExposureV5=out.powerOfTwoExposureV5?(1.0/static_cast<double>(p.exposureSamples)):0.0;
    out.rowFullWaveV5.assign(static_cast<std::size_t>(p.height)*count,0.0);
    out.rowFullWavePrefixV5.assign(static_cast<std::size_t>(p.height+1u)*count,0.0);
    const std::size_t pCols=static_cast<std::size_t>(p.width)+1u;
    out.rowColPrefixV5.assign(static_cast<std::size_t>(p.height)*pCols*count,0.0);
    for(unsigned row=0;row<p.height;++row) {
        double* dst=out.rowFullWaveV5.data()+static_cast<std::size_t>(row)*count;
        const std::size_t rowBase=static_cast<std::size_t>(row)*p.width;
        double* rcRow=out.rowColPrefixV5.data()+static_cast<std::size_t>(row)*pCols*count;
        for(unsigned col=0;col<p.width;++col) {
            const std::size_t i=rowBase+col;
            const double s=optics.solidAngles[i]/pixelArea;
            const double* w=optics.weights.data()+i*count;
            const double* prevC=rcRow+static_cast<std::size_t>(col)*count;
            double* nextC=rcRow+static_cast<std::size_t>(col+1u)*count;
            for(unsigned j=0;j<count;++j) {
                const double term=s*w[j];
                dst[j]+=term;
                nextC[j]=prevC[j]+term;
            }
        }
        const double* prevR=out.rowFullWavePrefixV5.data()+static_cast<std::size_t>(row)*count;
        double* nextR=out.rowFullWavePrefixV5.data()+static_cast<std::size_t>(row+1u)*count;
        for(unsigned j=0;j<count;++j)nextR[j]=prevR[j]+dst[j];
    }
    if(pixels<=65535u&&
       std::all_of(optics.solidAngles.begin(),optics.solidAngles.end(),[](double v){return std::isfinite(v)&&v>=0;})&&
       std::all_of(optics.timeWeights.begin(),optics.timeWeights.end(),[](double v){return std::isfinite(v)&&v>=0;})) {
        const std::size_t subexposures=static_cast<std::size_t>(count)*p.exposureSamples;
        out.sparseOffsetV5.resize(subexposures+1,0);
        std::size_t totalNonzero=0;
        for(std::size_t ti=0;ti<subexposures;++ti) {
            const double* w=optics.timeWeights.data()+ti*pixels;
            for(std::size_t i=0;i<pixels;++i)if(w[i]!=0.0)++totalNonzero;
        }
        out.sparsePixelV5.reserve(totalNonzero);
        out.sparseSolidV5.reserve(totalNonzero);
        out.sparseWeightV5.reserve(totalNonzero);
        for(std::size_t ti=0;ti<subexposures;++ti) {
            out.sparseOffsetV5[ti]=out.sparsePixelV5.size();
            const double* w=optics.timeWeights.data()+ti*pixels;
            for(std::size_t i=0;i<pixels;++i)if(w[i]!=0.0) {
                out.sparsePixelV5.push_back(static_cast<std::uint16_t>(i));
                out.sparseSolidV5.push_back(optics.solidAngles[i]);
                out.sparseWeightV5.push_back(w[i]);
            }
        }
        out.sparseOffsetV5[subexposures]=out.sparsePixelV5.size();
        out.sparseMaskReadyV5=true;
        // Build compact column-major optical weights for direct V5 conic contraction.
        auto& cr=out.colReticleV5;
        cr.width=p.width;cr.height=p.height;cr.samples=subexposures;
        cr.colOffsets.assign(subexposures*p.width,0u);
        cr.rowBegin.assign(subexposures*p.width,static_cast<std::uint16_t>(p.height));
        cr.rowEnd.assign(subexposures*p.width,0u);
        std::size_t packedCount=0;
        for(std::size_t ti=0;ti<subexposures;++ti) {
            const double* w=optics.timeWeights.data()+ti*pixels;
            for(unsigned col=0;col<p.width;++col) {
                unsigned r0=p.height,r1=0u;
                for(unsigned row=0;row<p.height;++row) {
                    if(w[static_cast<std::size_t>(row)*p.width+col]!=0.0) {
                        if(row<r0)r0=row;
                        r1=row+1u;
                    }
                }
                const std::size_t idx=ti*p.width+col;
                cr.rowBegin[idx]=static_cast<std::uint16_t>(r0);
                cr.rowEnd[idx]=static_cast<std::uint16_t>(r1);
                if(r1>r0)packedCount+=(r1-r0);
            }
        }
        cr.weights.resize(packedCount);
        cr.colPrefix.resize(packedCount);
        const double invExpExact=1.0/static_cast<double>(p.exposureSamples);
        std::size_t cursor=0;
        for(std::size_t ti=0;ti<subexposures;++ti) {
            const double* w=optics.timeWeights.data()+ti*pixels;
            for(unsigned col=0;col<p.width;++col) {
                const std::size_t idx=ti*p.width+col;
                const unsigned r0=cr.rowBegin[idx],r1=cr.rowEnd[idx];
                cr.colOffsets[idx]=static_cast<std::uint32_t>(cursor);
                double runSum=0.0;
                for(unsigned row=r0;row<r1;++row) {
                    const std::size_t pix=static_cast<std::size_t>(row)*p.width+col;
                    const double val=(optics.solidAngles[pix]/pixelArea)*(w[pix]*invExpExact);
                    runSum+=val;
                    cr.weights[cursor]=val;
                    cr.colPrefix[cursor]=runSum;
                    ++cursor;
                }
            }
        }
        cr.ready=true;
    }
}
} // anonymous namespace

struct WorkerPool {
    PhasePool pool;
};

struct OpticsCache {
    CachedOpticsData data;
};

namespace {

class Inverse {
public:
    const Optics& optics;const ThermalReticleConfigV1& c;const ThermalImageConfigV1& p;
    const ThermalReticleResultV1& measured;ThermalReticleMovingDiagnostic diagnostic;
    const RegionalOperator regionalOperator;
    const bool exactCalibration=false;
    mutable LocalProfile profile;
    V forward,right,vertical,up;
    unsigned count;std::size_t pixels;
    double alpha,pixelArea,variance,halfX,halfY,low,high,cutStep,angularLattice,cutLattice,first,last;
    std::vector<double> data,uniform,transient,dark;
    double dataNorm,ut,tt,uu,det,remDotUnif=0,remDotTran=0,remSkyCoeff=0;
    struct Ground {
        double cutoff=0,cost=infinity,amplitude=0;
        double dotUnif=0,dotTran=0;
        std::vector<double> raw,wave;
        bool modeCandidate=false,hasRaw=false,hasDots=false;
    };
    std::vector<Ground> grounds;
    std::unordered_map<std::uint64_t,std::size_t> groundIndex;
    struct GroundFieldEntry {double cutoff=0;std::vector<double> field;};
    std::vector<GroundFieldEntry> groundFieldCache;
    std::optional<double> nativeGroundCutoff;std::vector<double> nativeGroundField;
    std::optional<Shape> lastShape;unsigned lastBranch=0;std::optional<Basis> lastBasis;
    std::optional<Shape> regionalShape;unsigned regionalBranch=0;
    std::vector<double> regionalPhases;std::vector<bool> regionalKnown;
    // At most one fixed-optics bank; signed cutoff identity controls reset.
    std::optional<double> conicCutoff;bool conicBankAttempted=false;
    std::unique_ptr<conic_moments_v4::Bank> conicBank;
    // Private pure-optics concurrency, independent of World stepping/RNG.
    static constexpr unsigned maximumPhaseWorkersV5=16;
    static constexpr std::size_t maximumPhaseBanksV5=512;
    static constexpr std::size_t maximumModePhaseBanksV5=512;
    std::size_t activeMaxPhaseBanksV5() const noexcept {return modeCache?maximumModePhaseBanksV5:maximumPhaseBanksV5;}
    struct CachedPhaseBank {
        double cutoff=0;
        std::shared_ptr<conic_moments_v4::Bank> bank;
        std::uint64_t warmedLo=0,warmedHi=0;
        bool columnWarmed(unsigned col) const noexcept {
            if(col<64u)return (warmedLo&(1ull<<col))!=0ull;
            if(col<128u)return (warmedHi&(1ull<<(col-64u)))!=0ull;
            return false;
        }
        void markWarmedRange(unsigned colBegin,unsigned colEnd) noexcept {
            for(unsigned col=colBegin;col<colEnd;++col) {
                if(col<64u)warmedLo|=(1ull<<col);
                else if(col<128u)warmedHi|=(1ull<<(col-64u));
            }
        }
    };
    std::vector<CachedPhaseBank> phaseBankCacheV5;
    std::optional<PhasePool> ownedPhasePoolV5;
    PhasePool& phasePoolV5;
    CachedOpticsData ownedOpticsDataV5;
    const CachedOpticsData* cachedOpticsV5=nullptr;
    std::array<conic_moments_v4::FieldWorkspace,maximumPhaseWorkersV5> phaseWorkspacesV5;
    conic_moments_v4::FieldWorkspace serialWorkspaceV5;
    bool sparseMaskReadyV5=false,powerOfTwoExposureV5=false;
    double invExposureV5=0;
    const std::vector<std::size_t>* sparseOffsetV5Ptr=nullptr;
    const std::vector<std::uint16_t>* sparsePixelV5Ptr=nullptr;
    const std::vector<double>* sparseSolidV5Ptr=nullptr;
    const std::vector<double>* sparseWeightV5Ptr=nullptr;
    const std::vector<double>* rowFullWaveV5Ptr=nullptr;
    const std::vector<double>* rowFullWavePrefixV5Ptr=nullptr;
    const std::vector<double>* rowColPrefixV5Ptr=nullptr;
    const source_wave_sum_v5::OpticsV5* sourceWaveOpticsV5=nullptr;
    const ColMajorReticle* colReticleV5Ptr=nullptr;
    std::unique_ptr<conic_moments_v4::GaussianMemo> gaussianMemoV5;
    bool subsetPrepared=false;std::vector<SubsetMap> subsetMaps;
    double backgroundPhaseBound=infinity,polePhaseBound=infinity,backgroundNormBound=infinity,projectionRoundFactor=infinity;
    bool modeCache=false;std::vector<SourceWave> sources;
    struct Trajectory {
        std::array<double,6> shape{};unsigned branch=0;RayPath path;
        std::vector<double> x,y;
        std::vector<double> levelMin,levelMax;
        std::vector<double> subexposureSource;
        double minimumLevel=infinity,maximumLevel=-infinity;
        std::vector<double> rawSource;
        std::vector<double> projectedSource;
        std::vector<conic_moments_v4::RegionMoments> precomputedRegions;
    };
    struct TrajKey {
        std::array<std::uint64_t,6> bits{};
        unsigned branch=0;
        bool operator==(const TrajKey& o) const noexcept {return branch==o.branch&&bits==o.bits;}
    };
    struct TrajKeyHash {
        std::size_t operator()(const TrajKey& k) const noexcept {
            std::uint64_t h=k.branch*0x9e3779b97f4a7c15ull;
            for(const auto b:k.bits) {
                std::uint64_t x=b+0x9e3779b97f4a7c15ull;
                x=(x^(x>>30))*0xbf58476d1ce4e5b9ull;
                x=(x^(x>>27))*0x94d049bb133111ebull;
                h^=x+(h<<6)+(h>>2);
            }
            return static_cast<std::size_t>(h);
        }
    };
    static TrajKey makeTrajKeyV5(const std::array<double,6>& key,unsigned branch) noexcept {
        TrajKey out;out.branch=branch;
        for(unsigned i=0;i<6;++i)std::memcpy(&out.bits[i],&key[i],sizeof(std::uint64_t));
        return out;
    }
    struct GroundSubCache {
        double cutoff=0;
        std::vector<double> subexposure;
        std::vector<unsigned char> tiKnown;
        bool allKnown=false;
    };
    std::vector<GroundSubCache> groundSubCacheV5;
    struct GroundDerivCache {
        double cutoff=0;
        std::vector<double> dWave; // size = count (nuisance projected)
    };
    std::vector<GroundDerivCache> groundDerivCacheV5;
    struct JacWorkerScratch {
        Trajectory traj;
        std::vector<double> raw0,u,v;
    };
    std::array<JacWorkerScratch,maximumPhaseWorkersV5> jacScratchV5;
    std::array<Trajectory,12> jacTrajsV5;
    std::array<std::vector<double>,14> jacSlotUV5;
    std::vector<double> jacSubPhaseValsV5;
    static constexpr std::size_t maximumTrajectoryCacheV5=16;
    std::vector<std::unique_ptr<Trajectory>> trajectoryCache;
    static constexpr std::size_t maximumModeTrajectoriesV5=1024;
    std::vector<std::unique_ptr<Trajectory>> modeTrajectories;
    std::unordered_map<TrajKey,Trajectory*,TrajKeyHash> modeTrajMap;
    std::optional<Shape> priorStart;
    double nullCost=infinity,nullCutoff=0,nullAmplitude=0;
    std::size_t maximumGrounds;
    struct Null {double cutoff,cost,amplitude;};std::vector<Null> nullMinima;
    Inverse(const Optics& o,const ThermalReticleResultV1& input,V pointing,V ownUp,RegionalOperator operation,
            const ThermalReticleMeasuredPrior* prior=nullptr,bool exactCalib=false):
        optics(o),c(o.policy),p(c.detector),measured(input),regionalOperator(operation),exactCalibration(exactCalib),forward(unit(pointing)),up(unit(ownUp)),count(c.samplesPerScan),
        pixels(static_cast<std::size_t>(p.width)*p.height),alpha(-std::expm1(-1/(c.frequencyHz*count*p.pixelResponseTimeS))),
        pixelArea(p.pixelPitchRad*p.pixelPitchRad),variance(input.varianceBoundElectrons2),
        halfX(.5*p.width*p.pixelPitchRad),halfY(.5*p.height*p.pixelPitchRad),
        low(0),high(0),cutStep(0),angularLattice(p.pixelPitchRad/std::ldexp(1.,18)),cutLattice(0),first(0),last(0),
        data(input.measuredElectrons),dataNorm(0),ut(0),tt(0),uu(0),det(0),
        phasePoolV5(o.workerPool?o.workerPool->pool:ownedPhasePoolV5.emplace()),
        maximumGrounds(0) {
        profile.conicVersion=regionalOperator==RegionalOperator::ConicFastV5?5u:
            regionalOperator==RegionalOperator::ConicV4?4u:2u;
        // Explicit V5 only. LegacyV2 and ConicV4 keep the old dense source operator.
        if(regionalOperator==RegionalOperator::ConicFastV5) {
            if(o.opticsCache&&o.opticsCache->data.solidAnglesPtr==&o.solidAngles&&
               o.opticsCache->data.timeWeightsPtr==&o.timeWeights) {
                cachedOpticsV5=&o.opticsCache->data;
            } else {
                populateCachedOpticsDataV5(o,ownedOpticsDataV5);
                cachedOpticsV5=&ownedOpticsDataV5;
            }
            sparseMaskReadyV5=cachedOpticsV5->sparseMaskReadyV5;
            powerOfTwoExposureV5=cachedOpticsV5->powerOfTwoExposureV5;
            invExposureV5=cachedOpticsV5->invExposureV5;
            sparseOffsetV5Ptr=&cachedOpticsV5->sparseOffsetV5;
            sparsePixelV5Ptr=&cachedOpticsV5->sparsePixelV5;
            sparseSolidV5Ptr=&cachedOpticsV5->sparseSolidV5;
            sparseWeightV5Ptr=&cachedOpticsV5->sparseWeightV5;
            rowFullWaveV5Ptr=&cachedOpticsV5->rowFullWaveV5;
            rowFullWavePrefixV5Ptr=&cachedOpticsV5->rowFullWavePrefixV5;
            rowColPrefixV5Ptr=&cachedOpticsV5->rowColPrefixV5;
            sourceWaveOpticsV5=cachedOpticsV5->sourceWaveOpticsV5?&*cachedOpticsV5->sourceWaveOpticsV5:nullptr;
            colReticleV5Ptr=(!exactCalibration&&cachedOpticsV5->colReticleV5.ready)?&cachedOpticsV5->colReticleV5:nullptr;
        }
        right=unit(cross(forward,up));if(norm(right)<.5)right=unit(cross(forward,std::abs(forward.z)<.9?V{0,0,1}:V{0,1,0}));
        vertical=unit(cross(right,forward));
        const double margin=9*p.psfSigmaRad;
        const double radius=std::atan(std::hypot(std::tan(std::min(1.55,halfX+margin)),std::tan(std::min(1.55,halfY+margin))));
        const double tilt=std::acos(std::clamp(dot(forward,up),-1.,1.));
        low=std::cos(std::min(3.14159265358979323846,tilt+radius));high=std::cos(std::max(0.,tilt-radius));
        cutStep=(high-low)/p.height;cutLattice=cutStep/std::ldexp(1.,18);
        first=input.exposureStartTimeS+.5/(c.frequencyHz*count)+p.integrationTimeS*(1./p.exposureSamples-.5);
        last=input.exposureStartTimeS+(count-.5)/(c.frequencyHz*count)+.5*p.integrationTimeS;
        project(data,optics.nuisance);dataNorm=inner(data,data);
        uniform=filter(optics.flat,alpha);for(auto& value:uniform)value/=pixelArea;
        transient.resize(count);dark.resize(count);double state=0;
        const double darkInput=static_cast<double>(pixels)*p.darkCurrentElectronsS*p.integrationTimeS;
        for(unsigned j=0;j<count;++j){transient[j]=std::pow(1-alpha,j+1);state+=alpha*(darkInput-state);dark[j]=state;}
        ut=inner(uniform,transient);tt=inner(transient,transient);uu=inner(uniform,uniform);det=uu*tt-ut*ut;
        {
            double ru=0.0,rt=0.0;
            for(unsigned j=0;j<count;++j) {
                const double r=measured.measuredElectrons[j]-dark[j];
                ru+=r*uniform[j];
                if(tt>0)rt+=r*transient[j];
            }
            remDotUnif=ru;remDotTran=rt;
            remSkyCoeff=(uu>0&&tt>=0&&!(tt>0&&!(det>128*epsilon*uu*tt)))
                ?(tt>0?(ru*tt-rt*ut)/det:ru/uu):std::numeric_limits<double>::quiet_NaN();
        }
        const auto coarse=static_cast<std::size_t>(p.height)+1,minima=coarse-coarse/3;
        if(prior&&std::isfinite(prior->captureTimeS)&&prior->captureTimeS>=0&&
           std::isfinite(prior->availableTimeS)&&prior->availableTimeS>=prior->captureTimeS&&
           prior->captureTimeS<input.measurementTimeS&&prior->availableTimeS<=input.exposureStartTimeS&&
           finite(prior->direction)&&norm(prior->direction)>0&&finite(prior->directionRate)&&
           std::isfinite(prior->widthRad)&&prior->widthRad>0&&prior->widthRad<=2*halfX&&
           std::isfinite(prior->heightRad)&&prior->heightRad>0&&prior->heightRad<=2*halfY&&
           std::isfinite(prior->cutoff)&&prior->cutoff>=low&&prior->cutoff<=high) {
            const auto projectRay=[&](double epochS)->std::optional<std::array<double,2>> {
                const auto predicted=add(prior->direction,scale(prior->directionRate,epochS-prior->captureTimeS));
                if(!finite(predicted)||!(norm(predicted)>0))return std::nullopt;
                const auto dir=unit(predicted);const double front=dot(forward,dir);
                const double px=std::atan2(dot(right,dir),front),py=std::atan2(dot(vertical,dir),front);
                if(!(front>0)||std::abs(px)>halfX||std::abs(py)>halfY)return std::nullopt;
                return std::array<double,2>{{px,py}};
            };
            const auto pFirst=projectRay(first),pLast=projectRay(last);
            if(pFirst&&pLast) {
                const Shape candidate=quantize({{(*pFirst)[0],(*pFirst)[1],(*pLast)[0],(*pLast)[1],
                    prior->widthRad,prior->heightRad,prior->cutoff}});
                if(path(candidate,0))priorStart=candidate;
            }
        }
        // One retained measured static proposal plus2branches*5null basins;
        //64iterations*2cut derivatives+12trials per independent start.
        // Selected plus at most11local-basin covariances add2each before a finite snapshot. Every snapshot
        // cutoff can add its two neighbours, shared by all branch/reflections.
        // Up to5explicit initial cutoffs may need their canonical lattice
        // representation in addition to the source static-proposal value.
        // A valid causal measured prior adds at most 3 roll-rotated extent
        // starts across 2 cutoffs (priorCutoff and nullCutoff: 6 independent
        // starts) and 1 explicit initial cutoff; no-prior count is exact old.
        const std::size_t extraStarts=priorStart?6u:0u;
        const std::size_t extraCutoffs=priorStart?1u:0u;
        maximumGrounds=3*(coarse+36*minima+(5+extraCutoffs)+(11+extraStarts)*(1+64*(2+12))+2*(1+11+extraStarts));
        profile.readTime=input.timeS;profile.captureTime=input.measurementTimeS;profile.checkpoint("start");
        diagnostic.attempted=true;diagnostic.readTimeS=input.timeS;diagnostic.captureTimeS=input.measurementTimeS;
        diagnostic.firstStateTimeS=first;diagnostic.lastStateTimeS=last;
        diagnostic.firstPhotonTimeS=first-.5*p.integrationTimeS/p.exposureSamples;
        diagnostic.lastPhotonTimeS=last-.5*p.integrationTimeS/p.exposureSamples;
        diagnostic.degrees=static_cast<double>(count)-static_cast<double>(optics.nuisance.size())-9;
        const double nx=p.width*std::ldexp(1.,18)+1,ny=p.height*std::ldexp(1.,18)+1;
        diagnostic.logHypotheses=std::log(8.)+3*std::log(nx)+4*std::log(ny);
        diagnostic.evidenceThreshold=std::sqrt(p.detectionSigma*p.detectionSigma+2*diagnostic.logHypotheses);
        const double tail=.5*p.detectionSigma*p.detectionSigma;
        diagnostic.residualBound=diagnostic.degrees+2*std::sqrt(std::max(0.,diagnostic.degrees*tail))+2*tail;
    }
    const std::vector<double>* groundField(double cutoff) {
        LocalTimer timer(&profile,LocalProfile::FullGround);
        for(std::size_t idx=0;idx<groundFieldCache.size();++idx) {
            if(exactScalar(groundFieldCache[idx].cutoff,cutoff)) {
                if(idx!=0)std::rotate(groundFieldCache.begin(),groundFieldCache.begin()+static_cast<std::ptrdiff_t>(idx),
                    groundFieldCache.begin()+static_cast<std::ptrdiff_t>(idx+1));
                if(profile.enabled)++profile.groundHits;
                return &groundFieldCache[0].field;
            }
        }
        auto field=ThermalReticleReceiverV1::unitGroundFieldV1(p,forward,up,cutoff);if(!field)return nullptr;
        const std::size_t maxFields=modeCache?maximumModePhaseBanksV5:256u;
        if(groundFieldCache.size()>=maxFields)groundFieldCache.pop_back();
        groundFieldCache.insert(groundFieldCache.begin(),GroundFieldEntry{cutoff,std::move(*field)});
        return &groundFieldCache[0].field;
    }
    const std::vector<double>* originalGround(double cutoff) {
        if(nativeGroundCutoff&&*nativeGroundCutoff==cutoff&&std::signbit(*nativeGroundCutoff)==std::signbit(cutoff))return &nativeGroundField;
        ThermalSceneFrameV1 hypothesis;hypothesis.up=unit(up);hypothesis.groundHorizonCosine=cutoff;hypothesis.groundRadianceWm2Sr=1;
        auto optical=p;optical.exposureSamples=1;
        // Match the normalization performed inside unitGroundFieldV1 exactly.
        auto ground=ThermalImageReceiverV1::incidentFieldV1(hypothesis,unit(forward),optical);
        if(!ground)return nullptr;
        nativeGroundCutoff=cutoff;nativeGroundField=std::move(ground->radiance);return &nativeGroundField;
    }
    std::vector<double> wave(const std::vector<double>& field) const {
        LocalTimer timer(&profile,LocalProfile::GroundWave);
        return waveStateless(field);
    }
    template<class Fn>
    void runPoolOrSerial(unsigned workers,const Fn& fn) {
        if(workers<=1u)fn(0u);
        else phasePoolV5.run(workers,fn);
    }
    std::vector<double> waveStateless(const std::vector<double>& field) const {
        std::vector<double> result(count,0);
        double* dst=result.data();
        if(rowFullWaveV5Ptr&&!rowFullWaveV5Ptr->empty()&&field.size()==pixels) {
            const double* fPtr=field.data();
            const double* rwPtr=rowFullWaveV5Ptr->data();
            const double* rwPrefPtr=(rowFullWavePrefixV5Ptr&&!rowFullWavePrefixV5Ptr->empty())?rowFullWavePrefixV5Ptr->data():nullptr;
            const double* rcPrefPtr=(rowColPrefixV5Ptr&&!rowColPrefixV5Ptr->empty())?rowColPrefixV5Ptr->data():nullptr;
            const std::size_t pCols=static_cast<std::size_t>(p.width)+1u;
            unsigned onesStart=p.height;
            const auto flushOnes=[&](unsigned rowEnd) noexcept {
                if(onesStart<rowEnd) {
                    if(rwPrefPtr&&rowEnd-onesStart>=2u) {
                        waveAddDiffExactV5(dst,rwPrefPtr+static_cast<std::size_t>(rowEnd)*count,
                            rwPrefPtr+static_cast<std::size_t>(onesStart)*count,count);
                    } else {
                        for(unsigned r=onesStart;r<rowEnd;++r)
                            waveAddExactV5(dst,rwPtr+static_cast<std::size_t>(r)*count,count);
                    }
                    onesStart=p.height;
                }
            };
            for(unsigned row=0;row<p.height;++row) {
                const std::size_t rowBase=static_cast<std::size_t>(row)*p.width;
                const double* fRow=fPtr+rowBase;
                const double f0=fRow[0];
                bool allEqual=true;
                for(unsigned col=1;col<p.width;++col)if(fRow[col]!=f0){allEqual=false;break;}
                if(allEqual) {
                    if(f0==1.0) {
                        if(onesStart==p.height)onesStart=row;
                        continue;
                    }
                    flushOnes(row);
                    if(f0==0.0)continue;
                    waveScaledAddExactV5(dst,rwPtr+static_cast<std::size_t>(row)*count,f0,count);
                    continue;
                }
                flushOnes(row);
                const std::size_t rcRowOff=static_cast<std::size_t>(row)*pCols;
                for(unsigned col=0;col<p.width;) {
                    const double f=fRow[col];
                    if(f==0.0){++col;continue;}
                    if(f==1.0&&rcPrefPtr) {
                        unsigned cEnd=col+1u;
                        while(cEnd<p.width&&fRow[cEnd]==1.0)++cEnd;
                        if(cEnd-col>=2u) {
                            waveAddDiffExactV5(dst,rcPrefPtr+(rcRowOff+cEnd)*count,rcPrefPtr+(rcRowOff+col)*count,count);
                            col=cEnd;
                            continue;
                        }
                    }
                    const std::size_t i=rowBase+col;
                    const double s=f*optics.solidAngles[i]/pixelArea;
                    const double* w=optics.weights.data()+i*count;
                    waveScaledAddExactV5(dst,w,s,count);
                    ++col;
                }
            }
            flushOnes(p.height);
            return filter(std::move(result),alpha);
        }
        for(std::size_t i=0;i<field.size();++i) {
            const double f=field[i];
            if(f==0)continue;
            const double s=f*optics.solidAngles[i]/pixelArea;
            const double* w=optics.weights.data()+i*count;
            waveScaledAddExactV5(dst,w,s,count);
        }
        return filter(std::move(result),alpha);
    }
    std::optional<std::array<double,2>> rawSky(const std::vector<double>& component) const {
        if(!(uu>0)||!(tt>=0)||(tt>0&&!(det>128*epsilon*uu*tt)))return std::nullopt;
        const double compUnif=inner(component,uniform);
        const double compTran=tt>0?inner(component,transient):0.0;
        const double compCoeff=tt>0?(compUnif*tt-compTran*ut)/det:compUnif/uu;
        return std::array<double,2>{{remSkyCoeff,compCoeff}};
    }
    std::optional<std::array<double,2>> skyFromDots(double compUnif,double compTran) const noexcept {
        if(!(uu>0)||!(tt>=0)||(tt>0&&!(det>128*epsilon*uu*tt))||!std::isfinite(remSkyCoeff))return std::nullopt;
        const double compCoeff=tt>0?(compUnif*tt-compTran*ut)/det:compUnif/uu;
        return std::array<double,2>{{remSkyCoeff,compCoeff}};
    }
    bool ensureGroundRaw(const Ground* gPtr) {
        if(!gPtr)return false;
        auto& g=*const_cast<Ground*>(gPtr);
        if(g.hasRaw&&g.raw.size()==count)return true;
        bool fastWaveOk=false;
        if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&optics.fastGroundRawWave) {
            thread_local std::vector<double> tlGroundScratch;
            fastWaveOk=optics.fastGroundRawWave(forward,up,g.cutoff,tlGroundScratch,g.raw);
        }
        if(!fastWaveOk) {
            const auto* field=groundField(g.cutoff);if(!field){diagnostic.refusal=22;return false;}
            g.raw=wave(*field);
        }
        g.hasRaw=true;
        if(!g.hasDots) {
            g.dotUnif=inner(g.raw,uniform);
            g.dotTran=tt>0?inner(g.raw,transient):0.0;
            g.hasDots=true;
        }
        return true;
    }
    static std::uint64_t cutoffBits(double cutoff) noexcept {
        std::uint64_t bits=0;std::memcpy(&bits,&cutoff,sizeof(bits));return bits;
    }
    const Ground* calibration(double cutoff,bool recordModeCutoff=true) {
        const auto key=cutoffBits(cutoff);
        {LocalTimer timer(&profile,LocalProfile::Lookup);
        if(profile.enabled)++profile.probes;
        if(const auto found=groundIndex.find(key);found!=groundIndex.end()){
            if(profile.enabled)++profile.hits;
            if(recordModeCutoff)grounds[found->second].modeCandidate=true;
            return &grounds[found->second];
        }}
        if(grounds.size()>=maximumGrounds){diagnostic.refusal=21;return nullptr;}
        Ground item;item.cutoff=cutoff;
        bool fastProjOk=false;
        if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()) {
            if(optics.nullMemo&&optics.nullMemo->count==count) {
                if(const auto it=optics.nullMemo->index.find(key);it!=optics.nullMemo->index.end()) {
                    const std::size_t idx=it->second;
                    item.wave.assign(optics.nullMemo->waves.data()+idx*count,
                        optics.nullMemo->waves.data()+(idx+1u)*count);
                    item.dotUnif=optics.nullMemo->dotUnif[idx];
                    item.dotTran=optics.nullMemo->dotTran[idx];
                    item.hasDots=true;item.hasRaw=false;
                    fastProjOk=true;
                }
            }
            if(!fastProjOk&&optics.fastGroundProjectedNull) {
                LocalTimer timer(&profile,LocalProfile::GroundWave);
                thread_local std::vector<double> tlGroundScratch;
                item.wave.resize(count);
                fastProjOk=optics.fastGroundProjectedNull(forward,up,cutoff,tlGroundScratch,item.wave.data(),item.dotUnif,item.dotTran);
                if(fastProjOk){item.hasDots=true;item.hasRaw=false;}
            }
        }
        if(!fastProjOk) {
            bool fastWaveOk=false;
            if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&optics.fastGroundRawWave) {
                LocalTimer timer(&profile,LocalProfile::GroundWave);
                thread_local std::vector<double> tlGroundScratch;
                fastWaveOk=optics.fastGroundRawWave(forward,up,cutoff,tlGroundScratch,item.raw);
            }
            if(!fastWaveOk) {
                const auto* field=groundField(cutoff);if(!field){diagnostic.refusal=22;return nullptr;}
                item.raw=wave(*field);
            }
            item.hasRaw=true;
            item.dotUnif=inner(item.raw,uniform);
            item.dotTran=tt>0?inner(item.raw,transient):0.0;
            item.hasDots=true;
            item.wave=item.raw;project(item.wave,optics.nuisance);
        }
        item.modeCandidate=recordModeCutoff;
        groundIndex.emplace(key,grounds.size());
        grounds.push_back(std::move(item));auto& added=grounds.back();diagnostic.calibrations=grounds.size();
        const double norm2=inner(added.wave,added.wave);
        if(norm2>128*epsilon)if(const auto sky=skyFromDots(added.dotUnif,added.dotTran)) {
            const auto physical=ThermalReticleReceiverV1::physicalBackgroundAmplitudeV1((*sky)[0],(*sky)[1],inner(data,added.wave)/norm2);
            if(physical) {
                added.amplitude=*physical;added.cost=0;
                for(unsigned j=0;j<count;++j){const double r=data[j]-added.amplitude*added.wave[j];added.cost+=r*r;}
                if(added.cost<nullCost){nullCost=added.cost;nullCutoff=cutoff;nullAmplitude=added.amplitude;}
            }
        }
        return &added;
    }
    bool evaluateGroundStateless(double cutoff,Ground& out) const {
        out.cutoff=cutoff;
        bool fastProjOk=false;
        if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()) {
            if(optics.nullMemo&&optics.nullMemo->count==count) {
                const auto key=cutoffBits(cutoff);
                if(const auto it=optics.nullMemo->index.find(key);it!=optics.nullMemo->index.end()) {
                    const std::size_t idx=it->second;
                    out.wave.assign(optics.nullMemo->waves.data()+idx*count,
                        optics.nullMemo->waves.data()+(idx+1u)*count);
                    out.dotUnif=optics.nullMemo->dotUnif[idx];
                    out.dotTran=optics.nullMemo->dotTran[idx];
                    out.hasDots=true;out.hasRaw=false;
                    fastProjOk=true;
                }
            }
            if(!fastProjOk&&optics.fastGroundProjectedNull) {
                thread_local std::vector<double> tlGroundScratch;
                out.wave.resize(count);
                fastProjOk=optics.fastGroundProjectedNull(forward,up,cutoff,tlGroundScratch,out.wave.data(),out.dotUnif,out.dotTran);
                if(fastProjOk){out.hasDots=true;out.hasRaw=false;}
            }
        }
        if(!fastProjOk) {
            bool fastWaveOk=false;
            if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&optics.fastGroundRawWave) {
                thread_local std::vector<double> tlGroundScratch;
                fastWaveOk=optics.fastGroundRawWave(forward,up,cutoff,tlGroundScratch,out.raw);
            }
            if(!fastWaveOk) {
                auto field=ThermalReticleReceiverV1::unitGroundFieldV1(p,forward,up,cutoff);
                if(!field)return false;
                out.raw=waveStateless(*field);
            }
            out.hasRaw=true;
            out.dotUnif=inner(out.raw,uniform);
            out.dotTran=tt>0?inner(out.raw,transient):0.0;
            out.hasDots=true;
            out.wave=out.raw;
            project(out.wave,optics.nuisance);
        }
        out.amplitude=0;out.cost=infinity;
        const double norm2=inner(out.wave,out.wave);
        if(norm2>128*epsilon)if(const auto sky=skyFromDots(out.dotUnif,out.dotTran)) {
            const auto physical=ThermalReticleReceiverV1::physicalBackgroundAmplitudeV1((*sky)[0],(*sky)[1],inner(data,out.wave)/norm2);
            if(physical) {
                out.amplitude=*physical;out.cost=0;
                for(unsigned j=0;j<count;++j){const double r=data[j]-out.amplitude*out.wave[j];out.cost+=r*r;}
            }
        }
        return true;
    }
    const Ground* commitEvaluatedGround(Ground&& item,bool recordModeCutoff) {
        const auto key=cutoffBits(item.cutoff);
        if(const auto found=groundIndex.find(key);found!=groundIndex.end()) {
            if(recordModeCutoff)grounds[found->second].modeCandidate=true;
            return &grounds[found->second];
        }
        if(grounds.size()>=maximumGrounds){diagnostic.refusal=21;return nullptr;}
        item.modeCandidate=recordModeCutoff;
        groundIndex.emplace(key,grounds.size());
        grounds.push_back(std::move(item));
        auto& added=grounds.back();
        diagnostic.calibrations=grounds.size();
        if(added.cost<nullCost){nullCost=added.cost;nullCutoff=added.cutoff;nullAmplitude=added.amplitude;}
        return &added;
    }
    bool nullSearch() {
        profile.checkpoint("null.begin");
        grounds.reserve(maximumGrounds);
        std::vector<Null> coarse;
        const unsigned nullMaxW=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()
            ?ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5):1u;
        const bool useParallelNull=(nullMaxW>=2u&&phasePoolV5.syncEnvironment());
        const unsigned nCoarse=p.height+1u;
        bool coarseDoneFromCache=false;
        if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&optics.fastCoarseNullTable) {
            std::vector<double> cWaves,cDotU,cDotT;
            std::vector<unsigned char> cOk;
            if(optics.fastCoarseNullTable(forward,up,low,high,cWaves,cDotU,cDotT,cOk)&&
               cOk.size()==nCoarse&&cWaves.size()==static_cast<std::size_t>(nCoarse)*count) {
                coarse.reserve(nCoarse);
                coarseDoneFromCache=true;
                for(unsigned row=0u;row<nCoarse;++row) {
                    const double cut=low+(high-low)*row/p.height;
                    const bool keepCoarse=(row%4u==0u||row==p.height);
                    if(cOk[row]) {
                        Ground item;item.cutoff=cut;
                        item.wave.assign(cWaves.data()+static_cast<std::size_t>(row)*count,
                            cWaves.data()+static_cast<std::size_t>(row+1u)*count);
                        item.dotUnif=cDotU[row];item.dotTran=cDotT[row];
                        item.hasDots=true;item.hasRaw=false;
                        const double norm2=inner(item.wave,item.wave);
                        if(norm2>128*epsilon)if(const auto sky=skyFromDots(item.dotUnif,item.dotTran)) {
                            const auto physical=ThermalReticleReceiverV1::physicalBackgroundAmplitudeV1((*sky)[0],(*sky)[1],inner(data,item.wave)/norm2);
                            if(physical) {
                                item.amplitude=*physical;item.cost=0.0;
                                for(unsigned j=0u;j<count;++j){const double r=data[j]-item.amplitude*item.wave[j];item.cost+=r*r;}
                            }
                        }
                        const auto* committed=commitEvaluatedGround(std::move(item),keepCoarse);
                        if(!committed)return false;
                        coarse.push_back({committed->cutoff,committed->cost,committed->amplitude});
                    } else {
                        const auto* committed=calibration(cut,keepCoarse);
                        if(!committed)return false;
                        coarse.push_back({committed->cutoff,committed->cost,committed->amplitude});
                    }
                }
            }
        }
        if(useParallelNull) {
            if(!coarseDoneFromCache) {
                std::vector<Ground> coarseEval(nCoarse);
                std::vector<std::uint8_t> coarseOk(nCoarse,0u);
                std::atomic<unsigned> nextRow{0u};
                const unsigned coarseWorkers=std::min(nullMaxW,nCoarse);
                const auto tCoarse0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                const auto coarseWork=[&](unsigned) noexcept {
                    while(true) {
                        const unsigned row=nextRow.fetch_add(1u,std::memory_order_relaxed);
                        if(row>=nCoarse)break;
                        const double cut=low+(high-low)*row/p.height;
                        coarseOk[row]=evaluateGroundStateless(cut,coarseEval[row])?1u:0u;
                    }
                };
                phasePoolV5.run(coarseWorkers,coarseWork);
                if(profile.enabled) {
                    const double us=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tCoarse0).count();
                    profile.calls[LocalProfile::FullGround]+=nCoarse;
                    profile.calls[LocalProfile::GroundWave]+=nCoarse;
                    profile.micros[LocalProfile::FullGround]+=0.5*us;
                    profile.micros[LocalProfile::GroundWave]+=0.5*us;
                }
                coarse.reserve(nCoarse);
                for(unsigned row=0;row<nCoarse;++row) {
                    if(!coarseOk[row]){diagnostic.refusal=22;return false;}
                    const bool keepCoarse=(row%4u==0u||row==p.height);
                    const auto* item=commitEvaluatedGround(std::move(coarseEval[row]),keepCoarse);
                    if(!item)return false;
                    coarse.push_back({item->cutoff,item->cost,item->amplitude});
                }
            }
            std::vector<std::size_t> seedIndices;
            for(std::size_t i=0;i<coarse.size();++i) {
                const auto seed=coarse[i];
                const double left=i?coarse[i-1].cost:infinity,rightCost=i+1<coarse.size()?coarse[i+1].cost:infinity;
                if(!std::isfinite(seed.cost)||seed.cost>left||seed.cost>rightCost||!(seed.cost<left||seed.cost<rightCost))continue;
                seedIndices.push_back(i);
            }
            if(!seedIndices.empty()) {
                struct SeedRefine {
                    bool ok=true;
                    Null local{};
                    std::vector<Ground> evaluated;
                };
                std::vector<SeedRefine> refines(seedIndices.size());
                std::atomic<std::size_t> nextSeed{0u};
                const unsigned refineWorkers=std::min(nullMaxW,static_cast<unsigned>(seedIndices.size()));
                const auto tRef0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                const auto refineWork=[&](unsigned) noexcept {
                    while(true) {
                        const std::size_t si=nextSeed.fetch_add(1u,std::memory_order_relaxed);
                        if(si>=seedIndices.size())break;
                        auto& out=refines[si];
                        out.local=coarse[seedIndices[si]];
                        out.evaluated.reserve(36);
                        double step=cutStep;
                        for(unsigned level=0;level<18;++level) {
                            step*=.5;const double centre=out.local.cutoff;
                            for(const double sign:{-1.,1.}) {
                                const double cutoff=centre+sign*step;if(cutoff<low||cutoff>high)continue;
                                const auto key=cutoffBits(cutoff);
                                if(const auto found=groundIndex.find(key);found!=groundIndex.end()) {
                                    const auto& g=grounds[found->second];
                                    if(g.cost<out.local.cost)out.local={g.cutoff,g.cost,g.amplitude};
                                    continue;
                                }
                                Ground g;
                                if(!evaluateGroundStateless(cutoff,g)){out.ok=false;return;}
                                if(g.cost<out.local.cost)out.local={g.cutoff,g.cost,g.amplitude};
                                out.evaluated.push_back(std::move(g));
                            }
                        }
                    }
                };
                phasePoolV5.run(refineWorkers,refineWork);
                if(profile.enabled) {
                    const double us=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tRef0).count();
                    std::size_t totalEv=0;for(const auto& r:refines)totalEv+=r.evaluated.size();
                    profile.calls[LocalProfile::FullGround]+=totalEv;
                    profile.calls[LocalProfile::GroundWave]+=totalEv;
                    profile.micros[LocalProfile::FullGround]+=0.5*us;
                    profile.micros[LocalProfile::GroundWave]+=0.5*us;
                }
                for(std::size_t si=0;si<seedIndices.size();++si) {
                    auto& ref=refines[si];
                    if(!ref.ok){diagnostic.refusal=22;return false;}
                    for(auto& g:ref.evaluated) {
                        if(!commitEvaluatedGround(std::move(g),false))return false;
                    }
                    (void)calibration(ref.local.cutoff,true);
                    nullMinima.push_back(ref.local);
                }
            }
        } else {
            if(!coarseDoneFromCache) {
                for(unsigned row=0;row<=p.height;++row) {
                    const bool keepCoarse=(row%4u==0u||row==p.height);
                    const auto* item=calibration(low+(high-low)*row/p.height,keepCoarse);if(!item)return false;
                    coarse.push_back({item->cutoff,item->cost,item->amplitude});
                }
            }
            for(std::size_t i=0;i<coarse.size();++i) {
                const auto seed=coarse[i];const double left=i?coarse[i-1].cost:infinity,rightCost=i+1<coarse.size()?coarse[i+1].cost:infinity;
                if(!std::isfinite(seed.cost)||seed.cost>left||seed.cost>rightCost||!(seed.cost<left||seed.cost<rightCost))continue;
                auto local=seed;double step=cutStep;
                for(unsigned level=0;level<18;++level) {
                    step*=.5;const double centre=local.cutoff;
                    for(const double sign:{-1.,1.}) {
                        const double cutoff=centre+sign*step;if(cutoff<low||cutoff>high)continue;
                        const auto* item=calibration(cutoff,false);if(!item)return false;
                        if(item->cost<local.cost)local={item->cutoff,item->cost,item->amplitude};
                    }
                }
                (void)calibration(local.cutoff,true);
                nullMinima.push_back(local);
            }
        }
        if(std::isfinite(nullCost))(void)calibration(nullCutoff,true);
        std::stable_sort(nullMinima.begin(),nullMinima.end(),[](const Null& a,const Null& b){return a.cost<b.cost;});
        profile.checkpoint("null.end",nullCost/variance);
        return std::isfinite(nullCost);
    }
    std::optional<RayPath> path(const Shape& q,unsigned branch) const {
        return endpointPath(opticalRay(q[0],q[1]),opticalRay(q[2],q[3]),first-measured.timeS,last-measured.timeS,p.integrationTimeS,branch);
    }
    V photonAtState(const RayPath& route,double relativeStateS) const {
        // Mirror BOTH normalizations in expose()->incidentFieldImplV1().
        // The outer scene is at subexposure end; the inner optical integration
        // samples back half its duration with the unchanged read derivative.
        return unit(subtract(directionAt(route,relativeStateS),scale(route.readDerivative,.5*p.integrationTimeS/p.exposureSamples)));
    }
    std::array<double,2> levelBounds(double x,double y,double width,double height) const {
        const double xl=std::tan(x-.5*width),xr=std::tan(x+.5*width),yl=std::tan(y-.5*height),yr=std::tan(y+.5*height);
        const double a=dot(forward,up),b=dot(right,up),d=dot(vertical,up);
        const double nlo=a+std::min(b*xl,b*xr)+std::min(d*yl,d*yr),nhi=a+std::max(b*xl,b*xr)+std::max(d*yl,d*yr);
        const auto nearest=[](double l,double r){return l<=0&&r>=0?0.:std::min(std::abs(l),std::abs(r));};
        const double dx=nearest(xl,xr),dy=nearest(yl,yr);
        const double dlo=std::sqrt(1+dx*dx+dy*dy),dhi=std::sqrt(1+std::max(xl*xl,xr*xr)+std::max(yl*yl,yr*yr));
        const double error=128*epsilon*(1+std::abs(a)+std::abs(b)+std::abs(d));
        return {{std::nextafter(nlo/(nlo>=0?dhi:dlo)-error,-infinity),std::nextafter(nhi/(nhi>=0?dlo:dhi)+error,infinity)}};
    }
    inline std::array<double,2> levelBoundsFastV5(double tx,double ty,double x,double y,double width,double height,
        double tanHw,double tanHh,double a,double b,double d,double errTerm) const noexcept {
        if(1.0-std::abs(tx)*tanHw<=0.05||1.0-std::abs(ty)*tanHh<=0.05)return levelBounds(x,y,width,height);
        const double xl=(tx-tanHw)/(1.0+tx*tanHw),xr=(tx+tanHw)/(1.0-tx*tanHw);
        const double yl=(ty-tanHh)/(1.0+ty*tanHh),yr=(ty+tanHh)/(1.0-ty*tanHh);
        const double bxl=b*xl,bxr=b*xr,dyl=d*yl,dyr=d*yr;
        const double nlo=a+(bxl<bxr?bxl:bxr)+(dyl<dyr?dyl:dyr);
        const double nhi=a+(bxl>bxr?bxl:bxr)+(dyl>dyr?dyl:dyr);
        const double dx=(xl<=0.0&&xr>=0.0)?0.0:std::min(std::abs(xl),std::abs(xr));
        const double dy=(yl<=0.0&&yr>=0.0)?0.0:std::min(std::abs(yl),std::abs(yr));
        const double dlo=std::sqrt(1.0+dx*dx+dy*dy);
        const double dhi=std::sqrt(1.0+std::max(xl*xl,xr*xr)+std::max(yl*yl,yr*yr));
        return {{std::nextafter(nlo/(nlo>=0.0?dhi:dlo)-errTerm,-infinity),
                 std::nextafter(nhi/(nhi>=0.0?dlo:dhi)+errTerm,infinity)}};
    }
    bool populateTrajectorySerialV5(const std::array<double,6>& key,unsigned branch,const RayPath& ray,
        const SourceWave* cachedSource,Trajectory& item) const {
        item.precomputedRegions.clear();
        item.shape=key;item.branch=branch;item.path=ray;
        item.minimumLevel=infinity;item.maximumLevel=-infinity;
        const auto samples=static_cast<std::size_t>(count)*p.exposureSamples;
        item.x.resize(samples);item.y.resize(samples);
        item.levelMin.resize(samples);item.levelMax.resize(samples);
        item.subexposureSource.assign(samples,0.0);
        if(!cachedSource)item.rawSource.assign(count,0.0);
        else item.rawSource=cachedSource->raw;
        if(ray.stationary) {
            const auto direction=photonAtState(ray,0.0);if(!(direction.x>0))return false;
            const double sx=std::atan2(direction.y,direction.x),sy=std::atan2(direction.z,direction.x);
            const auto levels=levelBounds(sx,sy,key[4],key[5]);
            std::fill(item.x.begin(),item.x.end(),sx);
            std::fill(item.y.begin(),item.y.end(),sy);
            std::fill(item.levelMin.begin(),item.levelMin.end(),levels[0]);
            std::fill(item.levelMax.begin(),item.levelMax.end(),levels[1]);
            item.minimumLevel=levels[0];item.maximumLevel=levels[1];
            item.rawSource=optics.staticSourceRaw({{key[0],key[1],key[4],key[5]}});
            item.projectedSource=item.rawSource;
            project(item.projectedSource,optics.nuisance);
            return true;
        }
        const double sigma=p.psfSigmaRad;
        const bool nearestArith=certifiedArithmeticV2();
        const bool useFastSourceSum=sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics()&&nearestArith;
        const bool useFastConicV5=!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&nearestArith;
        const auto& quinticPrepTbl=gaussianPrimQuinticV5();
        const auto gaussianPrimBitExact=[&](double z) noexcept -> double {
            if(useFastConicV5)return quinticPrepTbl.eval(z);
            if(nearestArith) {
                if(z>=9.5)return z;
                if(z<=-38.5)return 0.0;
            }
            return z*.5*std::erfc(-z/std::sqrt(2.))+std::exp(-.5*z*z)/std::sqrt(2.*3.14159265358979323846);
        };
        const auto fillAxisProb=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,double rMin,double rMax) {
            if(i0>i1)return;
            const double invSigmaPrep=1.0/sigma;
            if(extent==0.0) {
                bool hasPrev=false;double prevHi=0.0,prevCdf=0.0;
                const double invSqrt2Sigma=1.0/(std::sqrt(2.)*sigma);
                for(int idx=i0;idx<=i1;++idx) {
                    const unsigned u=static_cast<unsigned>(idx);
                    const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                    if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                    if(useFastConicV5) {
                        const double cLo=(hasPrev&&lo==prevHi)?prevCdf:quinticPrepTbl.evalCdf((lo-centre)*invSigmaPrep);
                        const double cHi=quinticPrepTbl.evalCdf((hi-centre)*invSigmaPrep);
                        hasPrev=true;prevHi=hi;prevCdf=cHi;
                        prob[u]=cHi>cLo?(cHi-cLo):0.0;
                    } else {
                        const double eLo=(hasPrev&&lo==prevHi)?prevCdf:std::erfc((centre-lo)*invSqrt2Sigma);
                        const double eHi=std::erfc((centre-hi)*invSqrt2Sigma);
                        hasPrev=true;prevHi=hi;prevCdf=eHi;
                        prob[u]=.5*(eHi-eLo);
                    }
                }
            } else {
                const double a=centre-.5*extent,b=centre+.5*extent;
                const auto integratedCdf=[&](double edge) noexcept -> double {
                    const double za=(edge-a)/sigma,zb=(edge-b)/sigma;
                    if(useFastConicV5)return sigma*quinticPrepTbl.evalDiff(za,zb);
                    if(nearestArith&&za>=9.5&&zb<=-9.5)return sigma*za;
                    return sigma*(gaussianPrimBitExact(za)-gaussianPrimBitExact(zb));
                };
                bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
                for(int idx=i0;idx<=i1;++idx) {
                    const unsigned u=static_cast<unsigned>(idx);
                    const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                    if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                    const double intLo=(hasPrev&&lo==prevHi)?prevInt:integratedCdf(lo);
                    const double intHi=integratedCdf(hi);
                    hasPrev=true;prevHi=hi;prevInt=intHi;
                    prob[u]=std::clamp(intHi-intLo,0.,std::min(b-a,hi-lo))/extent;
                }
            }
        };
        std::array<double,128> xProbArr{},yProbArr{};
        std::vector<double> xProbVec,yProbVec;
        double* xProb=xProbArr.data();double* yProb=yProbArr.data();
        if(p.width>128u||p.height>128u){xProbVec.assign(p.width,0.0);yProbVec.assign(p.height,0.0);xProb=xProbVec.data();yProb=yProbVec.data();}
        const double horizA=dot(forward,up),horizB=dot(right,up),horizD=dot(vertical,up);
        const double lbErr=128*epsilon*(1+std::abs(horizA)+std::abs(horizB)+std::abs(horizD));
        const double tanHwSer=std::tan(0.5*key[4]),tanHhSer=std::tan(0.5*key[5]);
        for(unsigned j=0;j<count;++j) {
            double rawAcc=0.0;
            for(unsigned k=0;k<p.exposureSamples;++k) {
                const auto timeIndex=static_cast<std::size_t>(j)*p.exposureSamples+k;
                const double time=measured.exposureStartTimeS+(j+.5)/(c.frequencyHz*count)+
                    p.integrationTimeS*((k+.5)/p.exposureSamples-.5)+.5*p.integrationTimeS/p.exposureSamples;
                const auto direction=photonAtState(ray,time-measured.timeS);if(!(direction.x>0))return false;
                const double invDx=1.0/direction.x,txDir=direction.y*invDx,tyDir=direction.z*invDx;
                const double x=useFastConicV5?fastAtanV5(txDir):std::atan2(direction.y,direction.x);
                const double y=useFastConicV5?fastAtanV5(tyDir):std::atan2(direction.z,direction.x);
                item.x[timeIndex]=x;item.y[timeIndex]=y;
                const auto levels=useFastConicV5
                    ?levelBoundsFastV5(txDir,tyDir,x,y,key[4],key[5],tanHwSer,tanHhSer,horizA,horizB,horizD,lbErr)
                    :levelBounds(x,y,key[4],key[5]);
                item.levelMin[timeIndex]=levels[0];item.levelMax[timeIndex]=levels[1];
                item.minimumLevel=std::min(item.minimumLevel,levels[0]);
                item.maximumLevel=std::max(item.maximumLevel,levels[1]);
                const double xMin=x-.5*key[4]-9*sigma,xMax=x+.5*key[4]+9*sigma;
                int col0=std::max(0,static_cast<int>(std::floor(xMin/p.pixelPitchRad+.5*p.width))-1);
                int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax/p.pixelPitchRad+.5*p.width)));
                const double yMin=y-.5*key[5]-9*sigma,yMax=y+.5*key[5]+9*sigma;
                int row0=std::max(0,static_cast<int>(std::floor(yMin/p.pixelPitchRad+.5*p.height))-1);
                int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax/p.pixelPitchRad+.5*p.height)));
                if(sourceWaveOpticsV5&&!sourceWaveOpticsV5->intersectActiveBounds(timeIndex,col0,col1,row0,row1)) {
                    item.subexposureSource[timeIndex]=0.0;
                    continue;
                }
                fillAxisProb(xProb,col0,col1,p.width,x,key[4],xMin,xMax);
                fillAxisProb(yProb,row0,row1,p.height,y,key[5],yMin,yMax);
                double subVal=0.0;
                const bool sparseV5=col0<=col1&&row0<=row1&&sourceWaveOpticsV5&&(useFastConicV5
                    ?sourceWaveOpticsV5->addSampleRangeFastV5(
                        rawAcc,xProb,yProb,
                        static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                        static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                        timeIndex,&subVal)
                    :sourceWaveOpticsV5->addSampleRange(
                        rawAcc,xProb,yProb,
                        static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                        static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                        timeIndex,&subVal,useFastSourceSum));
                if(!sparseV5) {
                    for(int rowI=row0;rowI<=row1;++rowI) {
                        const unsigned row=static_cast<unsigned>(rowI);
                        const double yv=yProb[row];
                        if(yv==0.0)continue;
                        for(int colI=col0;colI<=col1;++colI) {
                            const unsigned col=static_cast<unsigned>(colI);
                            const double xv=xProb[col];
                            if(xv==0.0)continue;
                            const auto index=static_cast<std::size_t>(row)*p.width+col;
                            const double tw=optics.timeWeights[timeIndex*pixels+index];
                            if(tw==0.0)continue;
                            const double value=yv*xv*optics.solidAngles[index]/pixelArea;
                            const double term=value*tw/p.exposureSamples;
                            rawAcc+=term;subVal+=term;
                        }
                    }
                }
                item.subexposureSource[timeIndex]=subVal;
                for(int colI=col0;colI<=col1;++colI)xProb[static_cast<unsigned>(colI)]=0.0;
                for(int rowI=row0;rowI<=row1;++rowI)yProb[static_cast<unsigned>(rowI)]=0.0;
            }
            if(!cachedSource)item.rawSource[j]=rawAcc;
        }
        if(!cachedSource)item.rawSource=filter(std::move(item.rawSource),alpha);
        item.projectedSource=item.rawSource;
        project(item.projectedSource,optics.nuisance);
        return true;
    }
    void prepareModeBatchV5(const std::vector<std::pair<Shape,unsigned>>& requests) {
        if(!modeCache||regionalOperator!=RegionalOperator::ConicFastV5||!certifiedArithmeticV2())return;
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        if(requests.size()<2u)return;
        struct BatchJob {
            std::array<double,6> key{};
            unsigned branch=0;
            RayPath ray{};
            const SourceWave* cachedSource=nullptr;
            std::unique_ptr<Trajectory> traj;
            bool ok=false;
        };
        std::vector<BatchJob> jobs;
        jobs.reserve(requests.size());
        std::unordered_set<TrajKey,TrajKeyHash> seen;
        const std::size_t avail=(modeTrajectories.size()<maximumModeTrajectoriesV5)
            ?(maximumModeTrajectoriesV5-modeTrajectories.size()):0u;
        if(avail<2u)return;
        for(const auto& req:requests) {
            if(jobs.size()>=avail)break;
            if(!valid(req.first))continue;
            const std::array<double,6> key{{req.first[0],req.first[1],req.first[2],req.first[3],req.first[4],req.first[5]}};
            const auto tk=makeTrajKeyV5(key,req.second);
            if(modeTrajMap.find(tk)!=modeTrajMap.end())continue;
            if(!seen.insert(tk).second)continue;
            const auto ray=path(req.first,req.second);
            if(!ray)continue;
            const SourceWave* cachedSource=nullptr;
            for(const auto& entry:sources)if(exactCoordinates(entry.shape,key)&&entry.branch==req.second){cachedSource=&entry;break;}
            BatchJob job;job.key=key;job.branch=req.second;job.ray=*ray;job.cachedSource=cachedSource;
            job.traj=std::make_unique<Trajectory>();
            jobs.push_back(std::move(job));
        }
        if(jobs.size()<2u)return;
        const bool poolOk=(maxW>=2u&&phasePoolV5.syncEnvironment());
        const unsigned effMaxW=poolOk?maxW:1u;
        const auto t0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
        const bool canPhaseBatch=!exactCalibration&&sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics()&&
            p.width<=128u&&p.height<=128u;
        if(canPhaseBatch) {
            std::vector<std::size_t> dynJobs;
            dynJobs.reserve(jobs.size());
            for(std::size_t ji=0u;ji<jobs.size();++ji) {
                if(jobs[ji].ray.stationary) {
                    jobs[ji].ok=populateTrajectorySerialV5(jobs[ji].key,jobs[ji].branch,jobs[ji].ray,jobs[ji].cachedSource,*jobs[ji].traj);
                } else {
                    dynJobs.push_back(ji);
                }
            }
            const std::size_t samplesPrep=static_cast<std::size_t>(count)*p.exposureSamples;
            const double sigmaPrep=p.psfSigmaRad,invSigmaPrep=1.0/sigmaPrep;
            const double pitchPrep=p.pixelPitchRad,invPitchPrep=1.0/pitchPrep;
            const double horizA=dot(forward,up),horizB=dot(right,up),horizD=dot(vertical,up);
            const double lbErr=128*epsilon*(1+std::abs(horizA)+std::abs(horizB)+std::abs(horizD));
            const auto& quinticPrimTbl=gaussianPrimQuinticV5();
            if(!dynJobs.empty()) {
                // Group identical (branch, key[0..3]) rays adjacent so photonAtState + fastAtanV5 are shared.
                std::stable_sort(dynJobs.begin(),dynJobs.end(),[&](std::size_t a,std::size_t b) {
                    const auto& ja=jobs[a];const auto& jb=jobs[b];
                    if(ja.branch!=jb.branch)return ja.branch<jb.branch;
                    for(unsigned i=0u;i<4u;++i){if(ja.key[i]!=jb.key[i])return ja.key[i]<jb.key[i];}
                    return false;
                });
                const std::size_t nDyn=dynJobs.size();
                std::vector<double> tanHwVec(nDyn,0.0),tanHhVec(nDyn,0.0);
                std::vector<std::size_t> rayRep(nDyn,0u);
                for(std::size_t d=0u;d<nDyn;++d) {
                    auto& job=jobs[dynJobs[d]];
                    tanHwVec[d]=std::tan(0.5*job.key[4]);
                    tanHhVec[d]=std::tan(0.5*job.key[5]);
                    rayRep[d]=d;
                    if(d>0u) {
                        const auto& jp=jobs[dynJobs[d-1u]];
                        if(jp.branch==job.branch&&exactScalar(jp.key[0],job.key[0])&&exactScalar(jp.key[1],job.key[1])&&
                           exactScalar(jp.key[2],job.key[2])&&exactScalar(jp.key[3],job.key[3]))
                            rayRep[d]=rayRep[d-1u];
                    }
                    auto& tr=*job.traj;
                    tr.precomputedRegions.clear();
                    tr.shape=job.key;tr.branch=job.branch;tr.path=job.ray;
                    tr.minimumLevel=infinity;tr.maximumLevel=-infinity;
                    tr.x.resize(samplesPrep);tr.y.resize(samplesPrep);
                    tr.levelMin.resize(samplesPrep);tr.levelMax.resize(samplesPrep);
                    tr.subexposureSource.assign(samplesPrep,0.0);
                    if(job.cachedSource)tr.rawSource=job.cachedSource->raw;
                    else tr.rawSource.assign(count,0.0);
                }
                const unsigned workers=std::min(effMaxW,count);
                std::vector<double> wMinFlat(static_cast<std::size_t>(workers)*nDyn,infinity);
                std::vector<double> wMaxFlat(static_cast<std::size_t>(workers)*nDyn,-infinity);
                std::vector<std::atomic<unsigned char>> dFail(nDyn);
                for(std::size_t d=0u;d<nDyn;++d)dFail[d].store(0u,std::memory_order_relaxed);
                std::atomic<unsigned> nextJ{0u};
                constexpr std::size_t kChunkMax=12u;
                const double invFreqCnt=1.0/(c.frequencyHz*static_cast<double>(count));
                const double invExpP=1.0/static_cast<double>(p.exposureSamples);
                const double halfSubDtP=0.5*p.integrationTimeS*invExpP;
                // Phase-outer parallel sweep: ONE barrier, L1/L2-resident phaseBaseWm[j] + P2D flat collapse + sparse delta!
                const auto runPhasesBatch=[&](unsigned worker) noexcept {
                    const auto fillAxisFlat=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,
                        double /*rMin*/,double /*rMax*/,unsigned& outFc0,unsigned& outFc1,double& outFlatV) noexcept {
                        outFc0=dim;outFc1=0u;outFlatV=0.0;
                        if(i0>i1)return;
                        const double stepZ=pitchPrep*invSigmaPrep;
                        const double startEdge=(static_cast<double>(i0)-0.5*dim)*pitchPrep;
                        if(extent==0.0) {
                            double z=(startEdge-centre)*invSigmaPrep;
                            double prevCdf=quinticPrimTbl.evalCdf(z);
                            for(int idx=i0;idx<=i1;++idx) {
                                z+=stepZ;
                                const double cHi=quinticPrimTbl.evalCdf(z);
                                prob[static_cast<unsigned>(idx)]=cHi>prevCdf?(cHi-prevCdf):0.0;
                                prevCdf=cHi;
                            }
                        } else {
                            const double a=centre-.5*extent,b=centre+.5*extent;
                            const double invExtent=1.0/extent;
                            const double maxSpan=std::min(extent,pitchPrep);
                            const double scaleS=sigmaPrep*invExtent;
                            const double flatProb=maxSpan*invExtent;
                            outFlatV=flatProb;
                            double za=(startEdge-a)*invSigmaPrep;
                            double zb=(startEdge-b)*invSigmaPrep;
                            double prevInt=quinticPrimTbl.evalDiff(za,zb);
                            for(int idx=i0;idx<=i1;++idx) {
                                const unsigned u=static_cast<unsigned>(idx);
                                const double zaHi=za+stepZ,zbHi=zb+stepZ;
                                if(za>=9.5&&zbHi<=-9.5) {
                                    prob[u]=flatProb;
                                    prevInt=zaHi;
                                    if(u<outFc0)outFc0=u;
                                    outFc1=u+1u;
                                } else {
                                    const double intHi=quinticPrimTbl.evalDiff(zaHi,zbHi);
                                    const double diff=(intHi-prevInt)*scaleS;
                                    prob[u]=diff<=0.0?0.0:(diff>=flatProb?flatProb:diff);
                                    prevInt=intHi;
                                }
                                za=zaHi;zb=zbHi;
                            }
                        }
                    };
                    alignas(32) double xProbBuf[kChunkMax][128]{};
                    alignas(32) double yProbBuf[kChunkMax][128]{};
                    double* lMin=wMinFlat.data()+static_cast<std::size_t>(worker)*nDyn;
                    double* lMax=wMaxFlat.data()+static_cast<std::size_t>(worker)*nDyn;
                    while(true) {
                        const unsigned jStart=nextJ.fetch_add(8u,std::memory_order_relaxed);
                        if(jStart>=count)break;
                        const unsigned jEnd=std::min(count,jStart+8u);
                        for(unsigned j=jStart;j<jEnd;++j) {
                            const bool usePhaseFast=sourceWaveOpticsV5->hasPhaseDeltaFast(j);
                            const double jBaseTime=measured.exposureStartTimeS+(static_cast<double>(j)+0.5)*invFreqCnt+halfSubDtP-measured.timeS;
                            for(std::size_t cBegin=0u;cBegin<nDyn;cBegin+=kChunkMax) {
                                const std::size_t cLen=std::min(kChunkMax,nDyn-cBegin);
                                for(unsigned ek=0u;ek<p.exposureSamples;++ek) {
                                    const std::size_t ti=static_cast<std::size_t>(j)*p.exposureSamples+ek;
                                    const double relTime=jBaseTime+p.integrationTimeS*((static_cast<double>(ek)+0.5)*invExpP-0.5);
                                    unsigned batchK[kChunkMax];
                                    const double* xPtrs[kChunkMax];
                                    const double* yPtrs[kChunkMax];
                                    int sCol0[kChunkMax],sCol1[kChunkMax],sRow0[kChunkMax],sRow1[kChunkMax];
                                    unsigned nAct=0u;
                                    unsigned uCol0=p.width,uCol1=0u,uRow0=p.height,uRow1=0u;
                                    double cTx[kChunkMax]{},cTy[kChunkMax]{},cX[kChunkMax]{},cY[kChunkMax]{};
                                    unsigned char cRayOk[kChunkMax]{};
                                    for(std::size_t k=0u;k<cLen;++k) {
                                        const std::size_t d=cBegin+k;
                                        if(dFail[d].load(std::memory_order_relaxed))continue;
                                        auto& job=jobs[dynJobs[d]];
                                        auto& tr=*job.traj;
                                        double txDir=0.0,tyDir=0.0,x=0.0,y=0.0;
                                        if(rayRep[d]>=cBegin&&rayRep[d]<d) {
                                            const std::size_t rk=rayRep[d]-cBegin;
                                            if(!cRayOk[rk]){dFail[d].store(1u,std::memory_order_relaxed);continue;}
                                            txDir=cTx[rk];tyDir=cTy[rk];x=cX[rk];y=cY[rk];
                                        } else {
                                            const auto dir=photonAtState(tr.path,relTime);
                                            if(!(dir.x>0)){cRayOk[k]=0u;dFail[d].store(1u,std::memory_order_relaxed);continue;}
                                            const double invDx=1.0/dir.x;
                                            txDir=dir.y*invDx;tyDir=dir.z*invDx;
                                            x=fastAtanV5(txDir);y=fastAtanV5(tyDir);
                                            cTx[k]=txDir;cTy[k]=tyDir;cX[k]=x;cY[k]=y;cRayOk[k]=1u;
                                        }
                                        tr.x[ti]=x;tr.y[ti]=y;
                                        const auto levels=levelBoundsFastV5(txDir,tyDir,x,y,job.key[4],job.key[5],tanHwVec[d],tanHhVec[d],horizA,horizB,horizD,lbErr);
                                        tr.levelMin[ti]=levels[0];tr.levelMax[ti]=levels[1];
                                        if(levels[0]<lMin[d])lMin[d]=levels[0];
                                        if(levels[1]>lMax[d])lMax[d]=levels[1];
                                        const double xMin=x-.5*job.key[4]-9*sigmaPrep,xMax=x+.5*job.key[4]+9*sigmaPrep;
                                        int col0=std::max(0,static_cast<int>(std::floor(xMin*invPitchPrep+.5*p.width))-1);
                                        int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax*invPitchPrep+.5*p.width)));
                                        const double yMin=y-.5*job.key[5]-9*sigmaPrep,yMax=y+.5*job.key[5]+9*sigmaPrep;
                                        int row0=std::max(0,static_cast<int>(std::floor(yMin*invPitchPrep+.5*p.height))-1);
                                        int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax*invPitchPrep+.5*p.height)));
                                        if(!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1)) {
                                            tr.subexposureSource[ti]=0.0;
                                            continue;
                                        }
                                        unsigned fc0=0u,fc1=0u,fr0=0u,fr1=0u;
                                        double flatX=0.0,flatY=0.0;
                                        fillAxisFlat(xProbBuf[k],col0,col1,p.width,x,job.key[4],xMin,xMax,fc0,fc1,flatX);
                                        fillAxisFlat(yProbBuf[k],row0,row1,p.height,y,job.key[5],yMin,yMax,fr0,fr1,flatY);
                                        if(usePhaseFast&&((fc1>fc0+6u)&&(fr1>fr0+4u))) {
                                            double subV=0.0;
                                            if(!sourceWaveOpticsV5->evalPhaseSubFastV5(j,ek,xProbBuf[k],yProbBuf[k],
                                                static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                                                static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                                                fc0,fc1,flatX,fr0,fr1,flatY,subV)) {
                                                dFail[d].store(1u,std::memory_order_relaxed);
                                            } else {
                                                tr.subexposureSource[ti]=subV;
                                            }
                                            for(int ci=col0;ci<=col1;++ci)xProbBuf[k][static_cast<unsigned>(ci)]=0.0;
                                            for(int ri=row0;ri<=row1;++ri)yProbBuf[k][static_cast<unsigned>(ri)]=0.0;
                                            continue;
                                        }
                                        batchK[nAct]=static_cast<unsigned>(k);
                                        xPtrs[nAct]=xProbBuf[k];yPtrs[nAct]=yProbBuf[k];
                                        sCol0[nAct]=col0;sCol1[nAct]=col1;sRow0[nAct]=row0;sRow1[nAct]=row1;
                                        ++nAct;
                                        const unsigned uc0=static_cast<unsigned>(col0),uc1=static_cast<unsigned>(col1+1);
                                        const unsigned ur0=static_cast<unsigned>(row0),ur1=static_cast<unsigned>(row1+1);
                                        if(uc0<uCol0)uCol0=uc0;
                                        if(uc1>uCol1)uCol1=uc1;
                                        if(ur0<uRow0)uRow0=ur0;
                                        if(ur1>uRow1)uRow1=ur1;
                                    }
                                    if(nAct>0u) {
                                        double subVals[kChunkMax]{};
                                        if(!sourceWaveOpticsV5->addSampleRangeBatchFastV5(xPtrs,yPtrs,nAct,uCol0,uCol1,uRow0,uRow1,ti,subVals,sCol0,sCol1)) {
                                            for(unsigned ai=0u;ai<nAct;++ai)dFail[cBegin+batchK[ai]].store(1u,std::memory_order_relaxed);
                                        } else {
                                            for(unsigned ai=0u;ai<nAct;++ai)
                                                jobs[dynJobs[cBegin+batchK[ai]]].traj->subexposureSource[ti]=subVals[ai];
                                        }
                                        for(unsigned ai=0u;ai<nAct;++ai) {
                                            const unsigned k=batchK[ai];
                                            for(int ci=sCol0[ai];ci<=sCol1[ai];++ci)xProbBuf[k][static_cast<unsigned>(ci)]=0.0;
                                            for(int ri=sRow0[ai];ri<=sRow1[ai];++ri)yProbBuf[k][static_cast<unsigned>(ri)]=0.0;
                                        }
                                    }
                                }
                            }
                        }
                    }
                };
                runPoolOrSerial(workers,runPhasesBatch);
                for(std::size_t d=0u;d<nDyn;++d) {
                    auto& job=jobs[dynJobs[d]];
                    if(dFail[d].load(std::memory_order_relaxed)){job.ok=false;continue;}
                    auto& tr=*job.traj;
                    for(unsigned w=0u;w<workers;++w) {
                        const double mn=wMinFlat[static_cast<std::size_t>(w)*nDyn+d];
                        const double mx=wMaxFlat[static_cast<std::size_t>(w)*nDyn+d];
                        if(mn<tr.minimumLevel)tr.minimumLevel=mn;
                        if(mx>tr.maximumLevel)tr.maximumLevel=mx;
                    }
                    if(!job.cachedSource) {
                        for(unsigned j=0u;j<count;++j) {
                            double rawAcc=0.0;
                            const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                            for(unsigned ek=0u;ek<p.exposureSamples;++ek)rawAcc+=tr.subexposureSource[baseTi+ek];
                            tr.rawSource[j]=rawAcc;
                        }
                        double prev=0.0;
                        for(auto& val:tr.rawSource){prev+=alpha*(val-prev);val=prev;}
                    }
                    tr.projectedSource=tr.rawSource;
                    project(tr.projectedSource,optics.nuisance);
                    job.ok=true;
                }
            }
        } else if(poolOk) {
            std::atomic<std::size_t> nextJob{0u};
            const unsigned workers=std::min(effMaxW,static_cast<unsigned>(jobs.size()));
            const auto work=[&](unsigned) noexcept {
                while(true) {
                    const std::size_t ji=nextJob.fetch_add(1u,std::memory_order_relaxed);
                    if(ji>=jobs.size())break;
                    jobs[ji].ok=populateTrajectorySerialV5(jobs[ji].key,jobs[ji].branch,jobs[ji].ray,jobs[ji].cachedSource,*jobs[ji].traj);
                }
            };
            phasePoolV5.run(workers,work);
        } else {
            return;
        }
        if(profile.enabled) {
            profile.calls[LocalProfile::Prepare]+=jobs.size();
            profile.micros[LocalProfile::Prepare]+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-t0).count();
        }
        for(auto& job:jobs) {
            if(!job.ok)continue;
            if(!job.cachedSource&&sources.size()<1024)sources.push_back({job.key,job.branch,job.traj->rawSource});
            Trajectory* ptr=job.traj.get();
            modeTrajectories.push_back(std::move(job.traj));
            modeTrajMap.emplace(makeTrajKeyV5(job.key,job.branch),ptr);
        }
    }
    Trajectory* prepare(const Shape& q,unsigned branch) {
        LocalTimer timer(&profile,LocalProfile::Prepare);
        const std::array<double,6> key{{q[0],q[1],q[2],q[3],q[4],q[5]}};
        if(modeCache) {
            const auto tk=makeTrajKeyV5(key,branch);
            if(const auto it=modeTrajMap.find(tk);it!=modeTrajMap.end()) {
                if(profile.enabled)++profile.prepareHits;
                return it->second;
            }
        } else {
            for(std::size_t idx=0;idx<trajectoryCache.size();++idx) {
                if(exactCoordinates(trajectoryCache[idx]->shape,key)&&trajectoryCache[idx]->branch==branch) {
                    if(idx>0) {
                        const auto offset=static_cast<std::ptrdiff_t>(idx);
                        std::rotate(trajectoryCache.begin(),trajectoryCache.begin()+offset,trajectoryCache.begin()+offset+1);
                    }
                    if(profile.enabled)++profile.prepareHits;
                    return trajectoryCache.front().get();
                }
            }
        }
        auto& activeTrajCache=modeCache?modeTrajectories:trajectoryCache;
        const auto ray=path(q,branch);if(!ray)return nullptr;
        const SourceWave* cachedSource=nullptr;
        if(modeCache)for(const auto& entry:sources)if(exactCoordinates(entry.shape,key)&&entry.branch==branch){cachedSource=&entry;break;}
        const std::size_t limit=modeCache?maximumModeTrajectoriesV5:maximumTrajectoryCacheV5;
        std::unique_ptr<Trajectory> recycled;
        if(activeTrajCache.size()>=limit) {
            if(modeCache)modeTrajMap.erase(makeTrajKeyV5(activeTrajCache.back()->shape,activeTrajCache.back()->branch));
            recycled=std::move(activeTrajCache.back());
            activeTrajCache.pop_back();
        } else {
            recycled=std::make_unique<Trajectory>();
        }
        Trajectory& item=*recycled;
        item.precomputedRegions.clear();
        item.shape=key;item.branch=branch;item.path=*ray;
        item.minimumLevel=infinity;item.maximumLevel=-infinity;
        const auto samples=static_cast<std::size_t>(count)*p.exposureSamples;
        item.x.resize(samples);item.y.resize(samples);
        item.levelMin.resize(samples);item.levelMax.resize(samples);
        item.subexposureSource.assign(samples,0.0);
        if(!cachedSource)item.rawSource.assign(count,0);
        else item.rawSource=cachedSource->raw;
        const double sigma=p.psfSigmaRad;
        const bool nearestArith=certifiedArithmeticV2();
        const bool useFastSourceSum=sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics()&&nearestArith;
        const bool useFastConicV5=!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&nearestArith;
        const auto& quinticPrepTbl=gaussianPrimQuinticV5();
        const auto gaussianPrimBitExact=[&](double z) noexcept -> double {
            if(useFastConicV5)return quinticPrepTbl.eval(z);
            if(nearestArith) {
                if(z>=9.5)return z;
                if(z<=-38.5)return 0.0;
            }
            return z*.5*std::erfc(-z/std::sqrt(2.))+std::exp(-.5*z*z)/std::sqrt(2.*3.14159265358979323846);
        };
        const auto fillAxisProb=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,double rMin,double rMax,
            unsigned* outFlat0=nullptr,unsigned* outFlat1=nullptr,double* outFlatP=nullptr) {
            if(outFlat0)*outFlat0=dim;
            if(outFlat1)*outFlat1=0u;
            if(outFlatP)*outFlatP=0.0;
            if(i0>i1)return;
            const double invSigmaPrep=1.0/sigma;
            if(extent==0.0) {
                bool hasPrev=false;double prevHi=0.0,prevCdf=0.0;
                const double invSqrt2Sigma=1.0/(std::sqrt(2.)*sigma);
                for(int idx=i0;idx<=i1;++idx) {
                    const unsigned u=static_cast<unsigned>(idx);
                    const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                    if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                    if(useFastConicV5) {
                        const double cLo=(hasPrev&&lo==prevHi)?prevCdf:quinticPrepTbl.evalCdf((lo-centre)*invSigmaPrep);
                        const double cHi=quinticPrepTbl.evalCdf((hi-centre)*invSigmaPrep);
                        hasPrev=true;prevHi=hi;prevCdf=cHi;
                        prob[u]=cHi>cLo?(cHi-cLo):0.0;
                    } else {
                        const double eLo=(hasPrev&&lo==prevHi)?prevCdf:std::erfc((centre-lo)*invSqrt2Sigma);
                        const double eHi=std::erfc((centre-hi)*invSqrt2Sigma);
                        hasPrev=true;prevHi=hi;prevCdf=eHi;
                        prob[u]=.5*(eHi-eLo);
                    }
                }
            } else {
                const double a=centre-.5*extent,b=centre+.5*extent;
                const double invSigma=1.0/sigma,invExtent=1.0/extent;
                const double pitch=p.pixelPitchRad;
                const bool hasFlat=useFastConicV5&&(extent>19.0*sigma);
                const double flatLo=a+9.5*sigma,flatHi=b-9.5*sigma;
                const double flatProb=std::min(extent,pitch)*invExtent;
                if(outFlatP)*outFlatP=flatProb;
                const auto integratedCdf=[&](double edge) noexcept -> double {
                    const double za=(edge-a)*invSigma,zb=(edge-b)*invSigma;
                    if(useFastConicV5)return sigma*quinticPrepTbl.evalDiff(za,zb);
                    if(nearestArith&&za>=9.5&&zb<=-9.5)return sigma*za;
                    return sigma*(gaussianPrimBitExact(za)-gaussianPrimBitExact(zb));
                };
                bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
                for(int idx=i0;idx<=i1;++idx) {
                    const unsigned u=static_cast<unsigned>(idx);
                    const double lo=(u-.5*dim)*pitch,hi=lo+pitch;
                    if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                    if(hasFlat&&lo>=flatLo&&hi<=flatHi) {
                        prob[u]=flatProb;
                        hasPrev=false;
                        if(outFlat0&&u<*outFlat0)*outFlat0=u;
                        if(outFlat1)*outFlat1=u+1u;
                        continue;
                    }
                    const double intLo=(hasPrev&&lo==prevHi)?prevInt:integratedCdf(lo);
                    const double intHi=integratedCdf(hi);
                    hasPrev=true;prevHi=hi;prevInt=intHi;
                    prob[u]=std::clamp(intHi-intLo,0.,std::min(b-a,hi-lo))*invExtent;
                }
            }
        };
        const bool needSubSource=!cachedSource||!ray->stationary;
        const double invPitchPrep=1.0/p.pixelPitchRad;
        const double horizA=dot(forward,up),horizB=dot(right,up),horizD=dot(vertical,up);
        const double lbErr=128*epsilon*(1+std::abs(horizA)+std::abs(horizB)+std::abs(horizD));
        const double tanHwP=std::tan(0.5*q[4]),tanHhP=std::tan(0.5*q[5]);
        const auto processPhase=[&](unsigned j,double* xProb,double* yProb,double& localMin,double& localMax)->bool {
            const bool usePhaseFast=useFastConicV5&&needSubSource&&sourceWaveOpticsV5&&
                sourceWaveOpticsV5->hasPhaseDeltaFast(j)&&p.width<=128u&&p.height<=128u&&
                (q[4]>24.0*sigma&&q[5]>22.0*sigma);
            double rawAcc=0.0;
            for(unsigned k=0;k<p.exposureSamples;++k) {
                const auto timeIndex=static_cast<std::size_t>(j)*p.exposureSamples+k;
                const double time=measured.exposureStartTimeS+(j+.5)/(c.frequencyHz*count)+
                    p.integrationTimeS*((k+.5)/p.exposureSamples-.5)+.5*p.integrationTimeS/p.exposureSamples;
                const auto direction=photonAtState(*ray,time-measured.timeS);if(!(direction.x>0))return false;
                const double invDx=1.0/direction.x,txDir=direction.y*invDx,tyDir=direction.z*invDx;
                const double x=useFastConicV5?fastAtanV5(txDir):std::atan2(direction.y,direction.x);
                const double y=useFastConicV5?fastAtanV5(tyDir):std::atan2(direction.z,direction.x);
                item.x[timeIndex]=x;item.y[timeIndex]=y;
                const auto levels=useFastConicV5
                    ?levelBoundsFastV5(txDir,tyDir,x,y,q[4],q[5],tanHwP,tanHhP,horizA,horizB,horizD,lbErr)
                    :levelBounds(x,y,q[4],q[5]);
                item.levelMin[timeIndex]=levels[0];item.levelMax[timeIndex]=levels[1];
                localMin=std::min(localMin,levels[0]);localMax=std::max(localMax,levels[1]);
                if(!needSubSource)continue;
                const double xMin=x-.5*q[4]-9*sigma,xMax=x+.5*q[4]+9*sigma;
                int col0=std::max(0,static_cast<int>(std::floor(xMin*invPitchPrep+.5*p.width))-1);
                int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax*invPitchPrep+.5*p.width)));
                const double yMin=y-.5*q[5]-9*sigma,yMax=y+.5*q[5]+9*sigma;
                int row0=std::max(0,static_cast<int>(std::floor(yMin*invPitchPrep+.5*p.height))-1);
                int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax*invPitchPrep+.5*p.height)));
                if(sourceWaveOpticsV5&&!sourceWaveOpticsV5->intersectActiveBounds(timeIndex,col0,col1,row0,row1)) {
                    item.subexposureSource[timeIndex]=0.0;
                    continue;
                }
                unsigned fc0=0u,fc1=0u,fr0=0u,fr1=0u;
                double flatX=0.0,flatY=0.0;
                fillAxisProb(xProb,col0,col1,p.width,x,q[4],xMin,xMax,&fc0,&fc1,&flatX);
                fillAxisProb(yProb,row0,row1,p.height,y,q[5],yMin,yMax,&fr0,&fr1,&flatY);
                double subVal=0.0;
                bool sparseV5=false;
                if(col0<=col1&&row0<=row1&&sourceWaveOpticsV5) {
                    if(usePhaseFast) {
                        sparseV5=sourceWaveOpticsV5->evalPhaseSubFastV5(j,k,xProb,yProb,
                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                            fc0,fc1,flatX,fr0,fr1,flatY,subVal);
                        if(sparseV5)rawAcc+=subVal;
                    } else if(useFastConicV5) {
                        sparseV5=sourceWaveOpticsV5->addSampleRangeFastV5(
                            rawAcc,xProb,yProb,
                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                            timeIndex,&subVal);
                    } else {
                        sparseV5=sourceWaveOpticsV5->addSampleRange(
                            rawAcc,xProb,yProb,
                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                            timeIndex,&subVal,useFastSourceSum);
                    }
                }
                if(!sparseV5) {
                    for(int rowI=row0;rowI<=row1;++rowI) {
                        const unsigned row=static_cast<unsigned>(rowI);
                        const double yv=yProb[row];
                        if(yv==0.0)continue;
                        for(int colI=col0;colI<=col1;++colI) {
                            const unsigned col=static_cast<unsigned>(colI);
                            const double xv=xProb[col];
                            if(xv==0.0)continue;
                            const auto index=static_cast<std::size_t>(row)*p.width+col;
                            const double tw=optics.timeWeights[timeIndex*pixels+index];
                            if(tw==0.0)continue;
                            const double value=yv*xv*optics.solidAngles[index]/pixelArea;
                            const double term=value*tw/p.exposureSamples;
                            rawAcc+=term;
                            subVal+=term;
                        }
                    }
                }
                item.subexposureSource[timeIndex]=subVal;
                for(int colI=col0;colI<=col1;++colI)xProb[static_cast<unsigned>(colI)]=0.0;
                for(int rowI=row0;rowI<=row1;++rowI)yProb[static_cast<unsigned>(rowI)]=0.0;
            }
            if(!cachedSource)item.rawSource[j]=rawAcc;
            return true;
        };
        const auto runWorkerPhases=[&](auto&& nextPhase,double& localMin,double& localMax,auto&& onFail) {
            if(p.width<=128u&&p.height<=128u) {
                std::array<double,128> xProb{},yProb{};
                while(true) {
                    const unsigned j=nextPhase();
                    if(j>=count)break;
                    if(!processPhase(j,xProb.data(),yProb.data(),localMin,localMax)){onFail();break;}
                }
            } else {
                std::vector<double> xProb(p.width,0.0),yProb(p.height,0.0);
                while(true) {
                    const unsigned j=nextPhase();
                    if(j>=count)break;
                    if(!processPhase(j,xProb.data(),yProb.data(),localMin,localMax)){onFail();break;}
                }
            }
        };
        if(ray->stationary) {
            const auto direction=photonAtState(*ray,0.0);if(!(direction.x>0))return nullptr;
            const double sx=std::atan2(direction.y,direction.x),sy=std::atan2(direction.z,direction.x);
            const auto levels=levelBounds(sx,sy,q[4],q[5]);
            std::fill(item.x.begin(),item.x.end(),sx);
            std::fill(item.y.begin(),item.y.end(),sy);
            std::fill(item.levelMin.begin(),item.levelMin.end(),levels[0]);
            std::fill(item.levelMax.begin(),item.levelMax.end(),levels[1]);
            item.minimumLevel=levels[0];item.maximumLevel=levels[1];
            item.rawSource=optics.staticSourceRaw({{q[0],q[1],q[4],q[5]}});
        } else {
            const unsigned prepWorkers=regionalOperator==RegionalOperator::ConicFastV5&&needSubSource&&nearestArith
                ?std::min(ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5),count):1u;
            if(prepWorkers>=2&&phasePoolV5.syncEnvironment()) {
                std::array<double,maximumPhaseWorkersV5> wMin,wMax;
                wMin.fill(infinity);wMax.fill(-infinity);
                std::atomic<unsigned> nextJ{0};std::atomic<bool> failed{false};
                const auto prepWork=[&](unsigned worker) noexcept {
                    double lMin=infinity,lMax=-infinity;
                    if(p.width<=128u&&p.height<=128u) {
                        std::array<double,128> xProb{},yProb{};
                        while(!failed.load(std::memory_order_relaxed)) {
                            const unsigned jStart=nextJ.fetch_add(8u,std::memory_order_relaxed);
                            if(jStart>=count)break;
                            const unsigned jEnd=std::min(count,jStart+8u);
                            for(unsigned j=jStart;j<jEnd;++j) {
                                if(!processPhase(j,xProb.data(),yProb.data(),lMin,lMax)){failed.store(true,std::memory_order_relaxed);break;}
                            }
                        }
                    } else {
                        std::vector<double> xProb(p.width,0.0),yProb(p.height,0.0);
                        while(!failed.load(std::memory_order_relaxed)) {
                            const unsigned jStart=nextJ.fetch_add(8u,std::memory_order_relaxed);
                            if(jStart>=count)break;
                            const unsigned jEnd=std::min(count,jStart+8u);
                            for(unsigned j=jStart;j<jEnd;++j) {
                                if(!processPhase(j,xProb.data(),yProb.data(),lMin,lMax)){failed.store(true,std::memory_order_relaxed);break;}
                            }
                        }
                    }
                    wMin[worker]=lMin;wMax[worker]=lMax;
                };
                phasePoolV5.run(prepWorkers,prepWork);
                if(failed.load(std::memory_order_relaxed))return nullptr;
                for(unsigned w=0;w<prepWorkers;++w){item.minimumLevel=std::min(item.minimumLevel,wMin[w]);item.maximumLevel=std::max(item.maximumLevel,wMax[w]);}
            } else {
                unsigned nextSerial=0;bool serialFailed=false;
                runWorkerPhases([&](){return nextSerial++;},item.minimumLevel,item.maximumLevel,[&](){serialFailed=true;});
                if(serialFailed)return nullptr;
            }
            if(!cachedSource)item.rawSource=filter(std::move(item.rawSource),alpha);
        }
        item.projectedSource=item.rawSource;
        project(item.projectedSource,optics.nuisance);
        // Bounded transient source/trajectory memo for cutoff scans in modeCache.
        if(modeCache&&!cachedSource&&sources.size()<1024)sources.push_back({key,branch,item.rawSource});
        Trajectory* ptr=recycled.get();
        if(modeCache) {
            modeTrajectories.push_back(std::move(recycled));
            modeTrajMap.emplace(makeTrajKeyV5(key,branch),ptr);
        } else {
            trajectoryCache.insert(trajectoryCache.begin(),std::move(recycled));
        }
        return ptr;
    }
    // Exact separable 1D x 1D contraction for a pure-ground rectangle (levelMax < cutoff)
    // that clips the optical field boundary [fLeft, fRight] x [fBottom, fTop].
    bool contractPureGroundClippedV5(std::size_t ti,const std::array<double,4>& region,
        double fLeft,double fRight,double fBottom,double fTop,double& outOccDot) const noexcept {
        if(!sourceWaveOpticsV5||!sourceWaveOpticsV5->eligibleOptics()||p.width>128u||p.height>128u)return false;
        const double cl=std::max(fLeft,region[0]),cr=std::min(fRight,region[1]);
        const double cb=std::max(fBottom,region[2]),ct=std::min(fTop,region[3]);
        if(!(cr>cl)||!(ct>cb)){outOccDot=0.0;return true;}
        const double sigma=p.psfSigmaRad,pitch=p.pixelPitchRad,margin=9.0*sigma;
        int col0=std::max(0,static_cast<int>(std::floor((cl-margin)/pitch+0.5*p.width))-1);
        int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil((cr+margin)/pitch+0.5*p.width)));
        int row0=std::max(0,static_cast<int>(std::floor((cb-margin)/pitch+0.5*p.height))-1);
        int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil((ct+margin)/pitch+0.5*p.height)));
        if(!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1)){outOccDot=0.0;return true;}
        const auto& tbl=gaussianPrimQuinticV5();
        const double invSigma=1.0/sigma,invPitch=1.0/pitch;
        const auto fillClamped=[&](double* out,int i0,int i1,unsigned dim,double a,double b) noexcept {
            const auto cdfAt=[&](double edge) noexcept -> double {
                const double za=(edge-a)*invSigma,zb=(edge-b)*invSigma;
                return sigma*tbl.evalDiff(za,zb);
            };
            bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
            for(int idx=i0;idx<=i1;++idx) {
                const unsigned u=static_cast<unsigned>(idx);
                const double lo=(static_cast<double>(u)-0.5*dim)*pitch,hi=lo+pitch;
                const double intLo=(hasPrev&&lo==prevHi)?prevInt:cdfAt(lo);
                const double intHi=cdfAt(hi);
                hasPrev=true;prevHi=hi;prevInt=intHi;
                out[u]=std::clamp(intHi-intLo,0.0,std::min(b-a,hi-lo))*invPitch;
            }
        };
        std::array<double,128> xProb{},yProb{};
        fillClamped(xProb.data(),col0,col1,p.width,cl,cr);
        fillClamped(yProb.data(),row0,row1,p.height,cb,ct);
        double dummy=0.0,occDot=0.0;
        if(!sourceWaveOpticsV5->addSampleRangeFastV5(dummy,xProb.data(),yProb.data(),
            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),ti,&occDot))return false;
        outOccDot=occDot;
        return std::isfinite(occDot);
    }

    std::optional<double> regionalPhase(const Shape& q,unsigned branch,unsigned j,
        const Trajectory& source,const std::vector<double>& full) {
        if(!regionalShape||!exactCoordinates(*regionalShape,q)||regionalBranch!=branch) {
            regionalShape=q;regionalBranch=branch;regionalPhases.assign(count,0);regionalKnown.assign(count,false);
        }
        if(regionalKnown[j]){if(profile.enabled)++profile.phaseHits;return regionalPhases[j];}
        double value=0;
        const bool fastSubV5=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2();
        const double* groundSubPtr=fastSubV5?groundSubexposuresV5(q[6],full).data():nullptr;
        const double marginV5=9*p.psfSigmaRad,hxV5=.5*p.width*p.pixelPitchRad,hyV5=.5*p.height*p.pixelPitchRad;
        const double fLeftV5=std::max(-1.55,-hxV5-marginV5),fRightV5=std::min(1.55,hxV5+marginV5);
        const double fBottomV5=std::max(-1.55,-hyV5-marginV5),fTopV5=std::min(1.55,hyV5+marginV5);
        const double areaScaleV5=(q[4]*q[5])/pixelArea;
        const double* subSourcePtr=(fastSubV5&&source.subexposureSource.size()==static_cast<std::size_t>(count)*p.exposureSamples)
            ?source.subexposureSource.data():nullptr;
        // This is the original native phase loop, shared by full likelihood
        // and certified partial-phase tests. A fallback reuses exact scalars.
        for(unsigned k=0;k<p.exposureSamples;++k) {
            const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
            const double lv0=source.levelMin[ti],lv1=source.levelMax[ti];
            if(groundSubPtr&&lv0>=q[6]) {
                value+=groundSubPtr[ti];
                continue;
            }
            if(groundSubPtr&&subSourcePtr&&lv1<q[6]) {
                if(source.x[ti]-.5*q[4]>=fLeftV5&&source.x[ti]+.5*q[4]<=fRightV5&&
                   source.y[ti]-.5*q[5]>=fBottomV5&&source.y[ti]+.5*q[5]<=fTopV5) {
                    value+=groundSubPtr[ti]-areaScaleV5*subSourcePtr[ti];
                    continue;
                }
                const std::array<double,4> regionClip{{source.x[ti]-.5*q[4],source.x[ti]+.5*q[4],source.y[ti]-.5*q[5],source.y[ti]+.5*q[5]}};
                double occDot=0.0;
                if(contractPureGroundClippedV5(ti,regionClip,fLeftV5,fRightV5,fBottomV5,fTopV5,occDot)) {
                    value+=groundSubPtr[ti]-occDot;
                    continue;
                }
            }
            const double* occultedPtr=nullptr;
            std::optional<std::vector<double>> occulted;
            if(lv0<q[6]) {
                const std::array<double,4> region{{source.x[ti]-.5*q[4],source.x[ti]+.5*q[4],source.y[ti]-.5*q[5],source.y[ti]+.5*q[5]}};
                LocalTimer regionalTimer(&profile,LocalProfile::Regional);
                if((regionalOperator==RegionalOperator::ConicV4||regionalOperator==RegionalOperator::ConicFastV5)) {
                    // Private V4 is a separately versioned continuous stored-basis
                    // numerical operator. Its measured native differences are not
                    // a universal certificate for an arbitrary UCRT classifier.
                    if(profile.enabled)++profile.conicRequests;
                    // Keep the old V2 monotonic/sensitive-edge preflight. Failed
                    // V4 geometry/arithmetic/error still runs the complete old
                    // V2/native implementation below, with its original callback.
                    const auto eligible=[&]() {
                        const auto nativeForward=unit(forward),nativeUp=unit(up);
                        auto nativeRight=unit(cross(nativeForward,nativeUp));
                        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
                        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
                        const double margin=9*p.psfSigmaRad,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
                        const double left=std::max(std::max(-1.55,-hx-margin),region[0]);
                        const double rightEdge=std::min(std::min(1.55,hx+margin),region[1]);
                        const double bottom=std::max(std::max(-1.55,-hy-margin),region[2]);
                        const double top=std::min(std::min(1.55,hy+margin),region[3]);
                        if(!(rightEdge>left)||!(top>bottom))return true;
                        const double a=dot(nativeForward,nativeUp),b=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
                        const double maxTx=std::max(std::abs(std::tan(left)),std::abs(std::tan(rightEdge)));
                        const double maxTy=std::max(std::abs(std::tan(bottom)),std::abs(std::tan(top)));
                        const double maxN=std::nextafter(std::abs(a)+std::nextafter(std::abs(b)*maxTx,infinity),infinity);
                        if(!(std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity)))return false;
                        const auto horizon=[&](double x){return std::atan((q[6]-a-b*std::tan(x))/cc);};
                        const double h0=horizon(left),h1=horizon(rightEdge),lowEdge=std::min(h0,h1),highEdge=std::max(h0,h1);
                        const bool touches=region[0]<=-hx+1e-12||region[1]>=hx-1e-12||region[2]<=-hy+1e-12||region[3]>=hy-1e-12;
                        // V5 uses a certified conic moment operator, not the old
                        // interior-node quadrature. Keep its finite/monotonic
                        // preflight, then let Bank certify this edge domain.
                        // V4 retains the exact sensitive-edge restriction.
                        return regionalOperator==RegionalOperator::ConicFastV5||
                            !(touches&&region[2]<=lowEdge+p.pixelPitchRad&&region[3]>=highEdge-p.pixelPitchRad);
                    };
                    if(eligible()) {
                        if(regionalOperator==RegionalOperator::ConicFastV5) {
                            std::shared_ptr<conic_moments_v4::Bank> activeBankV5;
                            bool bankFound=false;
                            for(std::size_t idx=0;idx<phaseBankCacheV5.size();++idx) {
                                if(exactScalar(phaseBankCacheV5[idx].cutoff,q[6])) {
                                    if(idx>0) {
                                        const auto offset=static_cast<std::ptrdiff_t>(idx);
                                        std::rotate(phaseBankCacheV5.begin(),phaseBankCacheV5.begin()+offset,phaseBankCacheV5.begin()+offset+1);
                                    }
                                    activeBankV5=phaseBankCacheV5.front().bank;
                                    bankFound=true;
                                    break;
                                }
                            }
                            if(!bankFound) {
                                conic_moments_v4::Request request;request.width=p.width;request.height=p.height;
                                request.pixelPitchRad=p.pixelPitchRad;request.psfSigmaRad=p.psfSigmaRad;
                                request.pointing={{forward.x,forward.y,forward.z}};request.up={{up.x,up.y,up.z}};request.cutoff=q[6];
                                LocalProfile::Clock::time_point started{};
                                if(profile.enabled)started=LocalProfile::Clock::now();
                                activeBankV5=std::shared_ptr<conic_moments_v4::Bank>(conic_moments_v4::Bank::prepareCachedSharedV5(request));
                                if(phaseBankCacheV5.size()>=activeMaxPhaseBanksV5())phaseBankCacheV5.pop_back();
                                phaseBankCacheV5.insert(phaseBankCacheV5.begin(),CachedPhaseBank{q[6],activeBankV5});
                                if(profile.enabled){++profile.conicBanks;profile.conicSetupUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-started).count();}
                            }
                            if(activeBankV5) {
                                LocalProfile::Clock::time_point started{};
                                if(profile.enabled)started=LocalProfile::Clock::now();
                                if(groundSubPtr&&colReticleV5Ptr&&colReticleV5Ptr->ready) {
                                    double occDot=0.0,maxErr=0.0;
                                    if(activeBankV5->evaluateFastContractV5(region,colReticleV5Ptr->view(ti),occDot,maxErr)) {
                                        if(profile.enabled){
                                            profile.conicRenderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-started).count();
                                            ++profile.conicFields;profile.conicMaximumError=std::max(profile.conicMaximumError,maxErr);
                                        }
                                        value+=groundSubPtr[ti]-occDot;
                                        continue;
                                    }
                                }
                                const bool hasPre=ti<source.precomputedRegions.size()&&source.precomputedRegions[ti].valid;
                                const bool ok=hasPre
                                    ?activeBankV5->evaluateFastPreparedIntoV5(source.precomputedRegions[ti],serialWorkspaceV5)
                                    :activeBankV5->evaluateFastIntoV5(region,serialWorkspaceV5);
                                if(profile.enabled)profile.conicRenderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-started).count();
                                if(ok&&serialWorkspaceV5.field.size()==pixels) {
                                    if(profile.enabled){++profile.conicFields;profile.conicMaximumError=std::max(profile.conicMaximumError,serialWorkspaceV5.maxError);}
                                    occultedPtr=serialWorkspaceV5.field.data();
                                }
                            }
                        } else {
                            if(!conicCutoff||!exactScalar(*conicCutoff,q[6])) {
                                conicBank.reset();conicCutoff=q[6];conicBankAttempted=false;
                            }
                            if(!conicBankAttempted) {
                                conicBankAttempted=true;
                                conic_moments_v4::Request request;request.width=p.width;request.height=p.height;
                                request.pixelPitchRad=p.pixelPitchRad;request.psfSigmaRad=p.psfSigmaRad;
                                request.pointing={{forward.x,forward.y,forward.z}};request.up={{up.x,up.y,up.z}};request.cutoff=q[6];
                                LocalProfile::Clock::time_point started{};
                                if(profile.enabled)started=LocalProfile::Clock::now();
                                conicBank=conic_moments_v4::Bank::prepare(request);
                                if(profile.enabled){++profile.conicBanks;profile.conicSetupUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-started).count();}
                            }
                            if(conicBank) {
                                LocalProfile::Clock::time_point started{};
                                if(profile.enabled)started=LocalProfile::Clock::now();
                                auto rendered=conicBank->evaluate(region);
                                if(profile.enabled)profile.conicRenderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-started).count();
                                if(rendered&&rendered->field.size()==pixels&&rendered->absoluteError.size()==pixels) {
                                    if(profile.enabled){++profile.conicFields;profile.conicMaximumError=std::max(profile.conicMaximumError,*std::max_element(rendered->absoluteError.begin(),rendered->absoluteError.end()));}
                                    occulted=std::move(rendered->field);
                                    occultedPtr=occulted->data();
                                }
                            }
                        }
                    }
                }
                if(!occultedPtr) {
                    if(profile.enabled&&(regionalOperator==RegionalOperator::ConicV4||regionalOperator==RegionalOperator::ConicFastV5))++profile.conicFallbacks;
                    if(profile.enabled) {
                        ThermalGroundWork work;bool accelerated=false;
                        occulted=ThermalReticleReceiverV1::unitGroundFieldProfileV2(p,forward,up,q[6],region,[&](){return originalGround(q[6]);},&work,&accelerated);
                        profile.addGround(work,accelerated);
                        if(occulted)profile.captureGround(work,accelerated,p,forward,up,q[6],region,*occulted,q,branch,j,k);
                    } else if(regionalOperator==RegionalOperator::ConicFastV5&&!exactCalibration) {
                        occulted=ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,q[6],region,[&](){return originalGround(q[6]);});
                    } else occulted=ThermalReticleReceiverV1::unitGroundFieldMemoV2(p,forward,up,q[6],region,[&](){return originalGround(q[6]);});
                    if(occulted)occultedPtr=occulted->data();
                }
                if(!occultedPtr){diagnostic.refusal=22;return std::nullopt;}
                ++diagnostic.regionalFields;
                if(profile.enabled&&diagnostic.regionalFields%1024==0)profile.checkpoint("regional.progress");
            }
            const double* fullPtr=full.data();
            if(regionalOperator==RegionalOperator::ConicFastV5&&sparseMaskReadyV5&&powerOfTwoExposureV5) {
                const std::size_t beginIdx=(*sparseOffsetV5Ptr)[ti],endIdx=(*sparseOffsetV5Ptr)[ti+1];
                const std::uint16_t* pixPtr=sparsePixelV5Ptr->data();
                const double* solPtr=sparseSolidV5Ptr->data();
                const double* wgtPtr=sparseWeightV5Ptr->data();
                if(occultedPtr) {
                    accumulateSparseDiffV5(value,fullPtr,occultedPtr,pixPtr,solPtr,wgtPtr,beginIdx,endIdx,pixelArea,invExposureV5);
                } else {
                    for(std::size_t idx=beginIdx;idx<endIdx;++idx) {
                        const double field=fullPtr[pixPtr[idx]];
                        if(field==0.0)continue;
                        value+=field*solPtr[idx]*wgtPtr[idx]/pixelArea*invExposureV5;
                    }
                }
            } else {
                const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                const double* solidPtr=optics.solidAngles.data();
                if(occultedPtr) {
                    for(std::size_t i=0;i<pixels;++i) {
                        const double field=fullPtr[i]-occultedPtr[i];
                        value+=field*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                    }
                } else {
                    for(std::size_t i=0;i<pixels;++i) {
                        value+=fullPtr[i]*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                    }
                }
            }
        }
        regionalKnown[j]=true;regionalPhases[j]=value;return value;
    }
    void computeGroundSubForTisSerialV5(const std::vector<double>& full,const std::vector<std::size_t>& tis,
        std::vector<double>& sub,std::vector<unsigned char>& known) const {
        const std::size_t subexposures=static_cast<std::size_t>(count)*p.exposureSamples;
        if(sub.size()!=subexposures)sub.assign(subexposures,0.0);
        if(known.size()!=subexposures)known.assign(subexposures,0u);
        std::vector<std::size_t> todo;
        todo.reserve(tis.size());
        for(const std::size_t ti:tis)if(ti<subexposures&&!known[ti])todo.push_back(ti);
        if(todo.empty())return;
        const double* fullPtr=full.data();
        if(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u) {
            const auto& cr=*colReticleV5Ptr;
            const unsigned w=p.width,h=p.height;
            alignas(32) double fullT[128u*128u];
            std::array<std::uint8_t,128> colS0{},colG0{},colG1{},colS1{};
            unsigned activeCols[128];
            unsigned nActCols=0u;
            for(unsigned col=0u;col<w;++col) {
                double* dstCol=fullT+static_cast<std::size_t>(col)*h;
                for(unsigned row=0u;row<h;++row)dstCol[row]=fullPtr[static_cast<std::size_t>(row)*w+col];
                unsigned s0=0u;while(s0<h&&dstCol[s0]==0.0)++s0;
                unsigned s1=h;while(s1>s0&&dstCol[s1-1u]==0.0)--s1;
                if(s0>=s1)continue;
                unsigned g0=s0;while(g0<s1&&dstCol[g0]==1.0)++g0;
                unsigned g1=s1;while(g1>g0&&dstCol[g1-1u]==1.0)--g1;
                colS0[col]=static_cast<std::uint8_t>(s0);colG0[col]=static_cast<std::uint8_t>(g0);
                colG1[col]=static_cast<std::uint8_t>(g1);colS1[col]=static_cast<std::uint8_t>(s1);
                activeCols[nActCols++]=col;
            }
            const bool useAvx2=movingInvHasAvx2();
            const double* wBase=cr.weights.data();
            const double* pBase=cr.colPrefix.data();
            for(const std::size_t ti:todo) {
                const std::size_t base=ti*w;
                double acc=0.0;
                for(unsigned ci=0u;ci<nActCols;++ci) {
                    const unsigned col=activeCols[ci];
                    const unsigned r0=cr.rowBegin[base+col],r1=cr.rowEnd[base+col];
                    if(r0>=r1)continue;
                    const unsigned s0=colS0[col],g0=colG0[col],g1=colG1[col],s1=colS1[col];
                    if(r1<=s0||r0>=s1)continue;
                    const std::uint32_t off=cr.colOffsets[base+col];
                    const double* pCol=pBase+off;
                    const unsigned a0=r0>s0?r0:s0,b0=r1<g0?r1:g0;
                    if(b0>a0)acc+=pCol[(b0-r0)-1u]-(a0>r0?pCol[(a0-r0)-1u]:0.0);
                    const unsigned t0=r0>g0?r0:g0,t1=r1<g1?r1:g1;
                    if(t1>t0) {
                        const unsigned n=t1-t0;
                        const double* fCol=fullT+static_cast<std::size_t>(col)*h+t0;
                        const double* wCol=wBase+off+(t0-r0);
#if FSIM_MOVING_INV_HAS_AVX2
                        if(useAvx2)acc+=dotAvx2FmaV5(fCol,wCol,n);
                        else
#endif
                        {
                            for(unsigned i=0u;i<n;++i)acc+=fCol[i]*wCol[i];
                        }
                    }
                    const unsigned a1=r0>g1?r0:g1,b1=r1<s1?r1:s1;
                    if(b1>a1)acc+=pCol[(b1-r0)-1u]-(a1>r0?pCol[(a1-r0)-1u]:0.0);
                }
                sub[ti]=acc;
                known[ti]=1u;
            }
        } else {
            const double* solidPtr=optics.solidAngles.data();
            for(const std::size_t ti:todo) {
                double acc=0.0;
                const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                for(std::size_t i=0u;i<pixels;++i)acc+=fullPtr[i]*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                sub[ti]=acc;
                known[ti]=1u;
            }
        }
    }

    void prepareGroundFieldsOnlyBatchV5(const std::vector<double>& cutoffs) {
        if(cutoffs.size()<2u||regionalOperator!=RegionalOperator::ConicFastV5||!certifiedArithmeticV2())return;
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        if(maxW<2u||!phasePoolV5.syncEnvironment())return;
        std::vector<double> missField;
        std::vector<std::uint64_t> seenF;
        for(const double cut:cutoffs) {
            const auto key=cutoffBits(cut);
            bool found=false;
            for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cut)){found=true;break;}
            if(!found&&std::find(seenF.begin(),seenF.end(),key)==seenF.end()) {
                seenF.push_back(key);missField.push_back(cut);
            }
        }
        if(missField.size()<2u)return;
        const auto t0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
        std::vector<std::optional<std::vector<double>>> fields(missField.size());
        std::atomic<std::size_t> nextIdx{0u};
        const unsigned workers=std::min(maxW,static_cast<unsigned>(missField.size()));
        const auto work=[&](unsigned) noexcept {
            while(true) {
                const std::size_t i=nextIdx.fetch_add(1u,std::memory_order_relaxed);
                if(i>=missField.size())break;
                fields[i]=ThermalReticleReceiverV1::unitGroundFieldV1(p,forward,up,missField[i]);
            }
        };
        phasePoolV5.run(workers,work);
        if(profile.enabled) {
            profile.calls[LocalProfile::FullGround]+=missField.size();
            profile.micros[LocalProfile::FullGround]+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-t0).count();
        }
        const std::size_t maxFields=modeCache?maximumModePhaseBanksV5:256u;
        for(std::size_t i=0u;i<missField.size();++i) {
            if(!fields[i])continue;
            if(groundFieldCache.size()>=maxFields)groundFieldCache.pop_back();
            groundFieldCache.insert(groundFieldCache.begin(),GroundFieldEntry{missField[i],std::move(*fields[i])});
        }
    }

    const std::vector<double>& groundSubexposuresV5(double cutoff,const std::vector<double>& full) {
        for(std::size_t idx=0;idx<groundSubCacheV5.size();++idx) {
            if(exactScalar(groundSubCacheV5[idx].cutoff,cutoff)) {
                if(idx>0) {
                    const auto offset=static_cast<std::ptrdiff_t>(idx);
                    std::rotate(groundSubCacheV5.begin(),groundSubCacheV5.begin()+offset,groundSubCacheV5.begin()+offset+1);
                }
                if(groundSubCacheV5.front().allKnown)return groundSubCacheV5.front().subexposure;
                const std::size_t subexposures=static_cast<std::size_t>(count)*p.exposureSamples;
                std::vector<std::size_t> missingTis;
                missingTis.reserve(subexposures);
                auto& entry=groundSubCacheV5.front();
                for(std::size_t ti=0u;ti<subexposures;++ti)if(ti>=entry.tiKnown.size()||!entry.tiKnown[ti])missingTis.push_back(ti);
                if(!missingTis.empty())computeGroundSubForTisSerialV5(full,missingTis,entry.subexposure,entry.tiKnown);
                entry.allKnown=true;
                const bool canShareSub=(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u);
                if(canShareSub)SharedGroundSubCacheV5::store(SharedGroundSubCacheV5::makeKey(colReticleV5Ptr,p,count,forward,up,cutoff),entry.subexposure);
                return entry.subexposure;
            }
        }
        const std::size_t subexposures=static_cast<std::size_t>(count)*p.exposureSamples;
        const bool canShareSub=(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u);
        SharedGroundSubKeyV5 shareKey{};
        if(canShareSub) {
            shareKey=SharedGroundSubCacheV5::makeKey(colReticleV5Ptr,p,count,forward,up,cutoff);
            std::vector<double> cachedSub;
            if(SharedGroundSubCacheV5::lookup(shareKey,cachedSub)&&cachedSub.size()==subexposures) {
                if(groundSubCacheV5.size()>=activeMaxPhaseBanksV5())groundSubCacheV5.pop_back();
                groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{cutoff,std::move(cachedSub),{},true});
                return groundSubCacheV5.front().subexposure;
            }
        }
        std::vector<double> sub(subexposures,0.0);
        const double* fullPtr=full.data();
        if(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u) {
            const auto& cr=*colReticleV5Ptr;
            const unsigned w=p.width,h=p.height;
            alignas(32) double fullT[128u*128u];
            std::array<std::uint8_t,128> colS0{},colG0{},colG1{},colS1{};
            unsigned activeCols[128];
            unsigned nActCols=0u;
            for(unsigned col=0u;col<w;++col) {
                double* dstCol=fullT+static_cast<std::size_t>(col)*h;
                for(unsigned row=0u;row<h;++row) {
                    dstCol[row]=fullPtr[static_cast<std::size_t>(row)*w+col];
                }
                unsigned s0=0u;
                while(s0<h&&dstCol[s0]==0.0)++s0;
                unsigned s1=h;
                while(s1>s0&&dstCol[s1-1u]==0.0)--s1;
                if(s0>=s1)continue;
                unsigned g0=s0;
                while(g0<s1&&dstCol[g0]==1.0)++g0;
                unsigned g1=s1;
                while(g1>g0&&dstCol[g1-1u]==1.0)--g1;
                colS0[col]=static_cast<std::uint8_t>(s0);
                colG0[col]=static_cast<std::uint8_t>(g0);
                colG1[col]=static_cast<std::uint8_t>(g1);
                colS1[col]=static_cast<std::uint8_t>(s1);
                activeCols[nActCols++]=col;
            }
            const bool useAvx2=movingInvHasAvx2();
            const double* wBase=cr.weights.data();
            const double* pBase=cr.colPrefix.data();
            const auto runSubRange=[&](std::size_t tiBegin,std::size_t tiEnd) noexcept {
                for(std::size_t ti=tiBegin;ti<tiEnd;++ti) {
                    const std::size_t base=ti*w;
                    double acc=0.0;
                    for(unsigned ci=0u;ci<nActCols;++ci) {
                        const unsigned col=activeCols[ci];
                        const unsigned r0=cr.rowBegin[base+col],r1=cr.rowEnd[base+col];
                        if(r0>=r1)continue;
                        const unsigned s0=colS0[col],g0=colG0[col],g1=colG1[col],s1=colS1[col];
                        if(r1<=s0||r0>=s1)continue;
                        const std::uint32_t off=cr.colOffsets[base+col];
                        const double* pCol=pBase+off;
                        const unsigned a0=r0>s0?r0:s0,b0=r1<g0?r1:g0;
                        if(b0>a0)acc+=pCol[(b0-r0)-1u]-(a0>r0?pCol[(a0-r0)-1u]:0.0);
                        const unsigned t0=r0>g0?r0:g0,t1=r1<g1?r1:g1;
                        if(t1>t0) {
                            const unsigned n=t1-t0;
                            const double* fCol=fullT+static_cast<std::size_t>(col)*h+t0;
                            const double* wCol=wBase+off+(t0-r0);
#if FSIM_MOVING_INV_HAS_AVX2
                            if(useAvx2)acc+=dotAvx2FmaV5(fCol,wCol,n);
                            else
#endif
                            {
                                for(unsigned i=0u;i<n;++i)acc+=fCol[i]*wCol[i];
                            }
                        }
                        const unsigned a1=r0>g1?r0:g1,b1=r1<s1?r1:s1;
                        if(b1>a1)acc+=pCol[(b1-r0)-1u]-(a1>r0?pCol[(a1-r0)-1u]:0.0);
                    }
                    sub[ti]=acc;
                }
            };
            const unsigned gsWorkers=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()
                ?std::min<unsigned>(ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5),static_cast<unsigned>(subexposures/32u)):1u;
            if(gsWorkers>=2u&&phasePoolV5.syncEnvironment()) {
                const auto gsWork=[&](unsigned worker) noexcept {
                    const std::size_t ti0=(subexposures*worker)/gsWorkers;
                    const std::size_t ti1=(subexposures*(worker+1u))/gsWorkers;
                    runSubRange(ti0,ti1);
                };
                phasePoolV5.run(gsWorkers,gsWork);
            } else {
                runSubRange(0u,subexposures);
            }
        } else if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
            const std::uint16_t* pixPtr=sparsePixelV5Ptr->data();
            const double* solPtr=sparseSolidV5Ptr->data();
            const double* wgtPtr=sparseWeightV5Ptr->data();
            for(std::size_t ti=0;ti<subexposures;++ti) {
                double acc=0.0;
                const std::size_t beginIdx=(*sparseOffsetV5Ptr)[ti],endIdx=(*sparseOffsetV5Ptr)[ti+1];
                for(std::size_t idx=beginIdx;idx<endIdx;++idx) {
                    acc+=fullPtr[pixPtr[idx]]*solPtr[idx]*wgtPtr[idx]/pixelArea*invExposureV5;
                }
                sub[ti]=acc;
            }
        } else {
            const double* solidPtr=optics.solidAngles.data();
            for(std::size_t ti=0;ti<subexposures;++ti) {
                double acc=0.0;
                const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                for(std::size_t i=0;i<pixels;++i) {
                    acc+=fullPtr[i]*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                }
                sub[ti]=acc;
            }
        }
        if(canShareSub)SharedGroundSubCacheV5::store(shareKey,sub);
        if(groundSubCacheV5.size()>=activeMaxPhaseBanksV5())groundSubCacheV5.pop_back();
        groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{cutoff,std::move(sub),{},true});
        return groundSubCacheV5.front().subexposure;
    }

    // Stateless serial groundSubexposuresV5 calculation for parallel per-cutoff batching.
    void computeGroundSubexposuresSerialV5(const std::vector<double>& full,std::vector<double>& sub) const {
        const std::size_t subexposures=static_cast<std::size_t>(count)*p.exposureSamples;
        sub.assign(subexposures,0.0);
        const double* fullPtr=full.data();
        if(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u) {
            const auto& cr=*colReticleV5Ptr;
            const unsigned w=p.width,h=p.height;
            alignas(32) double fullT[128u*128u];
            std::array<std::uint8_t,128> colS0{},colG0{},colG1{},colS1{};
            unsigned activeCols[128];
            unsigned nActCols=0u;
            for(unsigned col=0u;col<w;++col) {
                double* dstCol=fullT+static_cast<std::size_t>(col)*h;
                for(unsigned row=0u;row<h;++row)dstCol[row]=fullPtr[static_cast<std::size_t>(row)*w+col];
                unsigned s0=0u;while(s0<h&&dstCol[s0]==0.0)++s0;
                unsigned s1=h;while(s1>s0&&dstCol[s1-1u]==0.0)--s1;
                if(s0>=s1)continue;
                unsigned g0=s0;while(g0<s1&&dstCol[g0]==1.0)++g0;
                unsigned g1=s1;while(g1>g0&&dstCol[g1-1u]==1.0)--g1;
                colS0[col]=static_cast<std::uint8_t>(s0);colG0[col]=static_cast<std::uint8_t>(g0);
                colG1[col]=static_cast<std::uint8_t>(g1);colS1[col]=static_cast<std::uint8_t>(s1);
                activeCols[nActCols++]=col;
            }
            const bool useAvx2=movingInvHasAvx2();
            const double* wBase=cr.weights.data();
            const double* pBase=cr.colPrefix.data();
            for(std::size_t ti=0u;ti<subexposures;++ti) {
                const std::size_t base=ti*w;
                double acc=0.0;
                for(unsigned ci=0u;ci<nActCols;++ci) {
                    const unsigned col=activeCols[ci];
                    const unsigned r0=cr.rowBegin[base+col],r1=cr.rowEnd[base+col];
                    if(r0>=r1)continue;
                    const unsigned s0=colS0[col],g0=colG0[col],g1=colG1[col],s1=colS1[col];
                    if(r1<=s0||r0>=s1)continue;
                    const std::uint32_t off=cr.colOffsets[base+col];
                    const double* pCol=pBase+off;
                    const unsigned a0=r0>s0?r0:s0,b0=r1<g0?r1:g0;
                    if(b0>a0)acc+=pCol[(b0-r0)-1u]-(a0>r0?pCol[(a0-r0)-1u]:0.0);
                    const unsigned t0=r0>g0?r0:g0,t1=r1<g1?r1:g1;
                    if(t1>t0) {
                        const unsigned n=t1-t0;
                        const double* fCol=fullT+static_cast<std::size_t>(col)*h+t0;
                        const double* wCol=wBase+off+(t0-r0);
#if FSIM_MOVING_INV_HAS_AVX2
                        if(useAvx2)acc+=dotAvx2FmaV5(fCol,wCol,n);
                        else
#endif
                        {
                            for(unsigned i=0u;i<n;++i)acc+=fCol[i]*wCol[i];
                        }
                    }
                    const unsigned a1=r0>g1?r0:g1,b1=r1<s1?r1:s1;
                    if(b1>a1)acc+=pCol[(b1-r0)-1u]-(a1>r0?pCol[(a1-r0)-1u]:0.0);
                }
                sub[ti]=acc;
            }
        } else if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
            const std::uint16_t* pixPtr=sparsePixelV5Ptr->data();
            const double* solPtr=sparseSolidV5Ptr->data();
            const double* wgtPtr=sparseWeightV5Ptr->data();
            for(std::size_t ti=0u;ti<subexposures;++ti) {
                double acc=0.0;
                const std::size_t beginIdx=(*sparseOffsetV5Ptr)[ti],endIdx=(*sparseOffsetV5Ptr)[ti+1];
                for(std::size_t idx=beginIdx;idx<endIdx;++idx)
                    acc+=fullPtr[pixPtr[idx]]*solPtr[idx]*wgtPtr[idx]/pixelArea*invExposureV5;
                sub[ti]=acc;
            }
        } else {
            const double* solidPtr=optics.solidAngles.data();
            for(std::size_t ti=0u;ti<subexposures;++ti) {
                double acc=0.0;
                const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                for(std::size_t i=0u;i<pixels;++i)acc+=fullPtr[i]*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                sub[ti]=acc;
            }
        }
    }

    // Parallel batch builder for uncached full ground fields and subexposures across cutoffs.
    void prepareGroundFieldsBatchV5(const std::vector<double>& cutoffs) {
        if(cutoffs.size()<2u||regionalOperator!=RegionalOperator::ConicFastV5||!certifiedArithmeticV2())return;
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        if(maxW<2u||!phasePoolV5.syncEnvironment())return;
        std::vector<double> missField;
        std::vector<std::uint64_t> seenF;
        for(const double cut:cutoffs) {
            const auto key=cutoffBits(cut);
            bool found=false;
            for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cut)){found=true;break;}
            if(!found&&std::find(seenF.begin(),seenF.end(),key)==seenF.end()) {
                seenF.push_back(key);missField.push_back(cut);
            }
        }
        if(missField.size()>=2u) {
            const auto t0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
            const bool canShareSub=(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u);
            std::vector<std::optional<std::vector<double>>> fields(missField.size());
            std::vector<std::vector<double>> subs(missField.size());
            std::atomic<std::size_t> nextIdx{0u};
            const unsigned workers=std::min(maxW,static_cast<unsigned>(missField.size()));
            const auto work=[&](unsigned) noexcept {
                while(true) {
                    const std::size_t i=nextIdx.fetch_add(1u,std::memory_order_relaxed);
                    if(i>=missField.size())break;
                    fields[i]=ThermalReticleReceiverV1::unitGroundFieldV1(p,forward,up,missField[i]);
                    if(fields[i]) {
                        if(canShareSub) {
                            const auto sk=SharedGroundSubCacheV5::makeKey(colReticleV5Ptr,p,count,forward,up,missField[i]);
                            if(!SharedGroundSubCacheV5::lookup(sk,subs[i])) {
                                computeGroundSubexposuresSerialV5(*fields[i],subs[i]);
                                SharedGroundSubCacheV5::store(sk,subs[i]);
                            }
                        } else {
                            computeGroundSubexposuresSerialV5(*fields[i],subs[i]);
                        }
                    }
                }
            };
            phasePoolV5.run(workers,work);
            if(profile.enabled) {
                profile.calls[LocalProfile::FullGround]+=missField.size();
                profile.micros[LocalProfile::FullGround]+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-t0).count();
            }
            const std::size_t maxFields=modeCache?maximumModePhaseBanksV5:256u;
            for(std::size_t i=0u;i<missField.size();++i) {
                if(!fields[i])continue;
                if(groundFieldCache.size()>=maxFields)groundFieldCache.pop_back();
                groundFieldCache.insert(groundFieldCache.begin(),GroundFieldEntry{missField[i],std::move(*fields[i])});
                bool hasSub=false;
                for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,missField[i])&&e.allKnown){hasSub=true;break;}
                if(!hasSub) {
                    if(groundSubCacheV5.size()>=activeMaxPhaseBanksV5())groundSubCacheV5.pop_back();
                    groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{missField[i],std::move(subs[i]),{},true});
                }
            }
        }
        // Also batch any cutoffs that already had groundField cached but miss groundSubCacheV5.
        std::vector<std::pair<double,const std::vector<double>*>> missSub;
        std::vector<std::uint64_t> seenS;
        for(const double cut:cutoffs) {
            const auto key=cutoffBits(cut);
            bool hasSub=false;
            for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cut)&&e.allKnown){hasSub=true;break;}
            if(!hasSub&&std::find(seenS.begin(),seenS.end(),key)==seenS.end()) {
                for(const auto& fe:groundFieldCache) {
                    if(exactScalar(fe.cutoff,cut)){seenS.push_back(key);missSub.emplace_back(cut,&fe.field);break;}
                }
            }
        }
        if(missSub.size()>=2u) {
            const bool canShareSub=(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u);
            std::vector<std::vector<double>> subs(missSub.size());
            std::atomic<std::size_t> nextIdx{0u};
            const unsigned workers=std::min(maxW,static_cast<unsigned>(missSub.size()));
            const auto work=[&](unsigned) noexcept {
                while(true) {
                    const std::size_t i=nextIdx.fetch_add(1u,std::memory_order_relaxed);
                    if(i>=missSub.size())break;
                    if(canShareSub) {
                        const auto sk=SharedGroundSubCacheV5::makeKey(colReticleV5Ptr,p,count,forward,up,missSub[i].first);
                        if(!SharedGroundSubCacheV5::lookup(sk,subs[i])) {
                            computeGroundSubexposuresSerialV5(*missSub[i].second,subs[i]);
                            SharedGroundSubCacheV5::store(sk,subs[i]);
                        }
                    } else {
                        computeGroundSubexposuresSerialV5(*missSub[i].second,subs[i]);
                    }
                }
            };
            phasePoolV5.run(workers,work);
            for(std::size_t i=0u;i<missSub.size();++i) {
                bool updated=false;
                for(auto& e:groundSubCacheV5) {
                    if(exactScalar(e.cutoff,missSub[i].first)) {
                        e.subexposure=std::move(subs[i]);e.tiKnown.clear();e.allKnown=true;updated=true;break;
                    }
                }
                if(!updated) {
                    if(groundSubCacheV5.size()>=activeMaxPhaseBanksV5())groundSubCacheV5.pop_back();
                    groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{missSub[i].first,std::move(subs[i]),{},true});
                }
            }
        }
    }

    std::optional<bool> parallelRegionalPhasesV5(const Shape& q,unsigned branch,
        const Trajectory& source,const std::vector<double>& full,
        const std::vector<unsigned>* subset=nullptr) {
        if(regionalOperator!=RegionalOperator::ConicFastV5||!certifiedArithmeticV2())return false;
        if(!regionalShape||!exactCoordinates(*regionalShape,q)||regionalBranch!=branch) {
            regionalShape=q;regionalBranch=branch;regionalPhases.assign(count,0);regionalKnown.assign(count,false);
        }
        const auto& groundSub=groundSubexposuresV5(q[6],full);
        const double* groundSubPtr=groundSub.data();
        const double margin=9*p.psfSigmaRad,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
        const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
        const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
        const double areaScale=(q[4]*q[5])/pixelArea;
        const bool haveSubSource=source.subexposureSource.size()==static_cast<std::size_t>(count)*p.exposureSamples;
        const double* subSourcePtr=haveSubSource?source.subexposureSource.data():nullptr;
        std::vector<unsigned> jobs;
        const auto classifyPhase=[&](unsigned j) {
            if(j>=count||regionalKnown[j])return;
            bool needsConic=false;
            double trivialSum=0.0;
            for(unsigned k=0;k<p.exposureSamples;++k) {
                const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                if(source.levelMin[ti]>=q[6]) {
                    trivialSum+=groundSubPtr[ti];
                } else if(subSourcePtr&&source.levelMax[ti]<q[6]) {
                    if(source.x[ti]-.5*q[4]>=fLeft&&source.x[ti]+.5*q[4]<=fRight&&
                       source.y[ti]-.5*q[5]>=fBottom&&source.y[ti]+.5*q[5]<=fTop) {
                        trivialSum+=groundSubPtr[ti]-areaScale*subSourcePtr[ti];
                    } else {
                        const std::array<double,4> regionClip{{source.x[ti]-.5*q[4],source.x[ti]+.5*q[4],source.y[ti]-.5*q[5],source.y[ti]+.5*q[5]}};
                        double occDot=0.0;
                        if(contractPureGroundClippedV5(ti,regionClip,fLeft,fRight,fBottom,fTop,occDot)) {
                            trivialSum+=groundSubPtr[ti]-occDot;
                        } else {
                            needsConic=true;
                            break;
                        }
                    }
                } else {
                    needsConic=true;
                    break;
                }
            }
            if(!needsConic) {
                regionalPhases[j]=trivialSum;
                regionalKnown[j]=true;
            } else {
                jobs.push_back(j);
            }
        };
        if(subset) {
            jobs.reserve(subset->size());
            for(const unsigned j:*subset)classifyPhase(j);
        } else {
            jobs.reserve(count);
            for(unsigned j=0;j<count;++j)classifyPhase(j);
        }
        if(jobs.empty())return true;
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        if(maxW<2)return false;
        if(!phasePoolV5.syncEnvironment())return false;
        struct Statistics {
            std::size_t phases=0,regions=0,requests=0,fields=0,fallbacks=0,accelerated=0,native=0;
            double maximumError=0,renderUs=0;
        };
        std::array<Statistics,maximumPhaseWorkersV5> statistics{};
        std::array<std::exception_ptr,maximumPhaseWorkersV5> errors{};
        std::atomic<std::size_t> next{0};std::atomic<bool> refused{false};
        const auto nativeForward=unit(forward),nativeUp=unit(up);
        auto nativeRight=unit(cross(nativeForward,nativeUp));
        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
        const double a=dot(nativeForward,nativeUp),b=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
        const auto eligible=[&](const std::array<double,4>& region) {
            const double left=std::max(fLeft,region[0]);
            const double rightEdge=std::min(fRight,region[1]);
            const double bottom=std::max(fBottom,region[2]);
            const double top=std::min(fTop,region[3]);
            if(!(rightEdge>left)||!(top>bottom))return true;
            const double maxTx=std::max(std::abs(std::tan(left)),std::abs(std::tan(rightEdge)));
            const double maxTy=std::max(std::abs(std::tan(bottom)),std::abs(std::tan(top)));
            const double maxN=std::nextafter(std::abs(a)+std::nextafter(std::abs(b)*maxTx,infinity),infinity);
            return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
        };
        CachedPhaseBank* bankEntry=nullptr;
        for(std::size_t idx=0;idx<phaseBankCacheV5.size();++idx) {
            if(exactScalar(phaseBankCacheV5[idx].cutoff,q[6])) {
                if(idx>0) {
                    const auto offset=static_cast<std::ptrdiff_t>(idx);
                    std::rotate(phaseBankCacheV5.begin(),phaseBankCacheV5.begin()+offset,phaseBankCacheV5.begin()+offset+1);
                }
                bankEntry=&phaseBankCacheV5.front();
                break;
            }
        }
        if(!bankEntry) {
            conic_moments_v4::Request request;request.width=p.width;request.height=p.height;
            request.pixelPitchRad=p.pixelPitchRad;request.psfSigmaRad=p.psfSigmaRad;request.cutoff=q[6];
            request.pointing={{forward.x,forward.y,forward.z}};request.up={{up.x,up.y,up.z}};
            const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
            auto newBank=std::shared_ptr<conic_moments_v4::Bank>(conic_moments_v4::Bank::prepareCachedSharedV5(request));
            if(phaseBankCacheV5.size()>=activeMaxPhaseBanksV5())phaseBankCacheV5.pop_back();
            phaseBankCacheV5.insert(phaseBankCacheV5.begin(),CachedPhaseBank{q[6],std::move(newBank),0ull,0ull});
            bankEntry=&phaseBankCacheV5.front();
            if(profile.enabled) {
                ++profile.conicBanks;
                profile.conicSetupUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
            }
        }
        const conic_moments_v4::Bank* phaseBankPtr=bankEntry->bank.get();
        // Pre-warm cold degree-3 bank columns concurrently across workers even
        // when jobs.size() == 1 so a new cutoff never warms 64-128 columns serially.
        unsigned warmColBegin=p.width,warmColEnd=0,coldCols=0;
        if(phaseBankPtr) {
            double minX=infinity,maxX=-infinity;
            for(const unsigned j:jobs) {
                for(unsigned k=0;k<p.exposureSamples;++k) {
                    const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                    if(source.x[ti]<minX)minX=source.x[ti];
                    if(source.x[ti]>maxX)maxX=source.x[ti];
                }
            }
            if(minX<=maxX) {
                const double rLeft=std::max(fLeft,minX-.5*q[4]);
                const double rRight=std::min(fRight,maxX+.5*q[4]);
                for(unsigned col=0;col<p.width;++col) {
                    const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                    const double cLeft=std::max(rLeft,std::max(-1.55,px0-margin));
                    const double cRight=std::min(rRight,std::min(1.55,px1+margin));
                    if(cRight>cLeft) {
                        if(col<warmColBegin)warmColBegin=col;
                        warmColEnd=col+1;
                        if(!bankEntry->columnWarmed(col))++coldCols;
                    }
                }
            }
        }
        const unsigned workers=std::min(maxW,std::max<unsigned>(static_cast<unsigned>(jobs.size()),coldCols));
        if(workers<2&&jobs.size()<2)return false;
        std::atomic<unsigned> nextWarmCol{warmColBegin};
        const bool needWarm=phaseBankPtr&&coldCols>0&&warmColBegin<warmColEnd;
        const auto work=[&](unsigned worker) noexcept {
            try {
                if(needWarm) {
                    while(true) {
                        const unsigned col=nextWarmCol.fetch_add(1,std::memory_order_relaxed);
                        if(col>=warmColEnd)break;
                        if(!bankEntry->columnWarmed(col))phaseBankPtr->ensureColumnV5(col);
                    }
                }
                auto& stats=statistics[worker];
                auto& workspace=phaseWorkspacesV5[worker];
                while(!refused.load(std::memory_order_relaxed)) {
                    const auto index=next.fetch_add(1,std::memory_order_relaxed);if(index>=jobs.size())break;
                    ++stats.phases;
                    const unsigned j=jobs[index];double value=0;
                    const auto evalFallbackSub=[&](std::size_t ti,const std::array<double,4>& region) -> bool {
                        const double* occultedPtr=nullptr;
                        std::optional<std::vector<double>> fallbackOcculted;
                        if(phaseBankPtr&&eligible(region)) {
                            const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                            if(colReticleV5Ptr&&colReticleV5Ptr->ready) {
                                double occDot=0.0,maxErr=0.0;
                                if(phaseBankPtr->evaluateFastContractV5(region,colReticleV5Ptr->view(ti),occDot,maxErr)) {
                                    if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                    ++stats.fields;stats.maximumError=std::max(stats.maximumError,maxErr);
                                    value+=groundSubPtr[ti]-occDot;
                                    return true;
                                }
                            }
                            const bool hasPre=ti<source.precomputedRegions.size()&&source.precomputedRegions[ti].valid;
                            const bool ok=hasPre
                                ?phaseBankPtr->evaluateFastPreparedIntoV5(source.precomputedRegions[ti],workspace)
                                :phaseBankPtr->evaluateFastIntoV5(region,workspace);
                            if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                            if(ok&&workspace.field.size()==pixels) {
                                ++stats.fields;stats.maximumError=std::max(stats.maximumError,workspace.maxError);
                                occultedPtr=workspace.field.data();
                            }
                        }
                        if(!occultedPtr) {
                            ++stats.fallbacks;
                            bool accelerated=false;
                            fallbackOcculted=exactCalibration
                                ?ThermalReticleReceiverV1::unitGroundFieldMemoV2(p,forward,up,q[6],region,[&](){return &full;},&accelerated)
                                :ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,q[6],region,[&](){return &full;},&accelerated);
                            if(accelerated)++stats.accelerated;else ++stats.native;
                            if(fallbackOcculted)occultedPtr=fallbackOcculted->data();
                        }
                        if(!occultedPtr){refused.store(true,std::memory_order_relaxed);return false;}
                        const double* fullPtr=full.data();
                        if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                            const std::size_t beginIdx=(*sparseOffsetV5Ptr)[ti],endIdx=(*sparseOffsetV5Ptr)[ti+1];
                            accumulateSparseDiffV5(value,fullPtr,occultedPtr,
                                sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                                beginIdx,endIdx,pixelArea,invExposureV5);
                        } else {
                            const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                            const double* solidPtr=optics.solidAngles.data();
                            for(std::size_t i=0;i<pixels;++i) {
                                const double field=fullPtr[i]-occultedPtr[i];
                                if(field==0.0)continue;
                                value+=field*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                            }
                        }
                        return true;
                    };
                    const bool canBatchSub=(phaseBankPtr&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.exposureSamples>=2u&&p.exposureSamples<=4u);
                    std::array<std::array<double,4>,4> mwRegs{};
                    std::array<conic_moments_v4::ColumnWeightsView,4> mwWeights{};
                    std::array<std::size_t,4> mwTis{};
                    unsigned nMw=0u;
                    for(unsigned k=0;k<p.exposureSamples;++k) {
                        const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                        if(source.levelMin[ti]>=q[6]) {
                            value+=groundSubPtr[ti];
                            continue;
                        }
                        if(subSourcePtr&&source.levelMax[ti]<q[6]) {
                            if(source.x[ti]-.5*q[4]>=fLeft&&source.x[ti]+.5*q[4]<=fRight&&
                               source.y[ti]-.5*q[5]>=fBottom&&source.y[ti]+.5*q[5]<=fTop) {
                                value+=groundSubPtr[ti]-areaScale*subSourcePtr[ti];
                                continue;
                            }
                            const std::array<double,4> regionClip{{source.x[ti]-.5*q[4],source.x[ti]+.5*q[4],source.y[ti]-.5*q[5],source.y[ti]+.5*q[5]}};
                            double occDot=0.0;
                            if(contractPureGroundClippedV5(ti,regionClip,fLeft,fRight,fBottom,fTop,occDot)) {
                                value+=groundSubPtr[ti]-occDot;
                                continue;
                            }
                        }
                        ++stats.regions;++stats.requests;
                        const std::array<double,4> region{{source.x[ti]-.5*q[4],source.x[ti]+.5*q[4],source.y[ti]-.5*q[5],source.y[ti]+.5*q[5]}};
                        if(canBatchSub&&eligible(region)) {
                            mwRegs[nMw]=region;
                            mwWeights[nMw]=colReticleV5Ptr->view(ti);
                            mwTis[nMw]=ti;
                            ++nMw;
                        } else {
                            if(!evalFallbackSub(ti,region))break;
                        }
                    }
                    if(nMw>0u&&!refused.load(std::memory_order_relaxed)) {
                        double mwDots[4]{},mwErrs[4]{};
                        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                        if(phaseBankPtr->evaluateFastContractMultiWeightsV5(mwRegs.data(),mwWeights.data(),nMw,mwDots,mwErrs)) {
                            if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                            for(unsigned m=0u;m<nMw;++m) {
                                ++stats.fields;
                                stats.maximumError=std::max(stats.maximumError,mwErrs[m]);
                                value+=groundSubPtr[mwTis[m]]-mwDots[m];
                            }
                        } else {
                            for(unsigned m=0u;m<nMw;++m) {
                                if(!evalFallbackSub(mwTis[m],mwRegs[m]))break;
                            }
                        }
                    }
                    regionalPhases[j]=value;
                }
            } catch(...) {errors[worker]=std::current_exception();refused.store(true,std::memory_order_relaxed);}
        };
        LocalTimer timer(&profile,LocalProfile::Regional);
        phasePoolV5.run(workers,work);
        if(needWarm)bankEntry->markWarmedRange(warmColBegin,warmColEnd);
        for(const auto& error:errors)if(error)std::rethrow_exception(error);
        std::size_t activeWorkers=0;
        for(const auto& stats:statistics) {
            if(stats.phases)++activeWorkers;
            diagnostic.regionalFields+=stats.regions;
            if(profile.enabled) {
                profile.conicRequests+=stats.requests;
                profile.conicFields+=stats.fields;profile.conicFallbacks+=stats.fallbacks;
                profile.parallelFields+=stats.regions;profile.conicRenderUs+=stats.renderUs;
                profile.regionalAccelerated+=stats.accelerated;profile.regionalNative+=stats.native;
                profile.conicMaximumError=std::max(profile.conicMaximumError,stats.maximumError);
            }
        }
        if(profile.enabled){++profile.parallelBatches;profile.parallelWorkersPeak=std::max(profile.parallelWorkersPeak,activeWorkers);}
        if(refused.load(std::memory_order_relaxed)){diagnostic.refusal=22;return std::nullopt;}
        for(const auto j:jobs)regionalKnown[j]=true;
        return true;
    }
    void prepareSubsetMaps() {
        if(subsetPrepared)return;
        subsetPrepared=true;
        if(!certifiedArithmeticV2()||!(alpha>0&&alpha<=1)||std::fegetround()!=FE_TONEAREST)return;
        if(!std::all_of(optics.timeWeights.begin(),optics.timeWeights.end(),[](double value){return std::isfinite(value)&&value>=0&&value<=1;}))return;
        long double total=0;for(const auto solid:optics.solidAngles)total+=std::abs(static_cast<long double>(solid))/pixelArea;
        // A native unit-field integral is clipped before normal division;
        // the original subtraction costs only a few normal operations.
        // Each unit field is therefore <2, so |full-occulted|<4.
        // Every reticle transmission lies in[0,1]. All actual native weighted
        // products/divisions/summations are covered by this gamma factor.
        backgroundPhaseBound=upperPositive(4*total*(1+roundGamma(8*pixels*p.exposureSamples+16)));
        if(!std::isfinite(backgroundPhaseBound)||backgroundPhaseBound<std::numeric_limits<double>::min()*count)return;
        polePhaseBound=upperPositive((backgroundPhaseBound+16*count*std::numeric_limits<double>::denorm_min())/(1-roundGamma(16*count+16)));
        backgroundNormBound=upperPositive(std::sqrt(static_cast<long double>(count))*polePhaseBound);
        double growth=1;for(std::size_t i=0;i<optics.nuisance.size();++i)growth=upperPositive(static_cast<long double>(growth)*(1+4*roundGamma(count+6)));
        projectionRoundFactor=upperPositive(static_cast<long double>(growth)-1);
        const double beta=1-alpha;
        for(const unsigned stride:{8u,4u,2u}) {
            auto map=makeSubsetMap(stride,beta,data,optics.nuisance,backgroundNormBound);
            if(map.valid)subsetMaps.push_back(std::move(map));
        }
    }
    bool certifiedModeRefusal(const Shape& q,unsigned branch,double maximumCost) {
        LocalTimer timer(&profile,LocalProfile::SubsetWork);
        if(!valid(q)||!(maximumCost>=0)||!std::isfinite(maximumCost))return false;
        if(lastBasis&&lastShape&&exactCoordinates(*lastShape,q)&&lastBranch==branch)return false;
        // Calibration is visited even when the fixed hypothesis is rejected;
        // no background-null search or planned cutoff is removed.
        if(!calibration(q[6]))return false;
        auto* source=prepare(q,branch);if(!source)return false;
        if(source->path.stationary||q[4]==0||q[5]==0||source->minimumLevel>=q[6]||source->maximumLevel<q[6])return false;
        // A partial-cost refusal must not hide a native failure at an
        // unrendered phase. Validate every required region before pruning.
        for(std::size_t ti=0;ti<source->x.size();++ti) {
            if(source->levelMin[ti]>=q[6])continue;
            const std::array<double,4> region{{source->x[ti]-.5*q[4],source->x[ti]+.5*q[4],source->y[ti]-.5*q[5],source->y[ti]+.5*q[5]}};
            if(!std::all_of(region.begin(),region.end(),[](double value){return std::isfinite(value)&&std::abs(value)<=1.55;})||
                !(region[1]>region[0])||!(region[3]>region[2]))return false;
        }
        prepareSubsetMaps();if(subsetMaps.empty())return false;
        const auto& sourceProjected=source->projectedSource;
        const auto* full=groundField(q[6]);if(!full)return false;
        const double beta=1-alpha,tiny=std::numeric_limits<double>::denorm_min();
        const double lop=upperPositive(std::sqrt(1+static_cast<long double>(beta)*beta));
        const double sourceNorm=vectorUpper(sourceProjected);
        for(const auto& map:subsetMaps) {
            if(profile.enabled)++profile.subsetChecks;
            if(regionalOperator==RegionalOperator::ConicFastV5) {
                const auto parallel=parallelRegionalPhasesV5(q,branch,*source,*full,&map.phases);
                if(!parallel)return false;
            }
            const auto rows=map.phases.size();if(rows==0u||rows>count)continue;
            std::vector<double> input(rows),sourceInput(rows);
            for(std::size_t row=0;row<rows;++row) {
                const auto j=map.phases[row];const auto value=regionalPhase(q,branch,j,*source,*full);if(!value)return false;
                input[row]=alpha*(*value);
                sourceInput[row]=std::fma(-beta,sourceProjected[j-1],sourceProjected[j]);
            }
            const auto apply=[&](const std::vector<double>& values) {
                std::vector<double> result(rows,0.0);
                for(std::size_t row=0;row<rows;++row)for(std::size_t col=0;col<rows;++col)result[row]+=map.matrix[row][col]*values[col];
                return result;
            };
            std::array<std::vector<double>,2> columns{{apply(input),apply(sourceInput)}};
            const double inputNorm=vectorUpper(input),sourceInputNorm=vectorUpper(sourceInput);
            const double poleError=upperPositive(std::sqrt(static_cast<long double>(rows))*roundGamma(20)*polePhaseBound+16*static_cast<double>(rows)*tiny);
            const double projectionError=upperPositive(projectionRoundFactor*backgroundNormBound+4*static_cast<double>(count*optics.nuisance.size())*tiny*(1+projectionRoundFactor));
            const double projectedNorm=upperPositive((1+projectionRoundFactor)*backgroundNormBound);
            const double backgroundError=upperPositive(map.operatorBound*(poleError+lop*(projectionError+roundGamma(5)*projectedNorm))+
                map.coefficientLeak+roundGamma(2*rows+4)*map.matrixNorm*inputNorm+static_cast<double>(rows*rows)*tiny);
            const double sourceError=upperPositive(map.operatorBound*(roundGamma(2)*sourceInputNorm+lop*roundGamma(5)*sourceNorm+static_cast<double>(rows)*tiny)+
                roundGamma(2*rows+4)*map.matrixNorm*sourceInputNorm+static_cast<double>(rows*rows)*tiny);
            // The original full score squares and sums rounded residuals.
            // Include its positive-sum relative error and absolute underflow.
            const auto fullNorm=std::sqrt((static_cast<long double>(maximumCost)+count*tiny)/(1-roundGamma(2*count+8)));
            const double allowed=upperPositive(map.operatorBound*lop*fullNorm);
            if(certifiedSubsetRefusalV2(map.target,std::move(columns),map.targetError,{{backgroundError,sourceError}},allowed)) {
                if(profile.enabled)++profile.subsetRefusals;
                return true;
            }
        }
        if(profile.enabled)++profile.subsetFallbacks;
        return false;
    }

    bool valid(const Shape& q) const {
        return std::all_of(q.begin(),q.end(),[](double x){return std::isfinite(x);})&&
            std::abs(q[0])<=halfX&&std::abs(q[2])<=halfX&&std::abs(q[1])<=halfY&&std::abs(q[3])<=halfY&&
            q[4]>=0&&q[4]<=2*halfX&&q[5]>=0&&q[5]<=2*halfY&&q[6]>=low&&q[6]<=high;
    }
    struct BasisView {
        const std::vector<double>* raw0=nullptr;
        const std::vector<double>* raw1=nullptr;
        const std::vector<double>* proj0=nullptr;
        const std::vector<double>* proj1=nullptr;
        bool sourceRelativeGround=false;
        double raw0DotUnif=0.0,raw0DotTran=0.0;
        bool hasRaw0Dots=false;
    };
    bool basisView(const Shape& q,unsigned branch,BasisView& out) {
        if(lastBasis&&lastShape&&exactCoordinates(*lastShape,q)&&lastBranch==branch) {
            out={lastBasis->raw[0].size()==count?&lastBasis->raw[0]:nullptr,&lastBasis->raw[1],
                 &lastBasis->projected[0],&lastBasis->projected[1],
                 lastBasis->sourceRelativeGround,lastBasis->raw0DotUnif,lastBasis->raw0DotTran,lastBasis->hasRaw0Dots};
            return true;
        }
        if(!valid(q))return false;
        const auto* ground=calibration(q[6]);if(!ground)return false;
        auto* source=prepare(q,branch);if(!source)return false;
        if(!source->path.stationary&&(q[4]==0||q[5]==0||source->minimumLevel>=q[6]||source->maximumLevel<q[6])) {
            ++diagnostic.basisEvaluations;
            if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
            out={ground->hasRaw?&ground->raw:nullptr,&source->rawSource,&ground->wave,&source->projectedSource,
                q[4]>0&&q[5]>0&&source->maximumLevel<q[6],ground->dotUnif,ground->dotTran,ground->hasDots};
            return true;
        }
        if(source->path.stationary&&!exactCalibration) {
            if(q[4]==0||q[5]==0) {
                ++diagnostic.basisEvaluations;
                if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
                out={ground->hasRaw?&ground->raw:nullptr,&source->rawSource,&ground->wave,&source->projectedSource,
                     false,ground->dotUnif,ground->dotTran,ground->hasDots};
                return true;
            }
            const double marginS=9*p.psfSigmaRad;
            const double fLS=std::max(-1.55,-halfX-marginS),fRS=std::min(1.55,halfX+marginS);
            const double fBS=std::max(-1.55,-halfY-marginS),fTS=std::min(1.55,halfY+marginS);
            const double x0=q[0]-.5*q[4],x1=q[0]+.5*q[4],y0=q[1]-.5*q[5],y1=q[1]+.5*q[5];
            const double cl=std::max(fLS,x0),cr=std::min(fRS,x1),cb=std::max(fBS,y0),ct=std::min(fTS,y1);
            if(!(cr>cl)||!(ct>cb)) {
                ++diagnostic.basisEvaluations;
                if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
                out={ground->hasRaw?&ground->raw:nullptr,&source->rawSource,&ground->wave,&source->projectedSource,
                     false,ground->dotUnif,ground->dotTran,ground->hasDots};
                return true;
            }
            const auto stLevels=levelBounds(.5*(cl+cr),.5*(cb+ct),cr-cl,ct-cb);
            if(stLevels[0]>=q[6]) {
                ++diagnostic.basisEvaluations;
                if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
                out={ground->hasRaw?&ground->raw:nullptr,&source->rawSource,&ground->wave,&source->projectedSource,
                     false,ground->dotUnif,ground->dotTran,ground->hasDots};
                return true;
            }
            if(stLevels[1]<q[6]&&x0>=fLS&&x1<=fRS&&y0>=fBS&&y1<=fTS) {
                ++diagnostic.basisEvaluations;
                if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
                out={ground->hasRaw?&ground->raw:nullptr,&source->rawSource,&ground->wave,&source->projectedSource,
                     true,ground->dotUnif,ground->dotTran,ground->hasDots};
                return true;
            }
        }
        if(!basis(q,branch))return false;
        out={lastBasis->raw[0].size()==count?&lastBasis->raw[0]:nullptr,&lastBasis->raw[1],
             &lastBasis->projected[0],&lastBasis->projected[1],lastBasis->sourceRelativeGround,
             lastBasis->raw0DotUnif,lastBasis->raw0DotTran,lastBasis->hasRaw0Dots};
        return true;
    }
    std::optional<Basis> basis(const Shape& q,unsigned branch) {
        LocalTimer timer(&profile,LocalProfile::BasisWork);
        if(profile.enabled&&profile.calls[LocalProfile::BasisWork]%256==0) {
            profile.checkpoint("basis.progress");
            if(gaussianMemoV5) {
                const auto work=gaussianMemoV5->work();
                std::fprintf(stderr,"MOVING_GAUSSIAN_MEMO {\"basis_calls\":%zu,\"hits\":%zu,\"misses\":%zu,\"entries\":%zu,\"charged_bytes\":%zu}\n",
                    profile.calls[LocalProfile::BasisWork],work.hits,work.misses,work.entries,work.chargedBytes);
            }
        }
        if(!valid(q))return std::nullopt;
        if(lastBasis&&lastShape&&exactCoordinates(*lastShape,q)&&lastBranch==branch)return lastBasis;
        const auto* ground=calibration(q[6]);if(!ground)return std::nullopt;
        auto* source=prepare(q,branch);if(!source)return std::nullopt;
        ++diagnostic.basisEvaluations;Basis answer;answer.raw[1]=source->rawSource;
        bool usedGroundRaw=false;
        bool projAlreadyBuilt=false;
        if(source->path.stationary) {
            if(q[4]>0&&q[5]>0) {
                const std::array<double,4> region{{q[0]-.5*q[4],q[0]+.5*q[4],q[1]-.5*q[5],q[1]+.5*q[5]}};
                bool handledFast=false;
                if(!exactCalibration) {
                    const double marginS=9*p.psfSigmaRad;
                    const double fLS=std::max(-1.55,-halfX-marginS),fRS=std::min(1.55,halfX+marginS);
                    const double fBS=std::max(-1.55,-halfY-marginS),fTS=std::min(1.55,halfY+marginS);
                    const double cl=std::max(fLS,region[0]),cr=std::min(fRS,region[1]);
                    const double cb=std::max(fBS,region[2]),ct=std::min(fTS,region[3]);
                    if(!(cr>cl)||!(ct>cb)) {
                        if(ground->hasRaw)answer.raw[0]=ground->raw;
                        answer.raw0DotUnif=ground->dotUnif;answer.raw0DotTran=ground->dotTran;answer.hasRaw0Dots=ground->hasDots;
                        usedGroundRaw=true;handledFast=true;
                    } else {
                        const auto stLevels=levelBounds(.5*(cl+cr),.5*(cb+ct),cr-cl,ct-cb);
                        if(stLevels[0]>=q[6]) {
                            if(ground->hasRaw)answer.raw[0]=ground->raw;
                            answer.raw0DotUnif=ground->dotUnif;answer.raw0DotTran=ground->dotTran;answer.hasRaw0Dots=ground->hasDots;
                            usedGroundRaw=true;handledFast=true;
                        } else if(stLevels[1]<q[6]&&region[0]>=fLS&&region[1]<=fRS&&region[2]>=fBS&&region[3]<=fTS) {
                            if(ground->hasRaw)answer.raw[0]=ground->raw;
                            answer.raw0DotUnif=ground->dotUnif;answer.raw0DotTran=ground->dotTran;answer.hasRaw0Dots=ground->hasDots;
                            answer.sourceRelativeGround=true;usedGroundRaw=true;handledFast=true;
                        } else if(stLevels[1]<q[6]) {
                            const double cw=cr-cl,ch=ct-cb;
                            const double clipScale=(cw*ch)/pixelArea;
                            const auto occRaw=optics.staticSourceRaw({{.5*(cl+cr),.5*(cb+ct),cw,ch}});
                            if(ground->hasRaw) {
                                answer.raw[0]=ground->raw;
                                for(unsigned j=0;j<count;++j)answer.raw[0][j]-=clipScale*occRaw[j];
                            }
                            if(ground->hasDots) {
                                answer.raw0DotUnif=ground->dotUnif-clipScale*inner(occRaw,uniform);
                                answer.raw0DotTran=ground->dotTran-(tt>0?clipScale*inner(occRaw,transient):0.0);
                                answer.hasRaw0Dots=true;
                                std::vector<double> occProj=occRaw;project(occProj,optics.nuisance);
                                answer.projected[0]=ground->wave;
                                for(unsigned j=0;j<count;++j)answer.projected[0][j]-=clipScale*occProj[j];
                                projAlreadyBuilt=true;
                            } else if(ensureGroundRaw(ground)) {
                                answer.raw[0]=ground->raw;
                                for(unsigned j=0;j<count;++j)answer.raw[0][j]-=clipScale*occRaw[j];
                            }
                            handledFast=true;
                        } else if(regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()) {
                            const double aS=dot(forward,up),bS=dot(right,up),cS=dot(vertical,up);
                            const double maxTx=std::max(std::abs(std::tan(cl)),std::abs(std::tan(cr)));
                            const double maxTy=std::max(std::abs(std::tan(cb)),std::abs(std::tan(ct)));
                            const double maxN=std::nextafter(std::abs(aS)+std::nextafter(std::abs(bS)*maxTx,infinity),infinity);
                            if(std::nextafter(cS,-infinity)>std::nextafter(maxN*maxTy,infinity)) {
                                if(const auto bank=getOrCreatePhaseBankV5(q[6]);bank&&bank->evaluateFastIntoV5(region,serialWorkspaceV5)) {
                                    std::vector<double> occRaw(count,0.0);
                                    double* dst=occRaw.data();
                                    const double* fPtr=serialWorkspaceV5.field.data();
                                    const double* wBase=optics.weights.data();
                                    const double* solBase=optics.solidAngles.data();
                                    bool anyNz=false;
                                    for(unsigned r=0;r<serialWorkspaceV5.activeRowCount;++r) {
                                        const unsigned row=serialWorkspaceV5.activeRows[r];
                                        const std::size_t rowBase=static_cast<std::size_t>(row)*p.width;
                                        for(unsigned col=serialWorkspaceV5.colBegin;col<serialWorkspaceV5.colEnd;++col) {
                                            const double f=fPtr[rowBase+col];
                                            if(f==0.0)continue;
                                            anyNz=true;
                                            const std::size_t idx=rowBase+col;
                                            waveScaledAddExactV5(dst,wBase+idx*count,f*solBase[idx]/pixelArea,count);
                                        }
                                    }
                                    if(anyNz)occRaw=filter(std::move(occRaw),alpha);
                                    if(ground->hasRaw) {
                                        answer.raw[0]=ground->raw;
                                        if(anyNz)for(unsigned j=0;j<count;++j)answer.raw[0][j]-=occRaw[j];
                                    }
                                    if(ground->hasDots) {
                                        answer.raw0DotUnif=ground->dotUnif-(anyNz?inner(occRaw,uniform):0.0);
                                        answer.raw0DotTran=ground->dotTran-((anyNz&&tt>0)?inner(occRaw,transient):0.0);
                                        answer.hasRaw0Dots=true;
                                        answer.projected[0]=ground->wave;
                                        if(anyNz) {
                                            project(occRaw,optics.nuisance);
                                            for(unsigned j=0;j<count;++j)answer.projected[0][j]-=occRaw[j];
                                        }
                                        projAlreadyBuilt=true;
                                    } else if(ensureGroundRaw(ground)) {
                                        answer.raw[0]=ground->raw;
                                        if(anyNz)for(unsigned j=0;j<count;++j)answer.raw[0][j]-=occRaw[j];
                                    }
                                    handledFast=true;
                                }
                            }
                        }
                    }
                }
                if(!handledFast) {
                    const auto occulted=exactCalibration
                        ?ThermalReticleReceiverV1::unitGroundFieldMemoV2(p,forward,up,q[6],region,[&](){return originalGround(q[6]);})
                        :ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,q[6],region,[&](){return originalGround(q[6]);});
                    if(!occulted)return std::nullopt;
                    const auto* full=groundField(q[6]);if(!full)return std::nullopt;
                    auto field=*full;for(std::size_t i=0;i<pixels;++i)field[i]-=(*occulted)[i];answer.raw[0]=wave(field);
                }
            } else {
                if(ground->hasRaw)answer.raw[0]=ground->raw;
                answer.raw0DotUnif=ground->dotUnif;answer.raw0DotTran=ground->dotTran;answer.hasRaw0Dots=ground->hasDots;
                usedGroundRaw=true;
            }
        } else if(q[4]==0||q[5]==0||source->minimumLevel>=q[6]) {
            if(ground->hasRaw)answer.raw[0]=ground->raw;
            answer.raw0DotUnif=ground->dotUnif;answer.raw0DotTran=ground->dotTran;answer.hasRaw0Dots=ground->hasDots;
            usedGroundRaw=true;
        } else if(source->maximumLevel<q[6]) {
            // Exact change of linear coordinates: a wholly ground-backed
            // radiator has contrast relative to ground. No subtraction of
            // separately rounded phase vectors or missing occulted geometry.
            if(ground->hasRaw)answer.raw[0]=ground->raw;
            answer.raw0DotUnif=ground->dotUnif;answer.raw0DotTran=ground->dotTran;answer.hasRaw0Dots=ground->hasDots;
            answer.sourceRelativeGround=true;usedGroundRaw=true;
        } else {
            bool doneZeroBank=false;
            if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
               colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u&&ground->hasDots) {
                const double marginB=9.0*p.psfSigmaRad;
                const double fLB=std::max(-1.55,-halfX-marginB),fRB=std::min(1.55,halfX+marginB);
                const double fBB=std::max(-1.55,-halfY-marginB),fTB=std::min(1.55,halfY+marginB);
                const auto nativeForward=unit(forward),nativeUp=unit(up);
                auto nativeRight=unit(cross(nativeForward,nativeUp));
                if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
                const auto nativeVertical=unit(cross(nativeRight,nativeForward));
                const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
                const double halfW=0.5*q[4],halfH=0.5*q[5];
                const double areaScale=(q[4]*q[5])/pixelArea;
                const std::size_t samplesB=static_cast<std::size_t>(count)*p.exposureSamples;
                const bool haveSubSrc=(source->subexposureSource.size()==samplesB);
                const double* subSrcPtr=haveSubSrc?source->subexposureSource.data():nullptr;
                const auto eligibleB=[&](double rL,double rR,double rB,double rT) noexcept {
                    const double lE=std::max(fLB,rL),rE=std::min(fRB,rR);
                    const double bE=std::max(fBB,rB),tE=std::min(fTB,rT);
                    if(!(rE>lE)||!(tE>bE))return true;
                    const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
                    const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
                    const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                    return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
                };
                // Use cached phase bank ONLY if already present in phaseBankCacheV5; otherwise zero-bank direct GL.
                const CachedPhaseBank* cachedBkEntry=nullptr;
                for(const auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,q[6])){cachedBkEntry=&item;break;}
                const conic_moments_v4::Bank* cachedBk=cachedBkEntry?cachedBkEntry->bank.get():nullptr;
                std::vector<double> occPhase(count,0.0);
                std::atomic<unsigned> nextJ{0u};
                std::atomic<bool> failedB{false};
                const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
                const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?std::min(maxW,count):1u;
                const auto runOcc=[&](unsigned) noexcept {
                    while(!failedB.load(std::memory_order_relaxed)) {
                        const unsigned jStart=nextJ.fetch_add(8u,std::memory_order_relaxed);
                        if(jStart>=count)break;
                        const unsigned jEnd=std::min(count,jStart+8u);
                        for(unsigned j=jStart;j<jEnd;++j) {
                            double occSum=0.0;
                            for(unsigned k=0u;k<p.exposureSamples;++k) {
                                const std::size_t ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                                const double lv0=source->levelMin[ti],lv1=source->levelMax[ti];
                                if(lv0>=q[6])continue;
                                const double xi=source->x[ti],yi=source->y[ti];
                                const double x0=xi-halfW,x1=xi+halfW,y0=yi-halfH,y1=yi+halfH;
                                if(subSrcPtr&&lv1<q[6]) {
                                    if(x0>=fLB&&x1<=fRB&&y0>=fBB&&y1<=fTB) {
                                        occSum+=areaScale*subSrcPtr[ti];
                                        continue;
                                    }
                                    const std::array<double,4> regClip{{x0,x1,y0,y1}};
                                    double clipDot=0.0;
                                    if(contractPureGroundClippedV5(ti,regClip,fLB,fRB,fBB,fTB,clipDot)) {
                                        occSum+=clipDot;
                                        continue;
                                    }
                                }
                                if(!eligibleB(x0,x1,y0,y1)){failedB.store(true,std::memory_order_relaxed);break;}
                                const auto colW=colReticleV5Ptr->view(ti);
                                if(cachedBk) {
                                    const std::array<double,4> reg{{x0,x1,y0,y1}};
                                    double occDot=0.0,maxErr=0.0;
                                    if(cachedBk->evaluateFastContractV5(reg,colW,occDot,maxErr)) {
                                        occSum+=occDot;
                                        continue;
                                    }
                                }
                                occSum+=evaluateDirectOccDotV5(colW,aa,bb,cc,fLB,fRB,fBB,fTB,x0,x1,y0,y1,q[6]);
                            }
                            occPhase[j]=occSum;
                        }
                    }
                };
                runPoolOrSerial(workers,runOcc);
                if(!failedB.load(std::memory_order_relaxed)) {
                    double prev=0.0;
                    for(unsigned j=0u;j<count;++j){prev+=alpha*(occPhase[j]-prev);occPhase[j]=prev;}
                    answer.raw0DotUnif=ground->dotUnif-inner(occPhase,uniform);
                    answer.raw0DotTran=ground->dotTran-(tt>0?inner(occPhase,transient):0.0);
                    answer.hasRaw0Dots=true;
                    if(ground->hasRaw) {
                        answer.raw[0]=ground->raw;
                        for(unsigned j=0u;j<count;++j)answer.raw[0][j]-=occPhase[j];
                    }
                    project(occPhase,optics.nuisance);
                    answer.projected[0]=ground->wave;
                    for(unsigned j=0u;j<count;++j)answer.projected[0][j]-=occPhase[j];
                    projAlreadyBuilt=true;
                    doneZeroBank=true;
                }
            }
            if(!doneZeroBank) {
                const auto* full=groundField(q[6]);if(!full)return std::nullopt;
                answer.raw[0].assign(count,0);
                const auto parallel=parallelRegionalPhasesV5(q,branch,*source,*full);if(!parallel)return std::nullopt;
                if(*parallel)answer.raw[0]=regionalPhases;
                else for(unsigned j=0;j<count;++j) {
                        const auto value=regionalPhase(q,branch,j,*source,*full);if(!value)return std::nullopt;
                        answer.raw[0][j]=*value;
                    }
                answer.raw[0]=filter(std::move(answer.raw[0]),alpha);
            }
        }
        if(projAlreadyBuilt) {
        } else if(usedGroundRaw)answer.projected[0]=ground->wave;
        else {answer.projected[0]=answer.raw[0];project(answer.projected[0],optics.nuisance);}
        answer.projected[1]=source->projectedSource;
        lastShape=q;lastBranch=branch;lastBasis=answer;return answer;
    }
    double effectiveSource(const Shape& q,bool sourceRelativeGround,const Fit& fit) const {
        return fit.source-(sourceRelativeGround?q[4]*q[5]/pixelArea*fit.background:0.);
    }
    double effectiveSource(const Shape& q,const Basis& values,const Fit& fit) const {
        return effectiveSource(q,values.sourceRelativeGround,fit);
    }
    std::optional<Fit> solve(const Shape& q,unsigned branch,std::vector<double>* reduced=nullptr) {
        BasisView view;if(!basisView(q,branch,view))return std::nullopt;
        const auto& u=*view.proj0;const auto& v=*view.proj1;
        const double uu2=inner(u,u),uv=inner(u,v),vv=inner(v,v),determinant=uu2*vv-uv*uv;
        if(!(uu2>0)||!(vv>0)||!(determinant>128*epsilon*uu2*vv))return std::nullopt;
        const double yu=inner(data,u),yv=inner(data,v),b=(yu*vv-yv*uv)/determinant,d=(yv*uu2-yu*uv)/determinant;
        Fit fit;fit.cost=0;fit.background=b;fit.source=d+(view.sourceRelativeGround?q[4]*q[5]/pixelArea*b:0.);
        if(reduced)reduced->resize(count);
        for(unsigned j=0;j<count;++j) {
            const double r=data[j]-b*u[j]-d*v[j];fit.cost+=r*r;
            if(reduced)(*reduced)[j]=r/std::sqrt(variance);
        }
        if(!std::isfinite(fit.cost)||!std::isfinite(b)||!std::isfinite(d))return std::nullopt;
        return fit;
    }
    bool physicalFromRaw(const Shape& q,const Fit& fit,bool sourceRelativeGround,
        const std::vector<double>& raw0,const std::vector<double>& raw1,std::array<double,3>* output=nullptr) const {
        const double d=effectiveSource(q,sourceRelativeGround,fit);
        if(!(uu>0)||!(tt>=0)||(tt>0&&!(det>128*epsilon*uu*tt)))return false;
        const double* measPtr=measured.measuredElectrons.data();
        const double* r0Ptr=raw0.data();
        const double* r1Ptr=raw1.data();
        const double* darkPtr=dark.data();
        const double* unifPtr=uniform.data();
        const double* tranPtr=transient.data();
        double dotUnif=0.0,dotTran=0.0;
        for(unsigned j=0;j<count;++j) {
            const double rem=measPtr[j]-(fit.background*r0Ptr[j]+d*r1Ptr[j]+darkPtr[j]);
            dotUnif+=rem*unifPtr[j];
            if(tt>0)dotTran+=rem*tranPtr[j];
        }
        const double sky=tt>0?(dotUnif*tt-dotTran*ut)/det:dotUnif/uu;
        const double area=q[4]*q[5]/pixelArea;
        const std::array<double,3> budget{{sky,sky+fit.background,area>0?sky+fit.source/area:fit.source}};
        if(output)*output=budget;
        return std::all_of(budget.begin(),budget.end(),[](double x){return std::isfinite(x)&&x>=0;});
    }
    bool physicalFromDots(const Shape& q,const Fit& fit,bool sourceRelativeGround,
        double r0DotUnif,double r0DotTran,const std::vector<double>& raw1,std::array<double,3>* output=nullptr) const {
        const double d=effectiveSource(q,sourceRelativeGround,fit);
        if(!(uu>0)||!(tt>=0)||(tt>0&&!(det>128*epsilon*uu*tt)))return false;
        const double r1U=inner(raw1,uniform);
        const double r1T=tt>0?inner(raw1,transient):0.0;
        const double dotUnif=remDotUnif-fit.background*r0DotUnif-d*r1U;
        const double dotTran=tt>0?(remDotTran-fit.background*r0DotTran-d*r1T):0.0;
        const double sky=tt>0?(dotUnif*tt-dotTran*ut)/det:dotUnif/uu;
        const double area=q[4]*q[5]/pixelArea;
        const std::array<double,3> budget{{sky,sky+fit.background,area>0?sky+fit.source/area:fit.source}};
        if(output)*output=budget;
        return std::all_of(budget.begin(),budget.end(),[](double x){return std::isfinite(x)&&x>=0;});
    }
    bool physical(const Shape& q,unsigned branch,const Fit& fit,std::array<double,3>* output=nullptr) {
        BasisView view;if(!basisView(q,branch,view))return false;
        if(view.hasRaw0Dots) {
            const double d=effectiveSource(q,view.sourceRelativeGround,fit);
            if(!(uu>0)||!(tt>=0)||(tt>0&&!(det>128*epsilon*uu*tt)))return false;
            const double r1U=inner(*view.raw1,uniform);
            const double r1T=tt>0?inner(*view.raw1,transient):0.0;
            const double dotUnif=remDotUnif-fit.background*view.raw0DotUnif-d*r1U;
            const double dotTran=tt>0?(remDotTran-fit.background*view.raw0DotTran-d*r1T):0.0;
            const double sky=tt>0?(dotUnif*tt-dotTran*ut)/det:dotUnif/uu;
            const double area=q[4]*q[5]/pixelArea;
            const std::array<double,3> budget{{sky,sky+fit.background,area>0?sky+fit.source/area:fit.source}};
            if(output)*output=budget;
            return std::all_of(budget.begin(),budget.end(),[](double x){return std::isfinite(x)&&x>=0;});
        }
        if(!view.raw0)return false;
        return physicalFromRaw(q,fit,view.sourceRelativeGround,*view.raw0,*view.raw1,output);
    }
    struct Selected {Shape shape{};unsigned branch=0;Fit fit;};
    std::vector<Selected> localModes;
    std::array<Selected,2> branchBest{};
    bool searchUnresolved=false;
    bool alternateBranchPossible() const {
        const double a=first-measured.timeS,b=last-measured.timeS;
        if(!(a*b>0))return false;
        const double maximumRate=.5/p.integrationTimeS,peakRate=1/std::sqrt(std::abs(a*b));
        const double rounding=256*epsilon*std::max(maximumRate,peakRate);
        if(maximumRate+rounding<peakRate)return false;
        const double farther=std::max(std::abs(a),std::abs(b)),nearer=std::min(std::abs(a),std::abs(b));
        const double minimumAngle=std::atan2(maximumRate*(farther-nearer),1+maximumRate*maximumRate*farther*nearer);
        const double diameter=2*std::atan(std::hypot(std::tan(halfX),std::tan(halfY)));
        return minimumAngle<=diameter+256*epsilon*std::max(1.,diameter);
    }
    std::vector<Shape> fastProposals(double cutoff,double width,double height) const {
        std::vector<Shape> result;
        if(!alternateBranchPossible())return result;
        const double a=std::abs(first-measured.timeS),b=std::abs(last-measured.timeS),rate=.5/p.integrationTimeS;
        const double minimum=std::atan2(rate*std::abs(a-b),1+rate*rate*a*b);
        const double peak=std::atan2(std::abs(a-b),2*std::sqrt(a*b));
        const double diagonal=std::hypot(std::tan(halfX),std::tan(halfY));
        const double maximum=std::min(peak,2*std::atan(diagonal));
        if(!(maximum>minimum))return result;
        const double scale=std::tan(.25*(minimum+maximum))/diagonal;
        const double x=std::atan(scale*std::tan(halfX)),y=std::atan(scale*std::tan(halfY));
        for(const double sx:{-1.,1.})for(const double sy:{-1.,1.})
            result.push_back(quantize({{-sx*x,-sy*y,sx*x,sy*y,width,height,cutoff}}));
        return result;
    }
    Shape quantize(Shape q) const {
        const double subdivisions=std::ldexp(1.,18);
        for(unsigned i=0;i<6;++i) {
            const double maximum=(i==0||i==2||i==4?p.width:p.height)*subdivisions;
            const bool endpoint=i<4;const double lower=endpoint?-.5*maximum:0,upper=endpoint?.5*maximum:maximum;
            const double index=std::clamp(std::round(q[i]/angularLattice),lower,upper);
            if(index==lower)q[i]=endpoint?-(i%2?halfY:halfX):0;
            else if(index==upper)q[i]=endpoint?(i%2?halfY:halfX):(i==4?2*halfX:2*halfY);
            else q[i]=index*angularLattice;
        }
        const double maximum=p.height*subdivisions;
        const double index=std::clamp(std::round((q[6]-low)/cutLattice),0.,maximum);
        q[6]=index==0?low:index==maximum?high:low+index*cutLattice;return q;
    }
    static Shape squared(Shape q){q[4]*=q[4];q[5]*=q[5];return q;}
    static Shape geometry(Shape q){q[4]=std::sqrt(std::max(0.,q[4]));q[5]=std::sqrt(std::max(0.,q[5]));return q;}
    void record(Selected& selected,const Shape& q,unsigned branch,const Fit& fit) {
        if(!(fit.cost<selected.fit.cost))return;
        const auto canonical=quantize(q);
        const auto exact=exactCoordinates(canonical,q)?std::optional<Fit>(fit):solve(canonical,branch);
        if(exact&&exact->cost<selected.fit.cost&&physical(canonical,branch,*exact))selected={canonical,branch,*exact};
    }
    std::shared_ptr<conic_moments_v4::Bank> getOrCreatePhaseBankV5(double cutoff) {
        for(std::size_t idx=0;idx<phaseBankCacheV5.size();++idx) {
            if(exactScalar(phaseBankCacheV5[idx].cutoff,cutoff)) {
                if(idx>0) {
                    const auto offset=static_cast<std::ptrdiff_t>(idx);
                    std::rotate(phaseBankCacheV5.begin(),phaseBankCacheV5.begin()+offset,phaseBankCacheV5.begin()+offset+1);
                }
                return phaseBankCacheV5.front().bank;
            }
        }
        conic_moments_v4::Request request;request.width=p.width;request.height=p.height;
        request.pixelPitchRad=p.pixelPitchRad;request.psfSigmaRad=p.psfSigmaRad;request.cutoff=cutoff;
        request.pointing={{forward.x,forward.y,forward.z}};request.up={{up.x,up.y,up.z}};
        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
        auto newBank=std::shared_ptr<conic_moments_v4::Bank>(conic_moments_v4::Bank::prepareCachedSharedV5(request));
        if(phaseBankCacheV5.size()>=activeMaxPhaseBanksV5())phaseBankCacheV5.pop_back();
        phaseBankCacheV5.insert(phaseBankCacheV5.begin(),CachedPhaseBank{cutoff,newBank,0ull,0ull});
        if(profile.enabled) {
            ++profile.conicBanks;
            profile.conicSetupUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
        }
        return newBank;
    }

    struct JacSlotStats {
        std::size_t regions=0,requests=0,fields=0,fallbacks=0,accelerated=0,native=0;
        double maximumError=0,renderUs=0,prepareUs=0;
    };

    bool prepareJacobianTrajectoryV5(const Shape& q,unsigned branch,const Trajectory* baseTraj,
        Trajectory& localTraj,bool& outNeedFallback,double* prepareUsOut=nullptr) const {
        const auto tPrep0=(prepareUsOut&&profile.enabled)?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
        const double sigma=p.psfSigmaRad;
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        const bool sameRay=baseTraj&&
            exactScalar(q[0],baseTraj->shape[0])&&exactScalar(q[1],baseTraj->shape[1])&&
            exactScalar(q[2],baseTraj->shape[2])&&exactScalar(q[3],baseTraj->shape[3]);
        if(sameRay) {
            if(baseTraj->path.stationary){outNeedFallback=true;return false;}
            localTraj.path=baseTraj->path;
        } else {
            const auto ray=path(q,branch);if(!ray)return false;
            if(ray->stationary){outNeedFallback=true;return false;}
            localTraj.path=*ray;
        }
        localTraj.shape={{q[0],q[1],q[2],q[3],q[4],q[5]}};
        localTraj.minimumLevel=infinity;localTraj.maximumLevel=-infinity;
        localTraj.x.resize(samples);localTraj.y.resize(samples);
        localTraj.levelMin.resize(samples);localTraj.levelMax.resize(samples);
        localTraj.subexposureSource.assign(samples,0.0);
        localTraj.rawSource.assign(count,0.0);
        const bool useFastSum=sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics();
        const auto& quinticPrimTbl=gaussianPrimQuinticV5();
        const auto fillAxisProb=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,double rMin,double rMax) {
            if(i0>i1)return;
            const double invSigmaPrep=1.0/sigma;
            if(extent==0.0) {
                bool hasPrev=false;double prevHi=0.0,prevCdf=0.0;
                for(int idx=i0;idx<=i1;++idx) {
                    const unsigned u=static_cast<unsigned>(idx);
                    const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                    if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                    const double cLo=(hasPrev&&lo==prevHi)?prevCdf:quinticPrimTbl.evalCdf((lo-centre)*invSigmaPrep);
                    const double cHi=quinticPrimTbl.evalCdf((hi-centre)*invSigmaPrep);
                    hasPrev=true;prevHi=hi;prevCdf=cHi;
                    prob[u]=cHi>cLo?(cHi-cLo):0.0;
                }
            } else {
                const double a=centre-.5*extent,b=centre+.5*extent;
                const auto integratedCdf=[&](double edge) noexcept -> double {
                    const double za=(edge-a)/sigma,zb=(edge-b)/sigma;
                    return sigma*quinticPrimTbl.evalDiff(za,zb);
                };
                bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
                for(int idx=i0;idx<=i1;++idx) {
                    const unsigned u=static_cast<unsigned>(idx);
                    const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                    if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                    const double intLo=(hasPrev&&lo==prevHi)?prevInt:integratedCdf(lo);
                    const double intHi=integratedCdf(hi);
                    hasPrev=true;prevHi=hi;prevInt=intHi;
                    prob[u]=std::clamp(intHi-intLo,0.,std::min(b-a,hi-lo))/extent;
                }
            }
        };
        std::array<double,128> xProbArr{},yProbArr{};
        std::vector<double> xProbVec,yProbVec;
        double* xProb=xProbArr.data();double* yProb=yProbArr.data();
        if(p.width>128u||p.height>128u){xProbVec.assign(p.width,0.0);yProbVec.assign(p.height,0.0);xProb=xProbVec.data();yProb=yProbVec.data();}
        for(unsigned j=0;j<count;++j) {
            double rawAcc=0.0;
            for(unsigned k=0;k<p.exposureSamples;++k) {
                const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                double x=0.0,y=0.0;
                if(sameRay) {
                    x=baseTraj->x[ti];y=baseTraj->y[ti];
                } else {
                    const double time=measured.exposureStartTimeS+(j+.5)/(c.frequencyHz*count)+
                        p.integrationTimeS*((k+.5)/p.exposureSamples-.5)+.5*p.integrationTimeS/p.exposureSamples;
                    const auto direction=photonAtState(localTraj.path,time-measured.timeS);if(!(direction.x>0))return false;
                    x=std::atan2(direction.y,direction.x);y=std::atan2(direction.z,direction.x);
                }
                localTraj.x[ti]=x;localTraj.y[ti]=y;
                const auto levels=levelBounds(x,y,q[4],q[5]);
                localTraj.levelMin[ti]=levels[0];localTraj.levelMax[ti]=levels[1];
                localTraj.minimumLevel=std::min(localTraj.minimumLevel,levels[0]);
                localTraj.maximumLevel=std::max(localTraj.maximumLevel,levels[1]);
                const double xMin=x-.5*q[4]-9*sigma,xMax=x+.5*q[4]+9*sigma;
                int col0=std::max(0,static_cast<int>(std::floor(xMin/p.pixelPitchRad+.5*p.width))-1);
                int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax/p.pixelPitchRad+.5*p.width)));
                const double yMin=y-.5*q[5]-9*sigma,yMax=y+.5*q[5]+9*sigma;
                int row0=std::max(0,static_cast<int>(std::floor(yMin/p.pixelPitchRad+.5*p.height))-1);
                int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax/p.pixelPitchRad+.5*p.height)));
                if(sourceWaveOpticsV5&&!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1)) {
                    localTraj.subexposureSource[ti]=0.0;
                    continue;
                }
                fillAxisProb(xProb,col0,col1,p.width,x,q[4],xMin,xMax);
                fillAxisProb(yProb,row0,row1,p.height,y,q[5],yMin,yMax);
                double subVal=0.0;
                const bool sparseV5=col0<=col1&&row0<=row1&&sourceWaveOpticsV5&&(useFastSum
                    ?sourceWaveOpticsV5->addSampleRangeFastV5(
                        rawAcc,xProb,yProb,
                        static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                        static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                        ti,&subVal)
                    :sourceWaveOpticsV5->addSampleRange(
                        rawAcc,xProb,yProb,
                        static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                        static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                        ti,&subVal,useFastSum));
                if(!sparseV5) {
                    for(int rowI=row0;rowI<=row1;++rowI) {
                        const unsigned row=static_cast<unsigned>(rowI);
                        const double yv=yProb[row];
                        if(yv==0.0)continue;
                        for(int colI=col0;colI<=col1;++colI) {
                            const unsigned col=static_cast<unsigned>(colI);
                            const double xv=xProb[col];
                            if(xv==0.0)continue;
                            const auto index=static_cast<std::size_t>(row)*p.width+col;
                            const double tw=optics.timeWeights[ti*pixels+index];
                            if(tw==0.0)continue;
                            const double value=yv*xv*optics.solidAngles[index]/pixelArea;
                            const double term=value*tw/p.exposureSamples;
                            rawAcc+=term;subVal+=term;
                        }
                    }
                }
                localTraj.subexposureSource[ti]=subVal;
                for(int colI=col0;colI<=col1;++colI)xProb[static_cast<unsigned>(colI)]=0.0;
                for(int rowI=row0;rowI<=row1;++rowI)yProb[static_cast<unsigned>(rowI)]=0.0;
            }
            localTraj.rawSource[j]=rawAcc;
        }
        {
            double previous=0.0;
            for(auto& val:localTraj.rawSource){previous+=alpha*(val-previous);val=previous;}
        }
        if(prepareUsOut&&profile.enabled)*prepareUsOut+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tPrep0).count();
        return true;
    }

    bool evaluateJacobianSlotV5(const Shape& q,unsigned branch,const Trajectory* baseTraj,bool reuseFullTraj,
        const Ground& ground,const std::vector<double>* fullPtrVec,const std::vector<double>* groundSubVec,
        const conic_moments_v4::Bank* bankPtr,conic_moments_v4::FieldWorkspace& workspace,
        JacWorkerScratch& scratch,std::vector<double>& outReduced,bool& outRefused,bool& outNeedFallback,JacSlotStats& stats) const {
        const double sigma=p.psfSigmaRad;
        const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
        const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
        const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        const Trajectory* traj=reuseFullTraj?baseTraj:nullptr;
        if(!traj) {
            const auto tPrep0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
            auto& localTraj=scratch.traj;
            const bool sameRay=baseTraj&&
                exactScalar(q[0],baseTraj->shape[0])&&exactScalar(q[1],baseTraj->shape[1])&&
                exactScalar(q[2],baseTraj->shape[2])&&exactScalar(q[3],baseTraj->shape[3]);
            if(sameRay) {
                if(baseTraj->path.stationary){outNeedFallback=true;return false;}
                localTraj.path=baseTraj->path;
            } else {
                const auto ray=path(q,branch);if(!ray)return false;
                if(ray->stationary){outNeedFallback=true;return false;}
                localTraj.path=*ray;
            }
            localTraj.minimumLevel=infinity;localTraj.maximumLevel=-infinity;
            localTraj.x.resize(samples);localTraj.y.resize(samples);
            localTraj.levelMin.resize(samples);localTraj.levelMax.resize(samples);
            localTraj.subexposureSource.assign(samples,0.0);
            localTraj.rawSource.assign(count,0.0);
            const bool useFastSum=sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics();
            const auto& quinticPrimTbl=gaussianPrimQuinticV5();
            const auto fillAxisProb=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,double rMin,double rMax) {
                if(i0>i1)return;
                if(extent==0.0) {
                    const double invSqrt2Sigma=1.0/(std::sqrt(2.)*sigma);
                    bool hasPrev=false;double prevHi=0.0,prevErfc=0.0;
                    for(int idx=i0;idx<=i1;++idx) {
                        const unsigned u=static_cast<unsigned>(idx);
                        const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                        if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                        const double eLo=(hasPrev&&lo==prevHi)?prevErfc:std::erfc((centre-lo)*invSqrt2Sigma);
                        const double eHi=std::erfc((centre-hi)*invSqrt2Sigma);
                        hasPrev=true;prevHi=hi;prevErfc=eHi;
                        prob[u]=.5*(eHi-eLo);
                    }
                } else {
                    const double a=centre-.5*extent,b=centre+.5*extent;
                    const auto integratedCdf=[&](double edge) noexcept -> double {
                        const double za=(edge-a)/sigma,zb=(edge-b)/sigma;
                        return sigma*quinticPrimTbl.evalDiff(za,zb);
                    };
                    bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
                    for(int idx=i0;idx<=i1;++idx) {
                        const unsigned u=static_cast<unsigned>(idx);
                        const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                        if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                        const double intLo=(hasPrev&&lo==prevHi)?prevInt:integratedCdf(lo);
                        const double intHi=integratedCdf(hi);
                        hasPrev=true;prevHi=hi;prevInt=intHi;
                        prob[u]=std::clamp(intHi-intLo,0.,std::min(b-a,hi-lo))/extent;
                    }
                }
            };
            std::array<double,128> xProbArr{},yProbArr{};
            std::vector<double> xProbVec,yProbVec;
            double* xProb=xProbArr.data();double* yProb=yProbArr.data();
            if(p.width>128u||p.height>128u){xProbVec.assign(p.width,0.0);yProbVec.assign(p.height,0.0);xProb=xProbVec.data();yProb=yProbVec.data();}
            for(unsigned j=0;j<count;++j) {
                double rawAcc=0.0;
                for(unsigned k=0;k<p.exposureSamples;++k) {
                    const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                    double x=0.0,y=0.0;
                    if(sameRay) {
                        x=baseTraj->x[ti];y=baseTraj->y[ti];
                    } else {
                        const double time=measured.exposureStartTimeS+(j+.5)/(c.frequencyHz*count)+
                            p.integrationTimeS*((k+.5)/p.exposureSamples-.5)+.5*p.integrationTimeS/p.exposureSamples;
                        const auto direction=photonAtState(localTraj.path,time-measured.timeS);if(!(direction.x>0))return false;
                        x=std::atan2(direction.y,direction.x);y=std::atan2(direction.z,direction.x);
                    }
                    localTraj.x[ti]=x;localTraj.y[ti]=y;
                    const auto levels=levelBounds(x,y,q[4],q[5]);
                    localTraj.levelMin[ti]=levels[0];localTraj.levelMax[ti]=levels[1];
                    localTraj.minimumLevel=std::min(localTraj.minimumLevel,levels[0]);
                    localTraj.maximumLevel=std::max(localTraj.maximumLevel,levels[1]);
                    const double xMin=x-.5*q[4]-9*sigma,xMax=x+.5*q[4]+9*sigma;
                    int col0=std::max(0,static_cast<int>(std::floor(xMin/p.pixelPitchRad+.5*p.width))-1);
                    int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax/p.pixelPitchRad+.5*p.width)));
                    const double yMin=y-.5*q[5]-9*sigma,yMax=y+.5*q[5]+9*sigma;
                    int row0=std::max(0,static_cast<int>(std::floor(yMin/p.pixelPitchRad+.5*p.height))-1);
                    int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax/p.pixelPitchRad+.5*p.height)));
                    if(sourceWaveOpticsV5&&!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1)) {
                        localTraj.subexposureSource[ti]=0.0;
                        continue;
                    }
                    fillAxisProb(xProb,col0,col1,p.width,x,q[4],xMin,xMax);
                    fillAxisProb(yProb,row0,row1,p.height,y,q[5],yMin,yMax);
                    double subVal=0.0;
                    const bool sparseV5=col0<=col1&&row0<=row1&&sourceWaveOpticsV5&&(useFastSum
                        ?sourceWaveOpticsV5->addSampleRangeFastV5(
                            rawAcc,xProb,yProb,
                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                            ti,&subVal)
                        :sourceWaveOpticsV5->addSampleRange(
                            rawAcc,xProb,yProb,
                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                            ti,&subVal,useFastSum));
                    if(!sparseV5) {
                        for(int rowI=row0;rowI<=row1;++rowI) {
                            const unsigned row=static_cast<unsigned>(rowI);
                            const double yv=yProb[row];
                            if(yv==0.0)continue;
                            for(int colI=col0;colI<=col1;++colI) {
                                const unsigned col=static_cast<unsigned>(colI);
                                const double xv=xProb[col];
                                if(xv==0.0)continue;
                                const auto index=static_cast<std::size_t>(row)*p.width+col;
                                const double tw=optics.timeWeights[ti*pixels+index];
                                if(tw==0.0)continue;
                                const double value=yv*xv*optics.solidAngles[index]/pixelArea;
                                const double term=value*tw/p.exposureSamples;
                                rawAcc+=term;subVal+=term;
                            }
                        }
                    }
                    localTraj.subexposureSource[ti]=subVal;
                    for(int colI=col0;colI<=col1;++colI)xProb[static_cast<unsigned>(colI)]=0.0;
                    for(int rowI=row0;rowI<=row1;++rowI)yProb[static_cast<unsigned>(rowI)]=0.0;
                }
                localTraj.rawSource[j]=rawAcc;
            }
            {
                double previous=0.0;
                for(auto& val:localTraj.rawSource){previous+=alpha*(val-previous);val=previous;}
            }
            if(profile.enabled)stats.prepareUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tPrep0).count();
            traj=&localTraj;
        }
        auto& u=scratch.u;
        bool sourceRelativeGround=false;
        if(q[4]==0||q[5]==0||traj->minimumLevel>=q[6]) {
            u=ground.raw;
        } else if(traj->maximumLevel<q[6]) {
            u=ground.raw;
            sourceRelativeGround=true;
        } else {
            if(!bankPtr||!fullPtrVec||!groundSubVec){outNeedFallback=true;return false;}
            const auto& full=*fullPtrVec;
            const auto& groundSub=*groundSubVec;
            const auto nativeForward=unit(forward),nativeUp=unit(up);
            auto nativeRight=unit(cross(nativeForward,nativeUp));
            if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
            const auto nativeVertical=unit(cross(nativeRight,nativeForward));
            const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
            const auto eligible=[&](const std::array<double,4>& region) {
                const double left=std::max(fLeft,region[0]),rightEdge=std::min(fRight,region[1]);
                const double bottom=std::max(fBottom,region[2]),top=std::min(fTop,region[3]);
                if(!(rightEdge>left)||!(top>bottom))return true;
                const double maxTx=std::max(std::abs(std::tan(left)),std::abs(std::tan(rightEdge)));
                const double maxTy=std::max(std::abs(std::tan(bottom)),std::abs(std::tan(top)));
                const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
            };
            const double areaScale=(q[4]*q[5])/pixelArea;
            const double* groundSubPtr=groundSub.data();
            const double* subSourcePtr=traj->subexposureSource.size()==samples?traj->subexposureSource.data():nullptr;
            const double* fullPtr=full.data();
            u.assign(count,0.0);
            for(unsigned j=0;j<count;++j) {
                double value=0.0;
                for(unsigned k=0;k<p.exposureSamples;++k) {
                    const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                    if(traj->levelMin[ti]>=q[6]){value+=groundSubPtr[ti];continue;}
                    if(subSourcePtr&&traj->levelMax[ti]<q[6]) {
                        if(traj->x[ti]-.5*q[4]>=fLeft&&traj->x[ti]+.5*q[4]<=fRight&&
                           traj->y[ti]-.5*q[5]>=fBottom&&traj->y[ti]+.5*q[5]<=fTop) {
                            value+=groundSubPtr[ti]-areaScale*subSourcePtr[ti];
                            continue;
                        }
                        const std::array<double,4> regionClip{{traj->x[ti]-.5*q[4],traj->x[ti]+.5*q[4],traj->y[ti]-.5*q[5],traj->y[ti]+.5*q[5]}};
                        double occDot=0.0;
                        if(contractPureGroundClippedV5(ti,regionClip,fLeft,fRight,fBottom,fTop,occDot)) {
                            value+=groundSubPtr[ti]-occDot;
                            continue;
                        }
                    }
                    ++stats.regions;++stats.requests;
                    const double* occultedPtr=nullptr;
                    std::optional<std::vector<double>> fallbackOcculted;
                    const std::array<double,4> region{{traj->x[ti]-.5*q[4],traj->x[ti]+.5*q[4],traj->y[ti]-.5*q[5],traj->y[ti]+.5*q[5]}};
                    if(eligible(region)) {
                        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                        if(colReticleV5Ptr&&colReticleV5Ptr->ready) {
                            double occDot=0.0,maxErr=0.0;
                            if(bankPtr->evaluateFastContractV5(region,colReticleV5Ptr->view(ti),occDot,maxErr)) {
                                if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                ++stats.fields;stats.maximumError=std::max(stats.maximumError,maxErr);
                                value+=groundSubPtr[ti]-occDot;
                                continue;
                            }
                        }
                        const bool ok=bankPtr->evaluateFastIntoV5(region,workspace);
                        if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                        if(ok&&workspace.field.size()==pixels) {
                            ++stats.fields;stats.maximumError=std::max(stats.maximumError,workspace.maxError);
                            occultedPtr=workspace.field.data();
                        }
                    }
                    if(!occultedPtr) {
                        ++stats.fallbacks;
                        bool accelerated=false;
                        fallbackOcculted=exactCalibration
                            ?ThermalReticleReceiverV1::unitGroundFieldMemoV2(p,forward,up,q[6],region,[&](){return &full;},&accelerated)
                            :ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,q[6],region,[&](){return &full;},&accelerated);
                        if(accelerated)++stats.accelerated;else ++stats.native;
                        if(fallbackOcculted)occultedPtr=fallbackOcculted->data();
                    }
                    if(!occultedPtr){outRefused=true;return false;}
                    if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                        const std::size_t beginIdx=(*sparseOffsetV5Ptr)[ti],endIdx=(*sparseOffsetV5Ptr)[ti+1];
                        accumulateSparseDiffV5(value,fullPtr,occultedPtr,
                            sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                            beginIdx,endIdx,pixelArea,invExposureV5);
                    } else {
                        const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                        const double* solidPtr=optics.solidAngles.data();
                        for(std::size_t i=0;i<pixels;++i) {
                            const double field=fullPtr[i]-occultedPtr[i];
                            if(field==0.0)continue;
                            value+=field*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                        }
                    }
                }
                u[j]=value;
            }
            {
                double previous=0.0;
                for(auto& val:u){previous+=alpha*(val-previous);val=previous;}
            }
        }
        auto& v=scratch.v;
        v=traj->rawSource;
        project(u,optics.nuisance);project(v,optics.nuisance);
        const double uu2=inner(u,u),uv=inner(u,v),vv=inner(v,v),determinant=uu2*vv-uv*uv;
        if(!(uu2>0)||!(vv>0)||!(determinant>128*epsilon*uu2*vv))return false;
        const double yu=inner(data,u),yv=inner(data,v),b=(yu*vv-yv*uv)/determinant,d=(yv*uu2-yu*uv)/determinant;
        const double sourceAmp=d+(sourceRelativeGround?q[4]*q[5]/pixelArea*b:0.);
        double cost=0.0;
        const double stdDev=std::sqrt(variance);
        outReduced.resize(count);
        for(unsigned j=0;j<count;++j) {
            const double r=data[j]-b*u[j]-d*v[j];cost+=r*r;
            outReduced[j]=r/stdDev;
        }
        return std::isfinite(cost)&&std::isfinite(b)&&std::isfinite(sourceAmp);
    }

    // ================= Exact Analytic Jacobian Operators (V5) =================
    // Exact Fundamental Theorem of Calculus / Leibniz boundary derivatives of the
    // continuous PSF-convolved moving-box and curved conic-horizon integrals,
    // plus Golub-Pereyra variable projection for trust-region reduced residuals.
    static constexpr double kGl5X[5]={
        -0.90617984593866399280,-0.53846931010568309104,0.0,
         0.53846931010568309104, 0.90617984593866399280
    };
    static constexpr double kGl5W[5]={
         0.23692688505618908751, 0.47862867049936646804,0.56888888888888888889,
         0.47862867049936646804, 0.23692688505618908751
    };

    void fillPixelPhiV5(double loc,unsigned dim,double* out,unsigned& outLo,unsigned& outHi) const noexcept {
        const double sigma=p.psfSigmaRad,invSigma=1.0/sigma,pitch=p.pixelPitchRad,invPitch=1.0/pitch;
        const double halfD=0.5*static_cast<double>(dim);
        const double margin=9.5*sigma;
        const int i0=std::max(0,static_cast<int>(std::floor((loc-margin)*invPitch+halfD))-1);
        const int i1=std::min(static_cast<int>(dim)-1,static_cast<int>(std::ceil((loc+margin)*invPitch+halfD)));
        if(i0>i1){outLo=dim;outHi=0u;return;}
        const auto& tbl=gaussianPrimQuinticV5();
        const unsigned u0=static_cast<unsigned>(i0),u1=static_cast<unsigned>(i1)+1u;
        double prevCdf=tbl.evalCdf(((static_cast<double>(u0)-halfD)*pitch-loc)*invSigma);
        unsigned rLo=dim,rHi=0u;
        for(unsigned u=u0;u<u1;++u) {
            const double hiEdge=(static_cast<double>(u+1u)-halfD)*pitch;
            const double curCdf=tbl.evalCdf((hiEdge-loc)*invSigma);
            const double val=curCdf-prevCdf;
            prevCdf=curCdf;
            const double clamped=val>0.0?val:0.0;
            out[u]=clamped;
            if(clamped!=0.0){if(u<rLo)rLo=u;rHi=u+1u;}
        }
        outLo=rLo;outHi=rHi;
    }

    void fillPixelIntegralAddV5(double a,double b,unsigned dim,double* out,unsigned& outLo,unsigned& outHi,bool accumulate) const noexcept {
        if(!(b>a)){if(!accumulate){outLo=dim;outHi=0u;}return;}
        const double sigma=p.psfSigmaRad,invSigma=1.0/sigma,pitch=p.pixelPitchRad,invPitch=1.0/pitch;
        const double halfD=0.5*static_cast<double>(dim);
        const double margin=9.5*sigma;
        const int i0=std::max(0,static_cast<int>(std::floor((a-margin)*invPitch+halfD))-1);
        const int i1=std::min(static_cast<int>(dim)-1,static_cast<int>(std::ceil((b+margin)*invPitch+halfD)));
        if(i0>i1){if(!accumulate){outLo=dim;outHi=0u;}return;}
        const auto& tbl=gaussianPrimQuinticV5();
        const unsigned u0=static_cast<unsigned>(i0),u1=static_cast<unsigned>(i1)+1u;
        const double maxSpan=std::min(b-a,pitch);
        const bool hasFlat=(b-a>19.0*sigma);
        const double flatLo=a+9.5*sigma,flatHi=b-9.5*sigma;
        bool hasPrev=false;double prevInt=0.0;
        unsigned rLo=accumulate?outLo:dim,rHi=accumulate?outHi:0u;
        for(unsigned u=u0;u<u1;++u) {
            const double lo=(static_cast<double>(u)-halfD)*pitch,hi=lo+pitch;
            double val=0.0;
            if(hasFlat&&lo>=flatLo&&hi<=flatHi) {
                val=maxSpan;
                hasPrev=false;
            } else {
                const double intLo=hasPrev?prevInt:(sigma*tbl.evalDiff((lo-a)*invSigma,(lo-b)*invSigma));
                const double intHi=sigma*tbl.evalDiff((hi-a)*invSigma,(hi-b)*invSigma);
                hasPrev=true;prevInt=intHi;
                val=std::clamp(intHi-intLo,0.0,maxSpan);
            }
            if(accumulate) {
                if(val!=0.0){out[u]+=val;if(u<rLo)rLo=u;if(u+1u>rHi)rHi=u+1u;}
            } else {
                out[u]=val;
                if(val!=0.0){if(u<rLo)rLo=u;rHi=u+1u;}
            }
        }
        outLo=rLo;outHi=rHi;
    }

    void fillAxisProbAndDerivV5(double centre,double extent,unsigned dim,
        double* prob,double* dCentre,double* dSq,unsigned& outLo,unsigned& outHi,
        unsigned* outFlat0=nullptr,unsigned* outFlat1=nullptr,double* outFlatP=nullptr,double* outFlatDSq=nullptr) const noexcept {
        if(outFlat0)*outFlat0=dim;
        if(outFlat1)*outFlat1=0u;
        if(outFlatP)*outFlatP=0.0;
        if(outFlatDSq)*outFlatDSq=0.0;
        const double sigma=p.psfSigmaRad,invSigma=1.0/sigma,pitch=p.pixelPitchRad,invPitch=1.0/pitch;
        const double halfD=0.5*static_cast<double>(dim);
        const double a=centre-0.5*extent,b=centre+0.5*extent;
        const double margin=9.5*sigma;
        const int i0=std::max(0,static_cast<int>(std::floor((a-margin)*invPitch+halfD))-1);
        const int i1=std::min(static_cast<int>(dim)-1,static_cast<int>(std::ceil((b+margin)*invPitch+halfD)));
        if(i0>i1){outLo=dim;outHi=0u;return;}
        const auto& tbl=gaussianPrimQuinticV5();
        const unsigned u0=static_cast<unsigned>(i0),u1=static_cast<unsigned>(i1)+1u;
        if(extent==0.0) {
            const double invSigma2Over24=(invSigma*invSigma)*(1.0/24.0);
            double prevZ=((static_cast<double>(u0)-halfD)*pitch-centre)*invSigma;
            double prevCdf=tbl.evalCdf(prevZ),prevPdf=tbl.evalPdf(prevZ);
            unsigned rLo=dim,rHi=0u;
            for(unsigned u=u0;u<u1;++u) {
                const double zHi=((static_cast<double>(u+1u)-halfD)*pitch-centre)*invSigma;
                const double cdfHi=tbl.evalCdf(zHi),pdfHi=tbl.evalPdf(zHi);
                const double pv=cdfHi>prevCdf?(cdfHi-prevCdf):0.0;
                const double dc=(prevPdf-pdfHi)*invSigma;
                const double ds=(prevZ*prevPdf-zHi*pdfHi)*invSigma2Over24;
                prevZ=zHi;prevCdf=cdfHi;prevPdf=pdfHi;
                prob[u]=pv;dCentre[u]=dc;dSq[u]=ds;
                if(pv!=0.0||dc!=0.0||ds!=0.0){if(u<rLo)rLo=u;rHi=u+1u;}
            }
            outLo=rLo;outHi=rHi;
            return;
        }
        const double invExt=1.0/extent;
        const double inv2Ext3=1.0/(2.0*extent*extent*extent);
        const double maxSpan=std::min(extent,pitch);
        const double flatProb=maxSpan*invExt,flatDSq=-maxSpan*inv2Ext3;
        if(outFlatP)*outFlatP=flatProb;
        if(outFlatDSq)*outFlatDSq=flatDSq;
        const double stepZ=pitch*invSigma;
        double za=((static_cast<double>(u0)-halfD)*pitch-a)*invSigma;
        double zb=((static_cast<double>(u0)-halfD)*pitch-b)*invSigma;
        double pALo=0.0,cALo=0.0,pBLo=0.0,cBLo=0.0;
        tbl.evalPrimAndCdf(za,pALo,cALo);
        tbl.evalPrimAndCdf(zb,pBLo,cBLo);
        double prevInt=sigma*(pALo-pBLo);
        unsigned rLo=dim,rHi=0u;
        for(unsigned u=u0;u<u1;++u) {
            const double zaHi=za+stepZ,zbHi=zb+stepZ;
            if(za>=9.5&&zbHi<=-9.5) {
                prob[u]=flatProb;dCentre[u]=0.0;dSq[u]=flatDSq;
                prevInt=sigma*zaHi;cALo=1.0;cBLo=0.0;
                if(outFlat0&&u<*outFlat0)*outFlat0=u;
                if(outFlat1)*outFlat1=u+1u;
                if(u<rLo)rLo=u;
                rHi=u+1u;
                za=zaHi;zb=zbHi;
                continue;
            }
            double pAHi=0.0,cAHi=0.0,pBHi=0.0,cBHi=0.0;
            tbl.evalPrimAndCdf(zaHi,pAHi,cAHi);
            tbl.evalPrimAndCdf(zbHi,pBHi,cBHi);
            const double intHi=sigma*(pAHi-pBHi);
            const double integral=std::clamp(intHi-prevInt,0.0,maxSpan);
            const double pl=std::max(0.0,cAHi-cALo);
            const double pr=std::max(0.0,cBHi-cBLo);
            const double pv=integral*invExt;
            const double dc=(pr-pl)*invExt;
            const double ds=(0.5*(pr+pl)*extent-integral)*inv2Ext3;
            prob[u]=pv;dCentre[u]=dc;dSq[u]=ds;
            if(pv!=0.0||dc!=0.0||ds!=0.0){if(u<rLo)rLo=u;rHi=u+1u;}
            prevInt=intHi;cALo=cAHi;cBLo=cBHi;za=zaHi;zb=zbHi;
        }
        outLo=rLo;outHi=rHi;
    }

    static int solveHorizonYDerivFastV5(double aa,double bb,double cc,double x,double cutoff,
        double yMin,double yMax,double tyLo,double tyHi,double& outY,double* outDhDc=nullptr) noexcept {
        const double tx=std::tan(x),tx2=tx*tx,rx2=1.0+tx2,n=aa+bb*tx;
        const double fLo=(n+cc*tyLo)/std::sqrt(rx2+tyLo*tyLo);
        if(fLo>=cutoff){outY=yMin;return 0;}
        const double fHi=(n+cc*tyHi)/std::sqrt(rx2+tyHi*tyHi);
        if(fHi<cutoff){outY=yMax;return 2;}
        double ty=0.0;bool found=false;
        if(cutoff==0.0) {
            ty=-n/cc;
            const double y=fastAtanV5(ty);
            if(y>yMin&&y<yMax){outY=y;found=true;}
        } else {
            const double q2=cc*cc-cutoff*cutoff;
            const double q1=2.0*n*cc;
            const double q0=n*n-cutoff*cutoff*rx2;
            const auto checkT=[&](double t) noexcept {
                const double num=n+cc*t;
                if((cutoff>0.0&&num<0.0)||(cutoff<0.0&&num>0.0))return;
                const double y=fastAtanV5(t);
                if(y>yMin&&y<yMax){outY=y;ty=t;found=true;}
            };
            if(std::abs(q2)<1e-14) {
                if(std::abs(q1)>1e-14)checkT(-q0/q1);
            } else {
                const double disc=q1*q1-4.0*q2*q0;
                if(disc>=0.0) {
                    const double sq=std::sqrt(disc);
                    const double inv2=0.5/q2;
                    checkT((-q1-sq)*inv2);
                    if(!found)checkT((-q1+sq)*inv2);
                }
            }
        }
        if(!found){outY=yMax;return 2;}
        if(outDhDc) {
            const double d2=rx2+ty*ty;
            const double denom=(1.0+ty*ty)*(cc*rx2-n*ty);
            *outDhDc=(denom>0.0)?(d2*std::sqrt(d2)/denom):0.0;
        }
        return 1;
    }

    static int solveHorizonYDerivV5(double aa,double bb,double cc,double x,double cutoff,
        double yMin,double yMax,double& outY,double* outDhDc=nullptr) noexcept {
        return solveHorizonYDerivFastV5(aa,bb,cc,x,cutoff,yMin,yMax,std::tan(yMin),std::tan(yMax),outY,outDhDc);
    }

    static unsigned solveHorizonXIntervalsV5(double aa,double bb,double cc,double yVal,double cutoff,
        double xLo,double xHi,double outLo[3],double outHi[3]) noexcept {
        if(!(xHi>xLo))return 0u;
        const double ty=std::tan(yVal),r2=1.0+ty*ty,A=aa+cc*ty;
        double pts[4];
        unsigned nPts=0u;
        pts[nPts++]=xLo;
        const auto addRootT=[&](double t) noexcept {
            if(!std::isfinite(t))return;
            const double num=A+bb*t;
            if((cutoff>0.0&&num<0.0)||(cutoff<0.0&&num>0.0))return;
            const double xr=std::atan(t);
            if(xr>xLo&&xr<xHi&&nPts<3u)pts[nPts++]=xr;
        };
        if(cutoff==0.0) {
            if(std::abs(bb)>1e-14)addRootT(-A/bb);
        } else {
            const double q2=bb*bb-cutoff*cutoff;
            const double q1=2.0*A*bb;
            const double q0=A*A-cutoff*cutoff*r2;
            if(std::abs(q2)<1e-14) {
                if(std::abs(q1)>1e-14)addRootT(-q0/q1);
            } else {
                const double disc=q1*q1-4.0*q2*q0;
                if(disc>=0.0) {
                    const double sq=std::sqrt(disc);
                    const double inv2=0.5/q2;
                    addRootT((-q1-sq)*inv2);
                    addRootT((-q1+sq)*inv2);
                }
            }
        }
        pts[nPts++]=xHi;
        for(unsigned i=1u;i<nPts;++i) {
            const double key=pts[i];
            unsigned j=i;
            while(j>0u&&pts[j-1u]>key){pts[j]=pts[j-1u];--j;}
            pts[j]=key;
        }
        unsigned nOut=0u;
        for(unsigned i=0u;i+1u<nPts;++i) {
            if(!(pts[i+1u]>pts[i]))continue;
            const double xm=0.5*(pts[i]+pts[i+1u]);
            const double tx=std::tan(xm);
            const double lv=(A+bb*tx)/std::sqrt(r2+tx*tx);
            if(lv<cutoff) {
                if(nOut>0u&&outHi[nOut-1u]==pts[i])outHi[nOut-1u]=pts[i+1u];
                else {outLo[nOut]=pts[i];outHi[nOut]=pts[i+1u];++nOut;}
            }
        }
        return nOut;
    }

    static unsigned subtractIntervalsV5(const double aLo[3],const double aHi[3],unsigned nA,
        const double bLo[3],const double bHi[3],unsigned nB,double outLo[4],double outHi[4]) noexcept {
        // Compute (union of A) \ (union of B), where B consists of sorted disjoint intervals.
        unsigned nOut=0u;
        for(unsigned i=0u;i<nA;++i) {
            double curLo=aLo[i],curHi=aHi[i];
            for(unsigned j=0u;j<nB&&curLo<curHi;++j) {
                if(bHi[j]<=curLo)continue;
                if(bLo[j]>=curHi)break;
                if(bLo[j]>curLo&&nOut<4u){outLo[nOut]=curLo;outHi[nOut]=bLo[j];++nOut;}
                curLo=std::max(curLo,bHi[j]);
            }
            if(curLo<curHi&&nOut<4u){outLo[nOut]=curLo;outHi[nOut]=curHi;++nOut;}
        }
        return nOut;
    }

    static inline double dotRangeV5(const double* a,const double* b,unsigned n) noexcept {
#if FSIM_MOVING_INV_HAS_AVX2
        if(n>=8u&&movingInvHasAvx2())return dotAvx2FmaV5(a,b,n);
#endif
        double s=0.0;
        for(unsigned i=0u;i<n;++i)s+=a[i]*b[i];
        return s;
    }

    static inline bool colWHasOverlapV5(const conic_moments_v4::ColumnWeightsView& colW,
        unsigned c0,unsigned c1,unsigned r0,unsigned r1) noexcept {
        for(unsigned col=c0;col<c1;++col) {
            if(colW.rowBegin[col]<r1&&colW.rowEnd[col]>r0)return true;
        }
        return false;
    }

    static inline double contractColMajorV5(const conic_moments_v4::ColumnWeightsView& colW,
        const double* xBuf,unsigned c0,unsigned c1,const double* yBuf,unsigned r0,unsigned r1) noexcept {
        if(c0>=c1||r0>=r1)return 0.0;
        double acc=0.0;
        for(unsigned col=c0;col<c1;++col) {
            const double xv=xBuf[col];
            if(xv==0.0)continue;
            const unsigned wb=colW.rowBegin[col],we=colW.rowEnd[col];
            const unsigned a0=wb>r0?wb:r0,a1=we<r1?we:r1;
            if(a0>=a1)continue;
            acc+=xv*dotRangeV5(colW.weights+colW.colOffsets[col]+(a0-wb),yBuf+a0,a1-a0);
        }
        return acc;
    }

    bool computeGroundDerivSerialV5(double cutoff,GroundDerivCache& out) const {
        if(p.width>128u||p.height>128u)return false;
        out.cutoff=cutoff;
        out.dWave.assign(count,0.0);
        // Fast path: 2-point central difference via fastGroundProjectedNull
        // (~8 us vs ~200 us full 2D GL + 1000-pixel contraction, matches FD step).
        if(!exactCalibration&&optics.fastGroundProjectedNull) {
            const double dCut=cutStep/1024.0;
            const double cutP=std::min(high,cutoff+dCut);
            const double cutM=std::max(low,cutoff-dCut);
            const double span=cutP-cutM;
            if(span>0.0) {
                thread_local std::vector<double> tlScratch,tlWaveP,tlWaveM;
                if(tlWaveP.size()<count)tlWaveP.resize(count);
                if(tlWaveM.size()<count)tlWaveM.resize(count);
                double dUp=0.0,dTp=0.0,dUm=0.0,dTm=0.0;
                if(optics.fastGroundProjectedNull(forward,up,cutP,tlScratch,tlWaveP.data(),dUp,dTp)&&
                   optics.fastGroundProjectedNull(forward,up,cutM,tlScratch,tlWaveM.data(),dUm,dTm)) {
                    const double invSpan=1.0/span;
                    for(unsigned j=0u;j<count;++j)out.dWave[j]=(tlWaveP[j]-tlWaveM[j])*invSpan;
                    return true;
                }
            }
        }
        const double sigma=p.psfSigmaRad,pitch=p.pixelPitchRad,margin=9.0*sigma;
        const double fLeft=std::max(-1.55,-halfX-margin),fRight=std::min(1.55,halfX+margin);
        const double fBottom=std::max(-1.55,-halfY-margin),fTop=std::min(1.55,halfY+margin);
        const auto nativeForward=unit(forward),nativeUp=unit(up);
        auto nativeRight=unit(cross(nativeForward,nativeUp));
        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
        const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
        const double maxTx=std::max(std::abs(std::tan(fLeft)),std::abs(std::tan(fRight)));
        const double maxTy=std::max(std::abs(std::tan(fBottom)),std::abs(std::tan(fTop)));
        const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
        if(!(std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity)))return false;

        double botLo[3],botHi[3],topLo[3],topHi[3],actLo[4],actHi[4];
        const unsigned nBot=solveHorizonXIntervalsV5(aa,bb,cc,fBottom,cutoff,fLeft,fRight,botLo,botHi);
        const unsigned nTop=solveHorizonXIntervalsV5(aa,bb,cc,fTop,cutoff,fLeft,fRight,topLo,topHi);
        const unsigned nAct=subtractIntervalsV5(botLo,botHi,nBot,topLo,topHi,nTop,actLo,actHi);
        if(nAct==0u)return true;

        const unsigned w=p.width,h=p.height,symCols=(w+1u)/2u;
        const bool symX=(std::abs(bb)<=1e-15)&&(fLeft==-fRight);
        const bool hasProjSym=symX&&optics.projSymWeightedWeights&&
            optics.projSymWeightedWeights->size()==static_cast<std::size_t>(h)*symCols*count;
        const bool hasProjW=optics.projWeightedWeights&&
            optics.projWeightedWeights->size()==pixels*count;
        const unsigned colSpan=hasProjSym?symCols:w;
        const double panelCap=std::max(pitch,std::min(2.0*pitch,2.5*sigma));
        const double invPixelArea=1.0/pixelArea;
        alignas(32) double dField[128u*128u];
        std::fill_n(dField,static_cast<std::size_t>(h)*colSpan,0.0);
        unsigned rowMinC[128],rowMaxC[128];
        for(unsigned r=0u;r<h;++r){rowMinC[r]=colSpan;rowMaxC[r]=0u;}
        unsigned gR0=h,gR1=0u;
        alignas(32) double xPhi[128]{},yPhi[128]{};
        const bool oddW=((w&1u)!=0u);
        for(unsigned seg=0u;seg<nAct;++seg) {
            double sLo=actLo[seg],sHi=actHi[seg];
            if(hasProjSym) {
                if(sHi<=0.0)continue;
                if(sLo<0.0)sLo=0.0;
            }
            if(!(sHi>sLo))continue;
            const unsigned nPanels=std::max(1u,static_cast<unsigned>(std::ceil((sHi-sLo)/panelCap)));
            const double panelW=(sHi-sLo)/static_cast<double>(nPanels);
            const double halfPW=0.5*panelW;
            for(unsigned pi=0u;pi<nPanels;++pi) {
                const double xm=sLo+(static_cast<double>(pi)+0.5)*panelW;
                for(unsigned qk=0u;qk<5u;++qk) {
                    const double xq=xm+halfPW*kGl5X[qk];
                    double yq=0.0,dhdc=0.0;
                    if(solveHorizonYDerivV5(aa,bb,cc,xq,cutoff,fBottom,fTop,yq,&dhdc)!=1||!(dhdc>0.0))continue;
                    unsigned c0=w,c1=0u,r0=h,r1=0u;
                    fillPixelPhiV5(xq,w,xPhi,c0,c1);
                    if(c0>=c1)continue;
                    fillPixelPhiV5(yq,h,yPhi,r0,r1);
                    if(r0>=r1)continue;
                    if(r0<gR0)gR0=r0;
                    if(r1>gR1)gR1=r1;
                    const double qWeight=halfPW*kGl5W[qk]*dhdc*invPixelArea;
                    if(hasProjSym) {
                        for(unsigned col=c0;col<c1;++col) {
                            const double xv=xPhi[col];
                            if(xv==0.0)continue;
                            const unsigned sc=(col<symCols)?col:(w-1u-col);
                            const double mul=(oddW&&sc==symCols-1u)?2.0:1.0;
                            const double scaleX=qWeight*xv*mul;
                            for(unsigned row=r0;row<r1;++row) {
                                dField[static_cast<std::size_t>(row)*colSpan+sc]+=scaleX*yPhi[row];
                                if(sc<rowMinC[row])rowMinC[row]=sc;
                                if(sc+1u>rowMaxC[row])rowMaxC[row]=sc+1u;
                            }
                        }
                    } else {
                        for(unsigned row=r0;row<r1;++row) {
                            const double scaleY=qWeight*yPhi[row];
                            if(scaleY==0.0)continue;
                            double* dst=dField+static_cast<std::size_t>(row)*colSpan;
                            for(unsigned col=c0;col<c1;++col)dst[col]+=scaleY*xPhi[col];
                            if(c0<rowMinC[row])rowMinC[row]=c0;
                            if(c1>rowMaxC[row])rowMaxC[row]=c1;
                        }
                    }
                }
            }
        }
        if(gR0>=gR1)return true;
        double* dstWave=out.dWave.data();
        if(hasProjSym) {
            const double* symBase=optics.projSymWeightedWeights->data();
            for(unsigned row=gR0;row<gR1;++row) {
                const unsigned c0=rowMinC[row],c1=rowMaxC[row];
                if(c0>=c1)continue;
                const double* fRow=dField+static_cast<std::size_t>(row)*symCols;
                const std::size_t rBase=static_cast<std::size_t>(row)*symCols;
                for(unsigned col=c0;col<c1;++col) {
                    const double v=fRow[col];
                    if(v==0.0)continue;
                    waveScaledAddExactV5(dstWave,symBase+(rBase+col)*count,v,count);
                }
            }
        } else if(hasProjW) {
            const double* pwBase=optics.projWeightedWeights->data();
            for(unsigned row=gR0;row<gR1;++row) {
                const unsigned c0=rowMinC[row],c1=rowMaxC[row];
                if(c0>=c1)continue;
                const double* fRow=dField+static_cast<std::size_t>(row)*w;
                const std::size_t rBase=static_cast<std::size_t>(row)*w;
                for(unsigned col=c0;col<c1;++col) {
                    const double v=fRow[col];
                    if(v==0.0)continue;
                    waveScaledAddExactV5(dstWave,pwBase+(rBase+col)*count,v,count);
                }
            }
        } else {
            const double* wBase=optics.weights.data();
            const double* solBase=optics.solidAngles.data();
            for(unsigned row=gR0;row<gR1;++row) {
                const unsigned c0=rowMinC[row],c1=rowMaxC[row];
                if(c0>=c1)continue;
                const double* fRow=dField+static_cast<std::size_t>(row)*w;
                const std::size_t rBase=static_cast<std::size_t>(row)*w;
                for(unsigned col=c0;col<c1;++col) {
                    const double v=fRow[col];
                    if(v==0.0)continue;
                    const std::size_t idx=rBase+col;
                    waveScaledAddExactV5(dstWave,wBase+idx*count,v*solBase[idx]*invPixelArea,count);
                }
            }
            double prev=0.0;
            for(unsigned j=0u;j<count;++j){prev+=alpha*(dstWave[j]-prev);dstWave[j]=prev;}
            project(out.dWave,optics.nuisance);
        }
        return true;
    }

    const GroundDerivCache* getOrComputeGroundDerivV5(double cutoff) {
        for(std::size_t idx=0u;idx<groundDerivCacheV5.size();++idx) {
            if(exactScalar(groundDerivCacheV5[idx].cutoff,cutoff)) {
                if(idx>0u) {
                    const auto off=static_cast<std::ptrdiff_t>(idx);
                    std::rotate(groundDerivCacheV5.begin(),groundDerivCacheV5.begin()+off,groundDerivCacheV5.begin()+off+1);
                }
                return &groundDerivCacheV5.front();
            }
        }
        GroundDerivCache entry;
        if(!computeGroundDerivSerialV5(cutoff,entry))return nullptr;
        if(groundDerivCacheV5.size()>=activeMaxPhaseBanksV5())groundDerivCacheV5.pop_back();
        groundDerivCacheV5.insert(groundDerivCacheV5.begin(),std::move(entry));
        return &groundDerivCacheV5.front();
    }

    void prepareGroundDerivsBatchV5(const std::vector<double>& cutoffs) {
        if(cutoffs.size()<2u||!colReticleV5Ptr||!colReticleV5Ptr->ready)return;
        std::vector<double> miss;
        std::vector<std::uint64_t> seen;
        for(const double cut:cutoffs) {
            bool found=false;
            for(const auto& e:groundDerivCacheV5)if(exactScalar(e.cutoff,cut)){found=true;break;}
            if(!found) {
                const auto key=cutoffBits(cut);
                if(std::find(seen.begin(),seen.end(),key)==seen.end()){seen.push_back(key);miss.push_back(cut);}
            }
        }
        if(miss.size()<2u)return;
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?std::min(maxW,static_cast<unsigned>(miss.size())):1u;
        std::vector<GroundDerivCache> built(miss.size());
        std::vector<unsigned char> okArr(miss.size(),0u);
        std::atomic<std::size_t> nextI{0u};
        const auto work=[&](unsigned) noexcept {
            while(true) {
                const std::size_t i=nextI.fetch_add(1u,std::memory_order_relaxed);
                if(i>=miss.size())break;
                okArr[i]=computeGroundDerivSerialV5(miss[i],built[i])?1u:0u;
            }
        };
        runPoolOrSerial(workers,work);
        for(std::size_t i=0u;i<miss.size();++i) {
            if(!okArr[i])continue;
            if(groundDerivCacheV5.size()>=activeMaxPhaseBanksV5())groundDerivCacheV5.pop_back();
            groundDerivCacheV5.insert(groundDerivCacheV5.begin(),std::move(built[i]));
        }
    }

    struct RayPartialsV5 {
        std::array<V,4> dReadDir{},dReadDeriv{};
        std::array<RayPath,8> endpointRays{};
        std::array<double,4> span{};
    };

    bool computeRayPartialsV5(const Shape& currentSq,unsigned branch,const Shape& lower,const Shape& upper,
        bool clampToBox,RayPartialsV5& out) const {
        for(unsigned coord=0u;coord<4u;++coord) {
            const double step=p.pixelPitchRad/1024.0;
            auto plus=currentSq,minus=currentSq;
            if(clampToBox) {
                plus[coord]=std::min(upper[coord],currentSq[coord]+step);
                minus[coord]=std::max(lower[coord],currentSq[coord]-step);
            } else {
                plus[coord]+=step;minus[coord]-=step;
            }
            const double span=plus[coord]-minus[coord];
            if(!(span>0.0))return false;
            const Shape gp=geometry(plus),gm=geometry(minus);
            if(!valid(gp)||!valid(gm)||(gp[0]==gp[2]&&gp[1]==gp[3])||(gm[0]==gm[2]&&gm[1]==gm[3]))return false;
            const auto rp=path(gp,branch),rm=path(gm,branch);
            if(!rp||!rm||rp->stationary||rm->stationary)return false;
            const double invSpan=1.0/span;
            out.dReadDir[coord]=scale(subtract(rp->readDirection,rm->readDirection),invSpan);
            out.dReadDeriv[coord]=scale(subtract(rp->readDerivative,rm->readDerivative),invSpan);
            out.endpointRays[2u*coord]=*rp;
            out.endpointRays[2u*coord+1u]=*rm;
            out.span[coord]=span;
        }
        return true;
    }

    static inline void rayPositionPartialsAtTimeV5(const RayPath& basePath,const RayPartialsV5& rp,
        double relTime,double halfSubDt,double outDx[4],double outDy[4]) noexcept {
        const V a=add(basePath.readDirection,scale(basePath.readDerivative,relTime));
        const double la=norm(a);
        const double invLa=1.0/la;
        const V aHat=scale(a,invLa);
        const V b=subtract(aHat,scale(basePath.readDerivative,halfSubDt));
        const double lb=norm(b);
        const double invLb=1.0/lb;
        const V bHat=scale(b,invLb);
        const double invBx2By2=1.0/(bHat.x*bHat.x+bHat.y*bHat.y);
        const double invBx2Bz2=1.0/(bHat.x*bHat.x+bHat.z*bHat.z);
        for(unsigned coord=0u;coord<4u;++coord) {
            const V da=add(rp.dReadDir[coord],scale(rp.dReadDeriv[coord],relTime));
            const V daHat=scale(subtract(da,scale(aHat,dot(aHat,da))),invLa);
            const V db=subtract(daHat,scale(rp.dReadDeriv[coord],halfSubDt));
            const V dbHat=scale(subtract(db,scale(bHat,dot(bHat,db))),invLb);
            outDx[coord]=(bHat.x*dbHat.y-bHat.y*dbHat.x)*invBx2By2;
            outDy[coord]=(bHat.x*dbHat.z-bHat.z*dbHat.x)*invBx2Bz2;
        }
    }

    void computeOccPartialsSingleV5(const conic_moments_v4::ColumnWeightsView& colW,
        double aa,double bb,double cc,double fLeft,double fRight,double fBottom,double fTop,
        double x0,double x1,double y0,double y1,double cutoff,bool needCutDeriv,
        double& dOccDx0,double& dOccDx1,double& dOccDy0,double& dOccDy1,double& dOccDc) const noexcept {
        dOccDx0=0.0;dOccDx1=0.0;dOccDy0=0.0;dOccDy1=0.0;dOccDc=0.0;
        const double tx0=std::max(fLeft,x0),tx1=std::min(fRight,x1);
        const double ty0=std::max(fBottom,y0),ty1=std::min(fTop,y1);
        if(!(tx1>tx0)||!(ty1>ty0))return;
        const unsigned w=p.width,h=p.height;
        const double pitch=p.pixelPitchRad,invPitch=1.0/pitch,sigma=p.psfSigmaRad,invSigma=1.0/sigma;
        const double tail95=9.5*sigma;
        const unsigned cBox0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((tx0-tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
        const unsigned cBox1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((tx1+tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
        const unsigned rBox0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((ty0-tail95)*invPitch+0.5*h)),0,static_cast<int>(h)));
        const unsigned rBox1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((ty1+tail95)*invPitch+0.5*h)),0,static_cast<int>(h)));
        if(cBox0>=cBox1||rBox0>=rBox1||!colWHasOverlapV5(colW,cBox0,cBox1,rBox0,rBox1))return;
        const double invArea=1.0/pixelArea;
        const double tanTy0=std::tan(ty0),tanTy1=std::tan(ty1);
        alignas(32) double xBuf[128]{},yBuf[128]{};
        if(x0>fLeft&&x0<fRight) {
            double yTop=ty0;
            (void)solveHorizonYDerivFastV5(aa,bb,cc,x0,cutoff,ty0,ty1,tanTy0,tanTy1,yTop);
            if(yTop>ty0) {
                unsigned c0=w,c1=0u,r0=h,r1=0u;
                fillPixelPhiV5(x0,w,xBuf,c0,c1);
                if(c0<c1&&colWHasOverlapV5(colW,c0,c1,rBox0,rBox1)) {
                    fillPixelIntegralAddV5(ty0,yTop,h,yBuf,r0,r1,false);
                    if(r0<r1)dOccDx0=-invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,r0,r1);
                }
            }
        }
        if(x1>fLeft&&x1<fRight) {
            double yTop=ty0;
            (void)solveHorizonYDerivFastV5(aa,bb,cc,x1,cutoff,ty0,ty1,tanTy0,tanTy1,yTop);
            if(yTop>ty0) {
                unsigned c0=w,c1=0u,r0=h,r1=0u;
                fillPixelPhiV5(x1,w,xBuf,c0,c1);
                if(c0<c1&&colWHasOverlapV5(colW,c0,c1,rBox0,rBox1)) {
                    fillPixelIntegralAddV5(ty0,yTop,h,yBuf,r0,r1,false);
                    if(r0<r1)dOccDx1=+invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,r0,r1);
                }
            }
        }
        double gLo0[3],gHi0[3],gLo1[3],gHi1[3];
        const unsigned nG0=solveHorizonXIntervalsV5(aa,bb,cc,ty0,cutoff,tx0,tx1,gLo0,gHi0);
        const unsigned nG1=solveHorizonXIntervalsV5(aa,bb,cc,ty1,cutoff,tx0,tx1,gLo1,gHi1);
        if(y0>fBottom&&y0<fTop&&nG0>0u) {
            unsigned c0=w,c1=0u,r0=h,r1=0u;
            fillPixelPhiV5(y0,h,yBuf,r0,r1);
            if(r0<r1&&colWHasOverlapV5(colW,cBox0,cBox1,r0,r1)) {
                if(nG0==1u) {
                    fillPixelIntegralAddV5(gLo0[0],gHi0[0],w,xBuf,c0,c1,false);
                } else {
                    std::fill_n(xBuf,w,0.0);
                    for(unsigned gi=0u;gi<nG0;++gi)fillPixelIntegralAddV5(gLo0[gi],gHi0[gi],w,xBuf,c0,c1,true);
                }
                if(c0<c1)dOccDy0=-invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,r0,r1);
            }
        }
        if(y1>fBottom&&y1<fTop&&nG1>0u) {
            unsigned c0=w,c1=0u,r0=h,r1=0u;
            fillPixelPhiV5(y1,h,yBuf,r0,r1);
            if(r0<r1&&colWHasOverlapV5(colW,cBox0,cBox1,r0,r1)) {
                if(nG1==1u) {
                    fillPixelIntegralAddV5(gLo1[0],gHi1[0],w,xBuf,c0,c1,false);
                } else {
                    std::fill_n(xBuf,w,0.0);
                    for(unsigned gi=0u;gi<nG1;++gi)fillPixelIntegralAddV5(gLo1[gi],gHi1[gi],w,xBuf,c0,c1,true);
                }
                if(c0<c1)dOccDy1=+invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,r0,r1);
            }
        }
        if(needCutDeriv&&nG0>0u) {
            double hLo[4],hHi[4];
            const unsigned nH=subtractIntervalsV5(gLo0,gHi0,nG0,gLo1,gHi1,nG1,hLo,hHi);
            const double panelCap=std::max(pitch,2.5*sigma);
            double accC=0.0;
            for(unsigned seg=0u;seg<nH;++seg) {
                const double sLo=hLo[seg],sHi=hHi[seg];
                const unsigned sC0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((sLo-tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                const unsigned sC1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((sHi+tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                if(sC0>=sC1||!colWHasOverlapV5(colW,sC0,sC1,rBox0,rBox1))continue;
                const unsigned nPanels=std::max(1u,static_cast<unsigned>(std::ceil((sHi-sLo)/panelCap)));
                const double panelW=(sHi-sLo)/static_cast<double>(nPanels);
                const double halfPW=0.5*panelW;
                for(unsigned pi=0u;pi<nPanels;++pi) {
                    const double xm=sLo+(static_cast<double>(pi)+0.5)*panelW;
                    for(unsigned qk=0u;qk<3u;++qk) {
                        const double xq=xm+halfPW*kGl3XV5[qk];
                        const unsigned qC0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((xq-tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                        const unsigned qC1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((xq+tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                        if(qC0>=qC1||!colWHasOverlapV5(colW,qC0,qC1,rBox0,rBox1))continue;
                        double yq=0.0,dhdc=0.0;
                        if(solveHorizonYDerivFastV5(aa,bb,cc,xq,cutoff,ty0,ty1,tanTy0,tanTy1,yq,&dhdc)!=1||!(dhdc>0.0))continue;
                        unsigned c0=w,c1=0u,r0=h,r1=0u;
                        fillPixelPhiV5(xq,w,xBuf,c0,c1);
                        if(c0>=c1)continue;
                        fillPixelPhiV5(yq,h,yBuf,r0,r1);
                        if(r0>=r1)continue;
                        accC+=halfPW*kGl3WV5[qk]*dhdc*invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,r0,r1);
                    }
                }
            }
            dOccDc=accC;
        }
        (void)invSigma;
    }

    double evaluateDirectOccDotV5(const conic_moments_v4::ColumnWeightsView& colW,
        double aa,double bb,double cc,double fLeft,double fRight,double fBottom,double fTop,
        double x0,double x1,double y0,double y1,double cutoff) const noexcept {
        const double tx0=std::max(fLeft,x0),tx1=std::min(fRight,x1);
        const double ty0=std::max(fBottom,y0),ty1=std::min(fTop,y1);
        if(!(tx1>tx0)||!(ty1>ty0))return 0.0;
        const unsigned w=p.width,h=p.height;
        const double pitch=p.pixelPitchRad,invPitch=1.0/pitch,sigma=p.psfSigmaRad,invSigma=1.0/sigma;
        const double tail95=9.5*sigma;
        const unsigned cBox0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((tx0-tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
        const unsigned cBox1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((tx1+tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
        const unsigned rBox0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((ty0-tail95)*invPitch+0.5*h)),0,static_cast<int>(h)));
        const unsigned rBox1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((ty1+tail95)*invPitch+0.5*h)),0,static_cast<int>(h)));
        if(cBox0>=cBox1||rBox0>=rBox1||!colWHasOverlapV5(colW,cBox0,cBox1,rBox0,rBox1))return 0.0;
        const double invArea=1.0/pixelArea;
        double gLo0[3],gHi0[3],gLo1[3],gHi1[3];
        const unsigned nG0=solveHorizonXIntervalsV5(aa,bb,cc,ty0,cutoff,tx0,tx1,gLo0,gHi0);
        if(nG0==0u)return 0.0;
        const unsigned nG1=solveHorizonXIntervalsV5(aa,bb,cc,ty1,cutoff,tx0,tx1,gLo1,gHi1);
        alignas(32) double xBuf[128]{},yBuf[128]{};
        double acc=0.0;
        if(nG1>0u) {
            unsigned r0=h,r1=0u;
            fillPixelIntegralAddV5(ty0,ty1,h,yBuf,r0,r1,false);
            if(r0<r1) {
                unsigned c0=w,c1=0u;
                if(nG1==1u) {
                    fillPixelIntegralAddV5(gLo1[0],gHi1[0],w,xBuf,c0,c1,false);
                } else {
                    std::fill_n(xBuf,w,0.0);
                    for(unsigned gi=0u;gi<nG1;++gi)fillPixelIntegralAddV5(gLo1[gi],gHi1[gi],w,xBuf,c0,c1,true);
                }
                if(c0<c1)acc+=invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,r0,r1);
            }
        }
        double hLo[4],hHi[4];
        const unsigned nH=subtractIntervalsV5(gLo0,gHi0,nG0,gLo1,gHi1,nG1,hLo,hHi);
        if(nH>0u) {
            const double tanTy0=std::tan(ty0),tanTy1=std::tan(ty1);
            const auto& tbl=gaussianPrimQuinticV5();
            const double halfH=0.5*static_cast<double>(h);
            alignas(32) double rowConst[128]{};
            bool rowConstReady=false;
            const auto ensureRowConst=[&]() noexcept {
                if(rowConstReady)return;
                rowConstReady=true;
                double edge=(static_cast<double>(rBox0)-halfH)*pitch;
                double prevP=tbl.eval((edge-ty0)*invSigma);
                for(unsigned r=rBox0;r<rBox1;++r) {
                    const double hiE=edge+pitch;
                    const double nextP=tbl.eval((hiE-ty0)*invSigma);
                    rowConst[r]=sigma*(nextP-prevP);
                    edge=hiE;prevP=nextP;
                }
            };
            const double panelCap=std::max(pitch,2.0*sigma);
            for(unsigned seg=0u;seg<nH;++seg) {
                const double sLo=hLo[seg],sHi=hHi[seg];
                const unsigned sC0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((sLo-tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                const unsigned sC1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((sHi+tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                if(sC0>=sC1||!colWHasOverlapV5(colW,sC0,sC1,rBox0,rBox1))continue;
                ensureRowConst();
                const unsigned nPanels=std::max(1u,static_cast<unsigned>(std::ceil((sHi-sLo)/panelCap)));
                const double panelW=(sHi-sLo)/static_cast<double>(nPanels);
                const double halfPW=0.5*panelW;
                for(unsigned pi=0u;pi<nPanels;++pi) {
                    const double xm=sLo+(static_cast<double>(pi)+0.5)*panelW;
                    for(unsigned qk=0u;qk<5u;++qk) {
                        const double xq=xm+halfPW*kGl5X[qk];
                        const unsigned qC0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((xq-tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                        const unsigned qC1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((xq+tail95)*invPitch+0.5*w)),0,static_cast<int>(w)));
                        if(qC0>=qC1||!colWHasOverlapV5(colW,qC0,qC1,rBox0,rBox1))continue;
                        double yTop=ty0;
                        (void)solveHorizonYDerivFastV5(aa,bb,cc,xq,cutoff,ty0,ty1,tanTy0,tanTy1,yTop);
                        if(!(yTop>ty0))continue;
                        unsigned c0=w,c1=0u;
                        fillPixelPhiV5(xq,w,xBuf,c0,c1);
                        if(c0>=c1)continue;
                        const unsigned rB=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((yTop+tail95)*invPitch+halfH)),static_cast<int>(rBox0),static_cast<int>(rBox1)));
                        if(rBox0>=rB||!colWHasOverlapV5(colW,c0,c1,rBox0,rB))continue;
                        const double maxSpan=std::min(yTop-ty0,pitch);
                        const bool clampBelow=(yTop-ty0<pitch);
                        const unsigned rTop0=clampBelow?rBox0:static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((yTop-tail95)*invPitch+halfH)),static_cast<int>(rBox0),static_cast<int>(rB)));
                        for(unsigned r=rBox0;r<rTop0;++r)yBuf[r]=rowConst[r];
                        double edge=(static_cast<double>(rTop0)-halfH)*pitch;
                        double prevP=tbl.eval((edge-yTop)*invSigma);
                        for(unsigned r=rTop0;r<rB;++r) {
                            const double hiE=edge+pitch;
                            const double nextP=tbl.eval((hiE-yTop)*invSigma);
                            yBuf[r]=std::clamp(rowConst[r]-sigma*(nextP-prevP),0.0,maxSpan);
                            edge=hiE;prevP=nextP;
                        }
                        acc+=halfPW*kGl5W[qk]*invArea*contractColMajorV5(colW,xBuf,c0,c1,yBuf,rBox0,rB);
                    }
                }
            }
        }
        return acc;
    }

    bool evaluateAnalyticJacobianTrustV5(const Shape& current,unsigned branch,const Shape& lower,const Shape& upper,
        const Fit& curFit,std::array<std::vector<double>,7>& outJacobian) {
        if(exactCalibration||regionalOperator!=RegionalOperator::ConicFastV5||!certifiedArithmeticV2()||
           !colReticleV5Ptr||!colReticleV5Ptr->ready||!sourceWaveOpticsV5||!sourceWaveOpticsV5->eligibleOptics()||
           p.width>128u||p.height>128u)return false;
        const Shape curGeom=geometry(current);
        if(!valid(curGeom)||(curGeom[0]==curGeom[2]&&curGeom[1]==curGeom[3]))return false;
        const double minExtent=p.pixelPitchRad/32.0;
        const bool pointZero=(curGeom[4]==0.0&&curGeom[5]==0.0);
        if(!pointZero&&!(curGeom[4]>=minExtent&&curGeom[5]>=minExtent))return false;
        const Trajectory* curTraj=prepare(curGeom,branch);
        if(!curTraj||curTraj->path.stationary)return false;
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        if(curTraj->x.size()!=samples||curTraj->subexposureSource.size()!=samples)return false;

        RayPartialsV5 rayPartials{};
        if(!computeRayPartialsV5(current,branch,lower,upper,true,rayPartials))return false;

        const double cutCur=curGeom[6];
        const double dCutStep=cutStep/1024.0;
        const double cutP=std::min(upper[6],cutCur+dCutStep),cutM=std::max(lower[6],cutCur-dCutStep);
        if(!(cutP>cutM))return false;
        if(!calibration(cutCur,false))return false;
        const GroundDerivCache* gDeriv=getOrComputeGroundDerivV5(cutCur);
        if(!gDeriv||gDeriv->dWave.size()!=count)return false;

        BasisView baseView{};
        if(!basisView(curGeom,branch,baseView))return false;

        const double sigma=p.psfSigmaRad,margin=9.0*sigma;
        const double fLeft=std::max(-1.55,-halfX-margin),fRight=std::min(1.55,halfX+margin);
        const double fBottom=std::max(-1.55,-halfY-margin),fTop=std::min(1.55,halfY+margin);
        const auto nativeForward=unit(forward),nativeUp=unit(up);
        auto nativeRight=unit(cross(nativeForward,nativeUp));
        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
        const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
        const auto eligible=[&](double rL,double rR,double rB,double rT) noexcept {
            const double lE=std::max(fLeft,rL),rE=std::min(fRight,rR);
            const double bE=std::max(fBottom,rB),tE=std::min(fTop,rT);
            if(!(rE>lE)||!(tE>bE))return true;
            const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
            const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
            const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
            return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
        };
        const double wBox=curGeom[4],hBox=curGeom[5],halfW=0.5*wBox,halfH=0.5*hBox;
        const double areaScale=(wBox*hBox)/pixelArea;
        const double inv4W=pointZero?0.0:(1.0/(4.0*wBox)),inv4H=pointZero?0.0:(1.0/(4.0*hBox));
        const double dAreaDsw=pointZero?0.0:(hBox/(2.0*wBox*pixelArea)),dAreaDsh=pointZero?0.0:(wBox/(2.0*hBox*pixelArea));
        const double halfSubDt=0.5*p.integrationTimeS/static_cast<double>(p.exposureSamples);
        const double invFreqCount=1.0/(c.frequencyHz*static_cast<double>(count));
        const double invExp=1.0/static_cast<double>(p.exposureSamples);
        const bool allPureSky=pointZero||(curTraj->minimumLevel>=cutCur);
        bool allPureGroundInside=false;
        if(!allPureSky&&curTraj->maximumLevel<cutCur) {
            allPureGroundInside=true;
            for(std::size_t ti=0u;ti<samples;++ti) {
                const double xi=curTraj->x[ti],yi=curTraj->y[ti];
                if(xi-halfW<fLeft||xi+halfW>fRight||yi-halfH<fBottom||yi+halfH>fTop){allPureGroundInside=false;break;}
            }
        }
        const bool hasStraddle=(!allPureSky&&!allPureGroundInside);

        // Store per-subexposure derivatives: 7 for du_occ (0..6) and 6 for dv (0..5) = 13 doubles/ti.
        if(jacSubPhaseValsV5.size()<13u*samples)jacSubPhaseValsV5.resize(13u*samples);
        double* subDerivBase=jacSubPhaseValsV5.data();
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?maxW:1u;
        std::atomic<unsigned> nextJ{0u};
        std::atomic<bool> failed{false};
        const auto runTi=[&](unsigned) noexcept {
            alignas(32) double xP[128]{},dXc[128]{},dXs[128]{};
            alignas(32) double yP[128]{},dYc[128]{},dYs[128]{};
            while(!failed.load(std::memory_order_relaxed)) {
                const unsigned jStart=nextJ.fetch_add(8u,std::memory_order_relaxed);
                if(jStart>=count)break;
                const unsigned jEnd=std::min(count,jStart+8u);
                for(unsigned j=jStart;j<jEnd&&!failed.load(std::memory_order_relaxed);++j) {
                    const double jBaseTime=measured.exposureStartTimeS+(static_cast<double>(j)+0.5)*invFreqCount+halfSubDt-measured.timeS;
                    for(unsigned k=0u;k<p.exposureSamples;++k) {
                        const std::size_t ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                        const double relTime=jBaseTime+p.integrationTimeS*((static_cast<double>(k)+0.5)*invExp-0.5);
                        double dxDq[4],dyDq[4];
                        rayPositionPartialsAtTimeV5(curTraj->path,rayPartials,relTime,halfSubDt,dxDq,dyDq);

                        const double xi=curTraj->x[ti],yi=curTraj->y[ti];
                        unsigned xc0=p.width,xc1=0u,yr0=p.height,yr1=0u;
                        unsigned fc0=p.width,fc1=0u,fr0=p.height,fr1=0u;
                        double flatX=0.0,flatDXs=0.0,flatY=0.0,flatDYs=0.0;
                        fillAxisProbAndDerivV5(xi,wBox,p.width,xP,dXc,dXs,xc0,xc1,&fc0,&fc1,&flatX,&flatDXs);
                        fillAxisProbAndDerivV5(yi,hBox,p.height,yP,dYc,dYs,yr0,yr1,&fr0,&fr1,&flatY,&flatDYs);
                        double dSdx=0.0,dSdy=0.0,dSdsw=0.0,dSdsh=0.0;
                        if(xc0<xc1&&yr0<yr1) {
                            const bool okJ=(fc1>fc0+6u&&fr1>fr0+4u&&sourceWaveOpticsV5->hasPhaseDeltaFast(j))
                                ?sourceWaveOpticsV5->addPhaseJac4FastV5(j,k,xP,dXc,dXs,yP,dYc,dYs,xc0,xc1,yr0,yr1,
                                    fc0,fc1,flatX,flatDXs,fr0,fr1,flatY,flatDYs,dSdx,dSdy,dSdsw,dSdsh)
                                :sourceWaveOpticsV5->addSampleRangeJac4FastV5(xP,dXc,dXs,yP,dYc,dYs,xc0,xc1,yr0,yr1,ti,dSdx,dSdy,dSdsw,dSdsh);
                            if(!okJ) {
                                failed.store(true,std::memory_order_relaxed);break;
                            }
                            std::fill_n(xP+xc0,xc1-xc0,0.0);std::fill_n(dXc+xc0,xc1-xc0,0.0);std::fill_n(dXs+xc0,xc1-xc0,0.0);
                            std::fill_n(yP+yr0,yr1-yr0,0.0);std::fill_n(dYc+yr0,yr1-yr0,0.0);std::fill_n(dYs+yr0,yr1-yr0,0.0);
                        }
                        for(unsigned pIdx=0u;pIdx<4u;++pIdx)subDerivBase[(7u+pIdx)*samples+ti]=dSdx*dxDq[pIdx]+dSdy*dyDq[pIdx];
                        subDerivBase[11u*samples+ti]=dSdsw;
                        subDerivBase[12u*samples+ti]=dSdsh;
                        if(hasStraddle) {
                            double dOccDx=0.0,dOccDy=0.0,dOccDsw=0.0,dOccDsh=0.0,dOccDc=0.0;
                            const double x0=xi-halfW,x1=xi+halfW,y0=yi-halfH,y1=yi+halfH;
                            const double lv0=curTraj->levelMin[ti],lv1=curTraj->levelMax[ti];
                            if(lv0>=cutCur) {
                            } else if(lv1<cutCur&&x0>=fLeft&&x1<=fRight&&y0>=fBottom&&y1<=fTop) {
                                const double sVal=curTraj->subexposureSource[ti];
                                dOccDx=areaScale*dSdx;
                                dOccDy=areaScale*dSdy;
                                dOccDsw=dAreaDsw*sVal+areaScale*dSdsw;
                                dOccDsh=dAreaDsh*sVal+areaScale*dSdsh;
                            } else {
                                if(!eligible(x0,x1,y0,y1)){failed.store(true,std::memory_order_relaxed);break;}
                                const auto colW=colReticleV5Ptr->view(ti);
                                double d0=0.0,d1=0.0,d2=0.0,d3=0.0,dc=0.0;
                                computeOccPartialsSingleV5(colW,aa,bb,cc,fLeft,fRight,fBottom,fTop,x0,x1,y0,y1,cutCur,true,d0,d1,d2,d3,dc);
                                dOccDx=d0+d1;
                                dOccDy=d2+d3;
                                dOccDsw=(d1-d0)*inv4W;
                                dOccDsh=(d3-d2)*inv4H;
                                dOccDc=dc;
                            }
                            for(unsigned pIdx=0u;pIdx<4u;++pIdx)subDerivBase[pIdx*samples+ti]=-(dOccDx*dxDq[pIdx]+dOccDy*dyDq[pIdx]);
                            subDerivBase[4u*samples+ti]=-dOccDsw;
                            subDerivBase[5u*samples+ti]=-dOccDsh;
                            subDerivBase[6u*samples+ti]=-dOccDc;
                        }
                    }
                }
            }
        };
        runPoolOrSerial(workers,runTi);
        if(failed.load(std::memory_order_relaxed))return false;

        std::array<std::vector<double>,6> dv{};
        for(unsigned k=0u;k<6u;++k) {
            dv[k].resize(count);
            const double* src=subDerivBase+(7u+k)*samples;
            double prev=0.0;
            for(unsigned j=0u;j<count;++j) {
                double sum=0.0;
                const std::size_t bTi=static_cast<std::size_t>(j)*p.exposureSamples;
                for(unsigned e=0u;e<p.exposureSamples;++e)sum+=src[bTi+e];
                prev+=alpha*(sum-prev);
                dv[k][j]=prev;
            }
            project(dv[k],optics.nuisance);
        }
        std::array<std::vector<double>,7> du{};
        if(allPureSky) {
            for(unsigned k=0u;k<6u;++k)du[k].assign(count,0.0);
            du[6]=gDeriv->dWave;
        } else if(allPureGroundInside) {
            const auto& v0Src=*baseView.proj1;
            for(unsigned k=0u;k<4u;++k) {
                du[k].resize(count);
                for(unsigned j=0u;j<count;++j)du[k][j]=-areaScale*dv[k][j];
            }
            du[4].resize(count);du[5].resize(count);
            for(unsigned j=0u;j<count;++j) {
                du[4][j]=-areaScale*dv[4][j]-dAreaDsw*v0Src[j];
                du[5][j]=-areaScale*dv[5][j]-dAreaDsh*v0Src[j];
            }
            du[6]=gDeriv->dWave;
        } else {
            for(unsigned k=0u;k<7u;++k) {
                du[k].resize(count);
                const double* src=subDerivBase+k*samples;
                double prev=0.0;
                for(unsigned j=0u;j<count;++j) {
                    double sum=0.0;
                    const std::size_t bTi=static_cast<std::size_t>(j)*p.exposureSamples;
                    for(unsigned e=0u;e<p.exposureSamples;++e)sum+=src[bTi+e];
                    prev+=alpha*(sum-prev);
                    du[k][j]=prev;
                }
                project(du[k],optics.nuisance);
            }
            const auto& dgW=gDeriv->dWave;
            for(unsigned j=0u;j<count;++j)du[6][j]+=dgW[j];
        }
        // Build sky-relative u0, v0 and apply exact Golub-Pereyra variable projection.
        const auto& v0=*baseView.proj1;
        std::vector<double> u0(count);
        if(baseView.sourceRelativeGround) {
            const auto& gW=*baseView.proj0;
            for(unsigned j=0u;j<count;++j)u0[j]=gW[j]-areaScale*v0[j];
        } else {
            u0=*baseView.proj0;
        }
        const double uu0=inner(u0,u0),uv0=inner(u0,v0),vv0=inner(v0,v0),det0=uu0*vv0-uv0*uv0;
        if(!(uu0>0.0)||!(vv0>0.0)||!(det0>128.0*epsilon*uu0*vv0))return false;
        const double b0=curFit.background,d0=curFit.source;
        std::vector<double> rRaw(count);
        for(unsigned j=0u;j<count;++j)rRaw[j]=data[j]-b0*u0[j]-d0*v0[j];
        const double invStd=1.0/std::sqrt(variance);
        std::vector<double> wk(count);
        for(unsigned k=0u;k<7u;++k) {
            if(k<6u) {
                for(unsigned j=0u;j<count;++j)wk[j]=b0*du[k][j]+d0*dv[k][j];
            } else {
                for(unsigned j=0u;j<count;++j)wk[j]=b0*du[k][j];
            }
            const double rhsU=inner(rRaw,du[k])-inner(u0,wk);
            const double rhsV=(k<6u?inner(rRaw,dv[k]):0.0)-inner(v0,wk);
            const double db=(rhsU*vv0-rhsV*uv0)/det0;
            const double dd=(rhsV*uu0-rhsU*uv0)/det0;
            outJacobian[k].resize(count);
            for(unsigned j=0u;j<count;++j) {
                const double val=-invStd*(wk[j]+db*u0[j]+dd*v0[j]);
                if(!std::isfinite(val))return false;
                outJacobian[k][j]=val;
            }
        }
        return true;
    }

    struct Information {double capture=0,first=0,last=0,readRate=0,firstState=0,lastState=0;};

    std::optional<Information> finalizeInformationFromJacobian(
        const std::vector<double>& baseProj0,const std::vector<double>& baseProj1,
        std::array<std::vector<double>,7>& jacobian,const std::array<std::array<V,7>,6>& target) const {
        std::array<std::vector<double>,2> amplitude{{baseProj0,baseProj1}};
        for(unsigned colIdx=0u;colIdx<2u;++colIdx) {
            auto& column=amplitude[colIdx];
            if(colIdx==1u) {
                for(unsigned pass=0u;pass<2u;++pass) {
                    const double aVal=inner(column,amplitude[0]);
                    for(unsigned j=0u;j<count;++j)column[j]-=aVal*amplitude[0][j];
                }
            }
            const double length=std::sqrt(inner(column,column));if(!(length>128*epsilon))return std::nullopt;
            for(auto& value:column)value/=length;
        }
        Shape norms{};
        for(unsigned coordinate=0u;coordinate<7u;++coordinate) {
            for(unsigned pass=0u;pass<2u;++pass)for(const auto& column:amplitude) {
                const double coefficient=inner(jacobian[coordinate],column);
                for(unsigned j=0u;j<count;++j)jacobian[coordinate][j]-=coefficient*column[j];
            }
            double sum2=0.,maxAbs=0.;
            for(const auto value:jacobian[coordinate]) {
                const double av=std::abs(value);
                if(av>maxAbs)maxAbs=av;
                sum2+=av*av;
            }
            if(maxAbs>0.) {
                if(maxAbs>1e-150&&maxAbs<1e150)norms[coordinate]=std::sqrt(sum2);
                else {
                    double scaled=0.;
                    for(const auto value:jacobian[coordinate]){const double t=value/maxAbs;scaled+=t*t;}
                    norms[coordinate]=maxAbs*std::sqrt(scaled);
                }
            } else norms[coordinate]=0.;
            if(!std::isfinite(norms[coordinate]))return std::nullopt;
            if(norms[coordinate]==0)norms[coordinate]=1;
        }
        std::array<Shape,7> gram{},vectors{};
        double trace=0;
        for(unsigned i=0u;i<7u;++i) {
            vectors[i][i]=1;
            for(unsigned j=0u;j<7u;++j)gram[i][j]=inner(jacobian[i],jacobian[j])/(norms[i]*norms[j]);
            trace+=gram[i][i];
        }
        for(unsigned sweep=0u;sweep<64u;++sweep) {
            bool changed=false;
            for(unsigned aIdx=0u;aIdx<7u;++aIdx)for(unsigned bIdx=aIdx+1u;bIdx<7u;++bIdx) {
                const double off=gram[aIdx][bIdx];if(std::abs(off)<=32*epsilon*std::sqrt(std::abs(gram[aIdx][aIdx]*gram[bIdx][bIdx])))continue;
                const double tau=(gram[bIdx][bIdx]-gram[aIdx][aIdx])/(2*off);
                const double tangent=std::copysign(1.,tau)/(std::abs(tau)+std::hypot(1.,tau));
                const double cosine=1/std::sqrt(1+tangent*tangent),sine=tangent*cosine;
                const double aaG=gram[aIdx][aIdx],bbG=gram[bIdx][bIdx];
                gram[aIdx][aIdx]=aaG-tangent*off;gram[bIdx][bIdx]=bbG+tangent*off;gram[aIdx][bIdx]=gram[bIdx][aIdx]=0;
                for(unsigned k=0u;k<7u;++k)if(k!=aIdx&&k!=bIdx) {
                    const double ka=gram[k][aIdx],kb=gram[k][bIdx];
                    gram[k][aIdx]=gram[aIdx][k]=cosine*ka-sine*kb;
                    gram[k][bIdx]=gram[bIdx][k]=sine*ka+cosine*kb;
                }
                for(unsigned k=0u;k<7u;++k) {
                    const double ka=vectors[k][aIdx],kb=vectors[k][bIdx];
                    vectors[k][aIdx]=cosine*ka-sine*kb;vectors[k][bIdx]=sine*ka+cosine*kb;
                }
                changed=true;
            }
            if(!changed)break;
        }
        const double rankTolerance=128*epsilon*trace;
        std::array<double,6> values{};
        for(unsigned modeIdx=0u;modeIdx<7u;++modeIdx) {
            const double eigenvalue=gram[modeIdx][modeIdx];if(!std::isfinite(eigenvalue)||eigenvalue<-rankTolerance)return std::nullopt;
            for(unsigned epoch=0u;epoch<6u;++epoch) {
                V projection{};
                for(unsigned i=0u;i<7u;++i)projection=add(projection,scale(target[epoch][i],vectors[i][modeIdx]/norms[i]));
                const double magnitude=dot(projection,projection);
                if(eigenvalue<=rankTolerance) {if(magnitude!=0)return std::nullopt;}
                else values[epoch]+=variance*magnitude/eigenvalue;
            }
        }
        for(unsigned epoch=0u;epoch<6u;++epoch)if(epoch!=3u)for(unsigned i=0u;i<4u;++i)
            values[epoch]+=dot(target[epoch][i],target[epoch][i])*angularLattice*angularLattice/12;
        if(!std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x)&&x>=0;})||values[0]<=0)return std::nullopt;
        return Information{values[0],values[1],values[2],values[3],values[4],values[5]};
    }

    void buildInfoTargetFromRayPartialsV5(const RayPartialsV5& rp,std::array<std::array<V,7>,6>& target) const noexcept {
        target={};
        for(unsigned coord=0u;coord<4u;++coord) {
            const auto& rPlus=rp.endpointRays[2u*coord];
            const auto& rMinus=rp.endpointRays[2u*coord+1u];
            const double invSpan=1.0/rp.span[coord];
            target[0][coord]=scale(subtract(directionAt(rPlus,measured.measurementTimeS-measured.timeS),directionAt(rMinus,measured.measurementTimeS-measured.timeS)),invSpan);
            target[1][coord]=scale(subtract(photonAtState(rPlus,first-measured.timeS),photonAtState(rMinus,first-measured.timeS)),invSpan);
            target[2][coord]=scale(subtract(photonAtState(rPlus,last-measured.timeS),photonAtState(rMinus,last-measured.timeS)),invSpan);
            target[3][coord]=scale(subtract(rPlus.readDerivative,rMinus.readDerivative),invSpan);
            target[4][coord]=scale(subtract(directionAt(rPlus,first-measured.timeS),directionAt(rMinus,first-measured.timeS)),invSpan);
            target[5][coord]=scale(subtract(directionAt(rPlus,last-measured.timeS),directionAt(rMinus,last-measured.timeS)),invSpan);
        }
    }

    void trust(Selected& selected,Shape initial,unsigned branch) {
        LocalTimer timer(&profile,LocalProfile::Trust);profile.checkpoint("trust.begin",selected.fit.cost/variance);
        Shape current=squared(quantize(initial));std::vector<double> residual;
        auto local=solve(geometry(current),branch,&residual);if(!local)return;
        const double startCost=local->cost;
        const double effBound=diagnostic.residualBound+
            (diagnostic.nullResidual>400.0*diagnostic.residualBound?0.005*diagnostic.nullResidual:0.0);
        record(selected,geometry(current),branch,*local);
        const Shape lower{{-halfX,-halfY,-halfX,-halfY,0,0,low}};
        const Shape upper{{halfX,halfY,halfX,halfY,4*halfX*halfX,4*halfY*halfY,high}};
        const double minimumDamping=64*epsilon;double damping=1e-3;
        unsigned tinySteps=0;
        for(unsigned iteration=0;iteration<64;++iteration) {
            if(profile.enabled){++profile.iterations;if(iteration%8==0)profile.checkpoint("trust.progress",local->cost/variance);}
            std::array<std::vector<double>,7> jacobian;bool complete=true;
            bool ranParallelJac=false;
            static const bool checkAnalyticJac=[](){const char* e=std::getenv("FSIM_CHECK_ANALYTIC_JAC");return e&&e[0]=='1';}();
            std::array<std::vector<double>,7> analyticJacCheck;
            bool analyticJacOk=false;
            if(regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
               colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration) {
                analyticJacOk=evaluateAnalyticJacobianTrustV5(current,branch,lower,upper,*local,
                    checkAnalyticJac?analyticJacCheck:jacobian);
                if(analyticJacOk&&!checkAnalyticJac)ranParallelJac=true;
            }
            const unsigned jacMaxW=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()
                ?ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5):1u;
            const bool canUseFastJac=!ranParallelJac&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
                ((jacMaxW>=2u&&phasePoolV5.syncEnvironment())||
                 (jacMaxW==1u&&colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration));
            if(canUseFastJac) {
                std::array<Shape,14> slotShapes{};
                std::array<double,7> coordSpan{};
                bool canParallel=true;
                for(unsigned coordinate=0;coordinate<7;++coordinate) {
                    const double step=coordinate<4?p.pixelPitchRad/1024:coordinate<6?pixelArea/1024:cutStep/1024;
                    auto plus=current,minus=current;
                    plus[coordinate]=std::min(upper[coordinate],current[coordinate]+step);
                    minus[coordinate]=std::max(lower[coordinate],current[coordinate]-step);
                    coordSpan[coordinate]=plus[coordinate]-minus[coordinate];
                    if(!(coordSpan[coordinate]>0)){canParallel=false;break;}
                    const Shape gp=geometry(plus),gm=geometry(minus);
                    if(!valid(gp)||!valid(gm)||(gp[0]==gp[2]&&gp[1]==gp[3])||(gm[0]==gm[2]&&gm[1]==gm[3])){canParallel=false;break;}
                    if(coordinate<6&&(!path(gp,branch)||!path(gm,branch))){canParallel=false;break;}
                    slotShapes[2*coordinate]=gp;
                    slotShapes[2*coordinate+1]=gm;
                }
                if(canParallel) {
                    const double cutCur=current[6],cutP6=slotShapes[12][6],cutM6=slotShapes[13][6];
                    const Trajectory* curTraj=prepare(geometry(current),branch);
                    const Ground* gCur=curTraj?calibration(cutCur,false):nullptr;
                    const Ground* gP6=gCur?calibration(cutP6,false):nullptr;
                    const Ground* gM6=gP6?calibration(cutM6,false):nullptr;
                    if(gCur)ensureGroundRaw(gCur);
                    if(gP6)ensureGroundRaw(gP6);
                    if(gM6)ensureGroundRaw(gM6);
                    if(!curTraj||!gCur||!gP6||!gM6) {
                        complete=false;
                        ranParallelJac=true;
                    } else {
                        const bool curNearHorizon=curTraj->minimumLevel<=cutCur+0.002&&curTraj->maximumLevel>=cutCur-0.002;
                        const bool p6Crosses=curTraj->minimumLevel<cutP6&&curTraj->maximumLevel>=cutP6;
                        const bool m6Crosses=curTraj->minimumLevel<cutM6&&curTraj->maximumLevel>=cutM6;
                        bool fieldsOk=true;
                        if(curNearHorizon)fieldsOk=fieldsOk&&(groundField(cutCur)!=nullptr);
                        if(p6Crosses)fieldsOk=fieldsOk&&(groundField(cutP6)!=nullptr);
                        if(m6Crosses)fieldsOk=fieldsOk&&(groundField(cutM6)!=nullptr);
                        if(!fieldsOk) {
                            complete=false;
                            ranParallelJac=true;
                        } else {
                            const auto findFull=[&](double cut) -> const std::vector<double>* {
                                for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cut))return &e.field;
                                return nullptr;
                            };
                            const std::vector<double>* fullCur=curNearHorizon?findFull(cutCur):nullptr;
                            const std::vector<double>* fullP6=p6Crosses?findFull(cutP6):nullptr;
                            const std::vector<double>* fullM6=m6Crosses?findFull(cutM6):nullptr;
                            if(fullCur)(void)groundSubexposuresV5(cutCur,*fullCur);
                            if(fullP6)(void)groundSubexposuresV5(cutP6,*fullP6);
                            if(fullM6)(void)groundSubexposuresV5(cutM6,*fullM6);
                            const auto findSub=[&](double cut) -> const std::vector<double>* {
                                for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cut))return &e.subexposure;
                                return nullptr;
                            };
                            const std::vector<double>* subCur=fullCur?findSub(cutCur):nullptr;
                            const std::vector<double>* subP6=fullP6?findSub(cutP6):nullptr;
                            const std::vector<double>* subM6=fullM6?findSub(cutM6):nullptr;
                            std::shared_ptr<conic_moments_v4::Bank> bCur=fullCur?getOrCreatePhaseBankV5(cutCur):nullptr;
                            std::shared_ptr<conic_moments_v4::Bank> bP6=fullP6?getOrCreatePhaseBankV5(cutP6):nullptr;
                            std::shared_ptr<conic_moments_v4::Bank> bM6=fullM6?getOrCreatePhaseBankV5(cutM6):nullptr;
                            // Collect only the cold degree-3 columns touched by subexposures that
                            // actually straddle each cutoff so we never warm unused sky/ground columns.
                            struct WarmTask {const conic_moments_v4::Bank* bank;unsigned col;};
                            std::vector<WarmTask> warmTasks;
                            std::array<CachedPhaseBank*,3> warmEntries{};
                            std::array<std::pair<unsigned,unsigned>,3> warmRanges{};
                            unsigned warmEntryCount=0u;
                            const auto collectWarm=[&](double cut,const std::shared_ptr<conic_moments_v4::Bank>& bk,double padX,double wBox) {
                                if(!bk)return;
                                double minX=infinity,maxX=-infinity;
                                const double marginW=9*p.psfSigmaRad,hxW=.5*p.width*p.pixelPitchRad,hyW=.5*p.height*p.pixelPitchRad;
                                const double fLW=std::max(-1.55,-hxW-marginW),fRW=std::min(1.55,hxW+marginW);
                                const double fBW=std::max(-1.55,-hyW-marginW),fTW=std::min(1.55,hyW+marginW);
                                const bool hasSub=!curTraj->subexposureSource.empty();
                                for(std::size_t ti=0;ti<curTraj->x.size();++ti) {
                                    if(curTraj->levelMin[ti]>=cut+padX)continue;
                                    if(hasSub&&curTraj->levelMax[ti]<cut-padX&&
                                       curTraj->x[ti]-.5*wBox>=fLW&&curTraj->x[ti]+.5*wBox<=fRW&&
                                       curTraj->y[ti]-.5*curTraj->shape[5]>=fBW&&curTraj->y[ti]+.5*curTraj->shape[5]<=fTW)continue;
                                    if(curTraj->x[ti]<minX)minX=curTraj->x[ti];
                                    if(curTraj->x[ti]>maxX)maxX=curTraj->x[ti];
                                }
                                if(!(minX<=maxX))return;
                                CachedPhaseBank* entry=nullptr;
                                for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,cut)){entry=&item;break;}
                                const double rLeft=std::max(fLW,minX-padX-.5*wBox),rRight=std::min(fRW,maxX+padX+.5*wBox);
                                unsigned cBegin=p.width,cEnd=0;
                                for(unsigned col=0;col<p.width;++col) {
                                    const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                                    const double cL=std::max(rLeft,std::max(-1.55,px0-marginW));
                                    const double cR=std::min(rRight,std::min(1.55,px1+marginW));
                                    if(cR>cL) {
                                        if(col<cBegin)cBegin=col;
                                        cEnd=col+1;
                                        if(!entry||!entry->columnWarmed(col))warmTasks.push_back({bk.get(),col});
                                    }
                                }
                                if(entry&&cBegin<cEnd&&warmEntryCount<3u) {
                                    warmEntries[warmEntryCount]=entry;
                                    warmRanges[warmEntryCount]={cBegin,cEnd};
                                    ++warmEntryCount;
                                }
                            };
                            if(bCur)collectWarm(cutCur,bCur,2.0*p.pixelPitchRad/1024.0,curTraj->shape[4]+2.0*p.pixelPitchRad/1024.0);
                            if(bP6)collectWarm(cutP6,bP6,0.0,curTraj->shape[4]);
                            if(bM6)collectWarm(cutM6,bM6,0.0,curTraj->shape[4]);
                            std::array<std::vector<double>,14> slotReduced{};
                            std::array<bool,14> slotOk{};
                            std::array<bool,14> slotRefused{};
                            std::array<bool,14> slotFallback{};
                            std::array<JacSlotStats,14> slotStats{};
                            std::array<std::exception_ptr,maximumPhaseWorkersV5> slotErrors{};
                            const bool useBatchedJac=(colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration&&
                                (bCur!=nullptr||(!p6Crosses&&!m6Crosses)));
                            const unsigned jacWorkers=useBatchedJac?jacMaxW:std::min(jacMaxW,14u);
                            const auto tJac0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                            if(useBatchedJac) {
                                // Pass 1: warm cold bank columns + prepare 12 perturbed trajectories
                                // in phase-parallel so weightedRowMajor[ti] streams ONCE from L1D/L2.
                                std::array<bool,12> trajPrepOk{};
                                std::array<bool,12> trajPrepFb{};
                                std::atomic<std::size_t> nextWarm{0u};
                                const bool usePhaseBatchPrep=(sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics()&&
                                    p.width<=128u&&p.height<=128u);
                                if(usePhaseBatchPrep) {
                                    const std::size_t samplesPrep=static_cast<std::size_t>(count)*p.exposureSamples;
                                    const double sigmaPrep=p.psfSigmaRad;
                                    std::array<bool,12> prepActive{};
                                    std::array<bool,12> sameRayArr{};
                                    std::array<std::atomic<bool>,12> slotFail{};
                                    for(unsigned s=0u;s<12u;++s) {
                                        slotFail[s].store(false,std::memory_order_relaxed);
                                        const auto& q=slotShapes[s];
                                        const bool sameRay=curTraj&&
                                            exactScalar(q[0],curTraj->shape[0])&&exactScalar(q[1],curTraj->shape[1])&&
                                            exactScalar(q[2],curTraj->shape[2])&&exactScalar(q[3],curTraj->shape[3]);
                                        sameRayArr[s]=sameRay;
                                        if(sameRay) {
                                            if(curTraj->path.stationary){trajPrepFb[s]=true;continue;}
                                            jacTrajsV5[s].path=curTraj->path;
                                        } else {
                                            const auto ray=path(q,branch);
                                            if(!ray){trajPrepOk[s]=false;continue;}
                                            if(ray->stationary){trajPrepFb[s]=true;continue;}
                                            jacTrajsV5[s].path=*ray;
                                        }
                                        auto& tr=jacTrajsV5[s];
                                        tr.shape={{q[0],q[1],q[2],q[3],q[4],q[5]}};
                                        tr.minimumLevel=infinity;tr.maximumLevel=-infinity;
                                        tr.x.resize(samplesPrep);tr.y.resize(samplesPrep);
                                        tr.levelMin.resize(samplesPrep);tr.levelMax.resize(samplesPrep);
                                        tr.subexposureSource.resize(samplesPrep);
                                        tr.rawSource.resize(count);
                                        prepActive[s]=true;
                                        trajPrepOk[s]=true;
                                    }
                                    std::array<std::array<double,12>,maximumPhaseWorkersV5> wPrepMin{},wPrepMax{};
                                    for(unsigned w=0u;w<jacWorkers;++w) {
                                        wPrepMin[w].fill(infinity);
                                        wPrepMax[w].fill(-infinity);
                                    }
                                    const auto& quinticPrimTbl=gaussianPrimQuinticV5();
                                    const bool shareY89=(prepActive[8]&&prepActive[9]&&sameRayArr[8]&&sameRayArr[9]&&
                                        exactScalar(slotShapes[8][5],slotShapes[9][5]));
                                    const bool shareX1011=(prepActive[10]&&prepActive[11]&&sameRayArr[10]&&sameRayArr[11]&&
                                        exactScalar(slotShapes[10][4],slotShapes[11][4]));
                                    std::atomic<std::size_t> nextPrepSample{0u};
                                    const auto runPrep=[&](unsigned worker) noexcept {
                                        try {
                                            while(true) {
                                                const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                                                if(wi>=warmTasks.size())break;
                                                warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                                            }
                                            const double invSigmaPrep=1.0/sigmaPrep;
                                            const double pitchPrep=p.pixelPitchRad,invPitchPrep=1.0/pitchPrep;
                                            const auto fillAxis=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,double rMin,double rMax) noexcept {
                                                if(i0>i1)return;
                                                if(extent==0.0) {
                                                    const double invSqrt2Sigma=1.0/(std::sqrt(2.)*sigmaPrep);
                                                    bool hasPrev=false;double prevHi=0.0,prevErfc=0.0;
                                                    for(int idx=i0;idx<=i1;++idx) {
                                                        const unsigned u=static_cast<unsigned>(idx);
                                                        const double lo=(u-.5*dim)*pitchPrep,hi=lo+pitchPrep;
                                                        if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                                                        const double eLo=(hasPrev&&lo==prevHi)?prevErfc:std::erfc((centre-lo)*invSqrt2Sigma);
                                                        const double eHi=std::erfc((centre-hi)*invSqrt2Sigma);
                                                        hasPrev=true;prevHi=hi;prevErfc=eHi;
                                                        prob[u]=.5*(eHi-eLo);
                                                    }
                                                } else {
                                                    const double a=centre-.5*extent,b=centre+.5*extent;
                                                    const double invExtent=1.0/extent;
                                                    const bool hasFlat=(extent>19.0*sigmaPrep);
                                                    const double flatLo=a+9.5*sigmaPrep,flatHi=b-9.5*sigmaPrep;
                                                    const double flatProb=std::min(extent,pitchPrep)*invExtent;
                                                    const auto integratedCdf=[&](double edge) noexcept -> double {
                                                        const double za=(edge-a)*invSigmaPrep,zb=(edge-b)*invSigmaPrep;
                                                        return sigmaPrep*quinticPrimTbl.evalDiff(za,zb);
                                                    };
                                                    bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
                                                    for(int idx=i0;idx<=i1;++idx) {
                                                        const unsigned u=static_cast<unsigned>(idx);
                                                        const double lo=(u-.5*dim)*pitchPrep,hi=lo+pitchPrep;
                                                        if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                                                        if(hasFlat&&lo>=flatLo&&hi<=flatHi) {
                                                            prob[u]=flatProb;
                                                            hasPrev=false;
                                                            continue;
                                                        }
                                                        const double intLo=(hasPrev&&lo==prevHi)?prevInt:integratedCdf(lo);
                                                        const double intHi=integratedCdf(hi);
                                                        hasPrev=true;prevHi=hi;prevInt=intHi;
                                                        prob[u]=std::clamp(intHi-intLo,0.,std::min(b-a,hi-lo))*invExtent;
                                                    }
                                                }
                                            };
                                            alignas(32) double xProbBuf[12][128]{};
                                            alignas(32) double yProbBuf[12][128]{};
                                            auto& lMin=wPrepMin[worker];
                                            auto& lMax=wPrepMax[worker];
                                            while(true) {
                                                const std::size_t ti=nextPrepSample.fetch_add(1u,std::memory_order_relaxed);
                                                if(ti>=samplesPrep)break;
                                                const unsigned j=static_cast<unsigned>(ti/p.exposureSamples);
                                                const unsigned k=static_cast<unsigned>(ti%p.exposureSamples);
                                                const double relTime=measured.exposureStartTimeS+(j+.5)/(c.frequencyHz*count)+
                                                    p.integrationTimeS*((k+.5)/p.exposureSamples-.5)+.5*p.integrationTimeS/p.exposureSamples-measured.timeS;
                                                unsigned batchSlotIdx[12];
                                                const double* xPtrs[12];
                                                const double* yPtrs[12];
                                                int sCol0[12],sCol1[12],sRow0[12],sRow1[12];
                                                bool xAliased[12],yAliased[12];
                                                unsigned nAct=0u;
                                                unsigned uCol0=p.width,uCol1=0u,uRow0=p.height,uRow1=0u;
                                                bool y8Valid=false;int y8R0=0,y8R1=-1;
                                                bool x10Valid=false;int x10C0=0,x10C1=-1;
                                                for(unsigned s=0u;s<12u;++s) {
                                                    if(!prepActive[s]||slotFail[s].load(std::memory_order_relaxed))continue;
                                                    const auto& q=slotShapes[s];
                                                    auto& tr=jacTrajsV5[s];
                                                    double x=0.0,y=0.0;
                                                    if(sameRayArr[s]) {
                                                        x=curTraj->x[ti];y=curTraj->y[ti];
                                                    } else {
                                                        const auto dir=photonAtState(tr.path,relTime);
                                                        if(!(dir.x>0)){slotFail[s].store(true,std::memory_order_relaxed);continue;}
                                                        x=std::atan2(dir.y,dir.x);y=std::atan2(dir.z,dir.x);
                                                    }
                                                    tr.x[ti]=x;tr.y[ti]=y;
                                                    const auto levels=levelBounds(x,y,q[4],q[5]);
                                                    tr.levelMin[ti]=levels[0];tr.levelMax[ti]=levels[1];
                                                    if(levels[0]<lMin[s])lMin[s]=levels[0];
                                                    if(levels[1]>lMax[s])lMax[s]=levels[1];
                                                    const double xMin=x-.5*q[4]-9*sigmaPrep,xMax=x+.5*q[4]+9*sigmaPrep;
                                                    int col0=std::max(0,static_cast<int>(std::floor(xMin*invPitchPrep+.5*p.width))-1);
                                                    int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax*invPitchPrep+.5*p.width)));
                                                    const double yMin=y-.5*q[5]-9*sigmaPrep,yMax=y+.5*q[5]+9*sigmaPrep;
                                                    int row0=std::max(0,static_cast<int>(std::floor(yMin*invPitchPrep+.5*p.height))-1);
                                                    int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax*invPitchPrep+.5*p.height)));
                                                    if(!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1)) {
                                                        tr.subexposureSource[ti]=0.0;
                                                        continue;
                                                    }
                                                    const bool reuseX=(s==11u&&shareX1011&&x10Valid&&col0==x10C0&&col1==x10C1);
                                                    const bool reuseY=(s==9u&&shareY89&&y8Valid&&row0==y8R0&&row1==y8R1);
                                                    if(!reuseX)fillAxis(xProbBuf[s],col0,col1,p.width,x,q[4],xMin,xMax);
                                                    if(!reuseY)fillAxis(yProbBuf[s],row0,row1,p.height,y,q[5],yMin,yMax);
                                                    if(s==8u){y8Valid=true;y8R0=row0;y8R1=row1;}
                                                    if(s==10u){x10Valid=true;x10C0=col0;x10C1=col1;}
                                                    batchSlotIdx[nAct]=s;
                                                    xPtrs[nAct]=reuseX?xProbBuf[10]:xProbBuf[s];
                                                    yPtrs[nAct]=reuseY?yProbBuf[8]:yProbBuf[s];
                                                    sCol0[nAct]=col0;sCol1[nAct]=col1;sRow0[nAct]=row0;sRow1[nAct]=row1;
                                                    xAliased[nAct]=reuseX;yAliased[nAct]=reuseY;
                                                    ++nAct;
                                                    const unsigned uc0=static_cast<unsigned>(col0),uc1=static_cast<unsigned>(col1+1);
                                                    const unsigned ur0=static_cast<unsigned>(row0),ur1=static_cast<unsigned>(row1+1);
                                                    if(uc0<uCol0)uCol0=uc0;
                                                    if(uc1>uCol1)uCol1=uc1;
                                                    if(ur0<uRow0)uRow0=ur0;
                                                    if(ur1>uRow1)uRow1=ur1;
                                                }
                                                if(nAct>0u) {
                                                    double subVals[12]{};
                                                    if(!sourceWaveOpticsV5->addSampleRangeBatchFastV5(
                                                        xPtrs,yPtrs,nAct,uCol0,uCol1,uRow0,uRow1,ti,subVals)) {
                                                        for(unsigned ai=0u;ai<nAct;++ai)slotFail[batchSlotIdx[ai]].store(true,std::memory_order_relaxed);
                                                    } else {
                                                        for(unsigned ai=0u;ai<nAct;++ai) {
                                                            const unsigned s=batchSlotIdx[ai];
                                                            jacTrajsV5[s].subexposureSource[ti]=subVals[ai];
                                                        }
                                                    }
                                                    for(unsigned ai=0u;ai<nAct;++ai) {
                                                        const unsigned s=batchSlotIdx[ai];
                                                        if(!xAliased[ai])for(int ci=sCol0[ai];ci<=sCol1[ai];++ci)xProbBuf[s][static_cast<unsigned>(ci)]=0.0;
                                                        if(!yAliased[ai])for(int ri=sRow0[ai];ri<=sRow1[ai];++ri)yProbBuf[s][static_cast<unsigned>(ri)]=0.0;
                                                    }
                                                }
                                            }
                                        } catch(...) {
                                            slotErrors[worker]=std::current_exception();
                                        }
                                    };
                                    runPoolOrSerial(jacWorkers,runPrep);
                                    for(unsigned s=0u;s<12u;++s) {
                                        if(!prepActive[s])continue;
                                        if(slotFail[s].load(std::memory_order_relaxed)){trajPrepOk[s]=false;continue;}
                                        auto& tr=jacTrajsV5[s];
                                        for(unsigned w=0u;w<jacWorkers;++w) {
                                            if(wPrepMin[w][s]<tr.minimumLevel)tr.minimumLevel=wPrepMin[w][s];
                                            if(wPrepMax[w][s]>tr.maximumLevel)tr.maximumLevel=wPrepMax[w][s];
                                        }
                                        for(unsigned j=0u;j<count;++j) {
                                            double rawAcc=0.0;
                                            const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                                            for(unsigned k=0u;k<p.exposureSamples;++k)rawAcc+=tr.subexposureSource[baseTi+k];
                                            tr.rawSource[j]=rawAcc;
                                        }
                                        double previous=0.0;
                                        for(auto& val:tr.rawSource){previous+=alpha*(val-previous);val=previous;}
                                    }
                                } else {
                                    std::atomic<unsigned> nextTraj{0u};
                                    const auto runPrep=[&](unsigned worker) noexcept {
                                        try {
                                            while(true) {
                                                const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                                                if(wi>=warmTasks.size())break;
                                                warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                                            }
                                            while(true) {
                                                const unsigned s=nextTraj.fetch_add(1u,std::memory_order_relaxed);
                                                if(s>=12u)break;
                                                trajPrepOk[s]=prepareJacobianTrajectoryV5(slotShapes[s],branch,curTraj,jacTrajsV5[s],
                                                    trajPrepFb[s],profile.enabled?&slotStats[s].prepareUs:nullptr);
                                            }
                                        } catch(...) {
                                            slotErrors[worker]=std::current_exception();
                                        }
                                    };
                                    runPoolOrSerial(jacWorkers,runPrep);
                                }
                                const auto tJacAfterPrep=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                                if(usePhaseBatchPrep&&profile.enabled) {
                                    slotStats[0].prepareUs+=std::chrono::duration<double,std::micro>(tJacAfterPrep-tJac0).count();
                                }
                                for(unsigned i=0;i<warmEntryCount;++i)warmEntries[i]->markWarmedRange(warmRanges[i].first,warmRanges[i].second);
                                for(const auto& err:slotErrors)if(err)std::rethrow_exception(err);

                                std::array<const Trajectory*,14> trajPtr{};
                                std::array<unsigned,14> slotMode{}; // 0=allSky, 1=allPureGround, 2=straddles, 3=failed
                                std::array<bool,14> slotSourceRel{};
                                std::array<double,14> slotAreaScale{};
                                bool anyStraddle=false;
                                for(unsigned s=0;s<14u;++s) {
                                    if(s<12u) {
                                        if(trajPrepFb[s]){slotFallback[s]=true;slotMode[s]=3u;continue;}
                                        if(!trajPrepOk[s]){slotOk[s]=false;slotMode[s]=3u;continue;}
                                        trajPtr[s]=&jacTrajsV5[s];
                                    } else {
                                        trajPtr[s]=curTraj;
                                    }
                                    const auto& q=slotShapes[s];
                                    const auto* tr=trajPtr[s];
                                    const bool isP6=(s==12u),isM6=(s==13u);
                                    const Ground& g=isP6?*gP6:(isM6?*gM6:*gCur);
                                    const std::vector<double>* fl=isP6?fullP6:(isM6?fullM6:fullCur);
                                    const std::vector<double>* gs=isP6?subP6:(isM6?subM6:subCur);
                                    const conic_moments_v4::Bank* bk=isP6?bP6.get():(isM6?bM6.get():bCur.get());
                                    slotAreaScale[s]=(q[4]*q[5])/pixelArea;
                                    if(q[4]==0||q[5]==0||tr->minimumLevel>=q[6]) {
                                        jacSlotUV5[s]=g.raw;slotMode[s]=0u;slotSourceRel[s]=false;
                                    } else if(tr->maximumLevel<q[6]) {
                                        jacSlotUV5[s]=g.raw;slotMode[s]=1u;slotSourceRel[s]=true;
                                    } else if(!bk||!fl||!gs) {
                                        slotFallback[s]=true;slotMode[s]=3u;
                                    } else {
                                        jacSlotUV5[s].assign(count,0.0);slotMode[s]=2u;slotSourceRel[s]=false;
                                        anyStraddle=true;
                                    }
                                }
                                if(anyStraddle) {
                                    const double sigma=p.psfSigmaRad;
                                    const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
                                    const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
                                    const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
                                    const auto nativeForward=unit(forward),nativeUp=unit(up);
                                    auto nativeRight=unit(cross(nativeForward,nativeUp));
                                    if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
                                    const auto nativeVertical=unit(cross(nativeRight,nativeForward));
                                    const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
                                    const auto eligible=[&](const std::array<double,4>& region) noexcept {
                                        const double lE=std::max(fLeft,region[0]),rE=std::min(fRight,region[1]);
                                        const double bE=std::max(fBottom,region[2]),tE=std::min(fTop,region[3]);
                                        if(!(rE>lE)||!(tE>bE))return true;
                                        const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
                                        const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
                                        const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                                        return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
                                    };
                                    const double* subCurPtr=subCur?subCur->data():nullptr;
                                    const double* subP6Ptr=subP6?subP6->data():nullptr;
                                    const double* subM6Ptr=subM6?subM6->data():nullptr;
                                    const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
                                    if(jacSubPhaseValsV5.size()<14u*samples)jacSubPhaseValsV5.resize(14u*samples);
                                    std::array<std::array<JacSlotStats,14>,maximumPhaseWorkersV5> wStats{};
                                    std::array<bool,maximumPhaseWorkersV5> wRefused{};
                                    std::atomic<std::size_t> nextSample{0u};
                                    std::atomic<bool> stopEarly{false};
                                    const auto runPhases=[&](unsigned worker) noexcept {
                                        try {
                                            auto& ws=phaseWorkspacesV5[worker];
                                            auto& stArr=wStats[worker];
                                            const auto evalSingleSlotFallback=[&](unsigned s,std::size_t ti,const std::array<double,4>& region,
                                                const conic_moments_v4::ColumnWeightsView& colW,
                                                const conic_moments_v4::Bank* bk,const std::vector<double>* fl,const double* gsPtr,
                                                double& phaseVal) -> bool {
                                                auto& st=stArr[s];
                                                const double* occPtr=nullptr;
                                                std::optional<std::vector<double>> fbOcc;
                                                if(eligible(region)) {
                                                    const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                                                    double occDot=0.0,maxErr=0.0;
                                                    if(bk->evaluateFastContractV5(region,colW,occDot,maxErr)) {
                                                        if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                                        ++st.fields;st.maximumError=std::max(st.maximumError,maxErr);
                                                        phaseVal+=gsPtr[ti]-occDot;
                                                        return true;
                                                    }
                                                    const bool ok=bk->evaluateFastIntoV5(region,ws);
                                                    if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                                    if(ok&&ws.field.size()==pixels) {
                                                        ++st.fields;st.maximumError=std::max(st.maximumError,ws.maxError);
                                                        occPtr=ws.field.data();
                                                    }
                                                }
                                                if(!occPtr) {
                                                    ++st.fallbacks;
                                                    bool acc=false;
                                                    fbOcc=ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,slotShapes[s][6],region,[&](){return fl;},&acc);
                                                    if(acc)++st.accelerated;else ++st.native;
                                                    if(fbOcc)occPtr=fbOcc->data();
                                                }
                                                if(!occPtr){wRefused[worker]=true;stopEarly.store(true,std::memory_order_relaxed);return false;}
                                                const double* fullPtr=fl->data();
                                                if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                                                    const std::size_t bIdx=(*sparseOffsetV5Ptr)[ti],eIdx=(*sparseOffsetV5Ptr)[ti+1];
                                                    accumulateSparseDiffV5(phaseVal,fullPtr,occPtr,
                                                        sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                                                        bIdx,eIdx,pixelArea,invExposureV5);
                                                } else {
                                                    const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                                                    const double* solidPtr=optics.solidAngles.data();
                                                    for(std::size_t i=0;i<pixels;++i) {
                                                        const double fld=fullPtr[i]-occPtr[i];
                                                        if(fld==0.0)continue;
                                                        phaseVal+=fld*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                                                    }
                                                }
                                                return true;
                                            };
                                            std::array<unsigned,12> batchSlots{};
                                            std::array<std::array<double,4>,12> batchRegions{};
                                            std::array<double,12> batchDots{},batchErrs{};
                                            std::array<unsigned,2> extraSlots{};
                                            std::array<const conic_moments_v4::Bank*,2> extraBanks{};
                                            std::array<const std::vector<double>*,2> extraFulls{};
                                            std::array<const double*,2> extraSubs{};
                                            std::array<double,2> extraDots{},extraErrs{};
                                            std::array<bool,2> extraOk{};
                                            while(!stopEarly.load(std::memory_order_relaxed)) {
                                                const std::size_t ti=nextSample.fetch_add(1u,std::memory_order_relaxed);
                                                if(ti>=samples)break;
                                                std::array<double,14> tiVals{};
                                                const auto colW=colReticleV5Ptr->view(ti);
                                                unsigned nBatch=0u;
                                                for(unsigned s=0;s<12u;++s) {
                                                    if(slotMode[s]!=2u)continue;
                                                    const auto* tr=trajPtr[s];
                                                    const auto& q=slotShapes[s];
                                                    if(tr->levelMin[ti]>=cutCur){tiVals[s]=subCurPtr[ti];continue;}
                                                    if(tr->subexposureSource.size()==samples&&tr->levelMax[ti]<cutCur) {
                                                        const double xi=tr->x[ti],yi=tr->y[ti],hw=0.5*q[4],hh=0.5*q[5];
                                                        if(xi-hw>=fLeft&&xi+hw<=fRight&&yi-hh>=fBottom&&yi+hh<=fTop) {
                                                            tiVals[s]=subCurPtr[ti]-slotAreaScale[s]*tr->subexposureSource[ti];
                                                            continue;
                                                        }
                                                        const std::array<double,4> regClip{{xi-hw,xi+hw,yi-hh,yi+hh}};
                                                        double occDot=0.0;
                                                        if(contractPureGroundClippedV5(ti,regClip,fLeft,fRight,fBottom,fTop,occDot)) {
                                                            tiVals[s]=subCurPtr[ti]-occDot;
                                                            continue;
                                                        }
                                                    }
                                                    ++stArr[s].regions;++stArr[s].requests;
                                                    const std::array<double,4> region{{tr->x[ti]-0.5*q[4],tr->x[ti]+0.5*q[4],tr->y[ti]-0.5*q[5],tr->y[ti]+0.5*q[5]}};
                                                    if(bCur&&eligible(region)) {
                                                        batchSlots[nBatch]=s;
                                                        batchRegions[nBatch]=region;
                                                        ++nBatch;
                                                    } else {
                                                        if(!evalSingleSlotFallback(s,ti,region,colW,bCur.get(),fullCur,subCurPtr,tiVals[s]))break;
                                                    }
                                                }
                                                // Collect slots 12 (+dcut) and 13 (-dcut) on baseRegion to share
                                                // lower profiles, cut moments and lw cache with the primary batch.
                                                unsigned nExtra=0u;
                                                std::array<double,4> baseRegion{};
                                                for(unsigned s=12u;s<14u;++s) {
                                                    if(slotMode[s]!=2u||stopEarly.load(std::memory_order_relaxed))continue;
                                                    const auto* tr=trajPtr[s];
                                                    const auto& q=slotShapes[s];
                                                    const double cutS=q[6];
                                                    const double* gsPtr=(s==12u)?subP6Ptr:subM6Ptr;
                                                    if(tr->levelMin[ti]>=cutS){tiVals[s]=gsPtr[ti];continue;}
                                                    if(tr->subexposureSource.size()==samples&&tr->levelMax[ti]<cutS) {
                                                        const double xi=tr->x[ti],yi=tr->y[ti],hw=0.5*q[4],hh=0.5*q[5];
                                                        if(xi-hw>=fLeft&&xi+hw<=fRight&&yi-hh>=fBottom&&yi+hh<=fTop) {
                                                            tiVals[s]=gsPtr[ti]-slotAreaScale[s]*tr->subexposureSource[ti];
                                                            continue;
                                                        }
                                                        const std::array<double,4> regClip{{xi-hw,xi+hw,yi-hh,yi+hh}};
                                                        double occDot=0.0;
                                                        if(contractPureGroundClippedV5(ti,regClip,fLeft,fRight,fBottom,fTop,occDot)) {
                                                            tiVals[s]=gsPtr[ti]-occDot;
                                                            continue;
                                                        }
                                                    }
                                                    ++stArr[s].regions;++stArr[s].requests;
                                                    const std::array<double,4> region{{tr->x[ti]-0.5*q[4],tr->x[ti]+0.5*q[4],tr->y[ti]-0.5*q[5],tr->y[ti]+0.5*q[5]}};
                                                    const conic_moments_v4::Bank* bk=(s==12u)?bP6.get():bM6.get();
                                                    const std::vector<double>* fl=(s==12u)?fullP6:fullM6;
                                                    if(bCur&&bk&&eligible(region)) {
                                                        baseRegion=region;
                                                        extraSlots[nExtra]=s;
                                                        extraBanks[nExtra]=bk;
                                                        extraFulls[nExtra]=fl;
                                                        extraSubs[nExtra]=gsPtr;
                                                        ++nExtra;
                                                    } else {
                                                        if(!evalSingleSlotFallback(s,ti,region,colW,bk,fl,gsPtr,tiVals[s]))break;
                                                    }
                                                }
                                                if((nBatch>0u||nExtra>0u)&&!stopEarly.load(std::memory_order_relaxed)) {
                                                    const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                                                    const bool ok=(nExtra>0u)
                                                        ?bCur->evaluateFastContractBatchPlusBanksV5(
                                                            batchRegions.data(),nBatch,baseRegion,
                                                            extraBanks.data(),nExtra,colW,
                                                            batchDots.data(),batchErrs.data(),
                                                            extraDots.data(),extraErrs.data(),extraOk.data())
                                                        :bCur->evaluateFastContractBatchV5(
                                                            batchRegions.data(),nBatch,colW,batchDots.data(),batchErrs.data());
                                                    if(ok) {
                                                        unsigned okCount=nBatch;
                                                        for(unsigned ei=0u;ei<nExtra;++ei)if(extraOk[ei])++okCount;
                                                        const double dtUs=(profile.enabled&&okCount>0u)
                                                            ?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count()/static_cast<double>(okCount):0.0;
                                                        for(unsigned bi=0u;bi<nBatch;++bi) {
                                                            const unsigned s=batchSlots[bi];
                                                            tiVals[s]=subCurPtr[ti]-batchDots[bi];
                                                            ++stArr[s].fields;
                                                            stArr[s].maximumError=std::max(stArr[s].maximumError,batchErrs[bi]);
                                                            if(profile.enabled)stArr[s].renderUs+=dtUs;
                                                        }
                                                        for(unsigned ei=0u;ei<nExtra;++ei) {
                                                            const unsigned s=extraSlots[ei];
                                                            if(extraOk[ei]) {
                                                                tiVals[s]=extraSubs[ei][ti]-extraDots[ei];
                                                                ++stArr[s].fields;
                                                                stArr[s].maximumError=std::max(stArr[s].maximumError,extraErrs[ei]);
                                                                if(profile.enabled)stArr[s].renderUs+=dtUs;
                                                            } else {
                                                                if(!evalSingleSlotFallback(s,ti,baseRegion,colW,extraBanks[ei],extraFulls[ei],extraSubs[ei],tiVals[s]))break;
                                                            }
                                                        }
                                                    } else {
                                                        for(unsigned bi=0u;bi<nBatch;++bi) {
                                                            const unsigned s=batchSlots[bi];
                                                            if(!evalSingleSlotFallback(s,ti,batchRegions[bi],colW,bCur.get(),fullCur,subCurPtr,tiVals[s]))break;
                                                        }
                                                        for(unsigned ei=0u;ei<nExtra;++ei) {
                                                            if(stopEarly.load(std::memory_order_relaxed))break;
                                                            const unsigned s=extraSlots[ei];
                                                            if(!evalSingleSlotFallback(s,ti,baseRegion,colW,extraBanks[ei],extraFulls[ei],extraSubs[ei],tiVals[s]))break;
                                                        }
                                                    }
                                                }
                                                for(unsigned s=0u;s<14u;++s)if(slotMode[s]==2u)jacSubPhaseValsV5[s*samples+ti]=tiVals[s];
                                            }
                                        } catch(...) {
                                            slotErrors[worker]=std::current_exception();
                                        }
                                    };
                                    runPoolOrSerial(jacWorkers,runPhases);
                                    for(const auto& err:slotErrors)if(err)std::rethrow_exception(err);
                                    for(unsigned s=0u;s<14u;++s) {
                                        if(slotMode[s]!=2u)continue;
                                        const double* subSrc=jacSubPhaseValsV5.data()+s*samples;
                                        for(unsigned j=0u;j<count;++j) {
                                            double sum=0.0;
                                            const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                                            for(unsigned k=0u;k<p.exposureSamples;++k)sum+=subSrc[baseTi+k];
                                            jacSlotUV5[s][j]=sum;
                                        }
                                    }
                                    bool anyWRefused=false;
                                    for(unsigned w=0;w<jacWorkers;++w) {
                                        if(wRefused[w])anyWRefused=true;
                                        for(unsigned s=0;s<14u;++s) {
                                            slotStats[s].regions+=wStats[w][s].regions;
                                            slotStats[s].requests+=wStats[w][s].requests;
                                            slotStats[s].fields+=wStats[w][s].fields;
                                            slotStats[s].fallbacks+=wStats[w][s].fallbacks;
                                            slotStats[s].accelerated+=wStats[w][s].accelerated;
                                            slotStats[s].native+=wStats[w][s].native;
                                            slotStats[s].renderUs+=wStats[w][s].renderUs;
                                            slotStats[s].maximumError=std::max(slotStats[s].maximumError,wStats[w][s].maximumError);
                                        }
                                    }
                                    if(anyWRefused) {
                                        for(unsigned s=0;s<14u;++s)if(slotMode[s]==2u){slotRefused[s]=true;slotMode[s]=3u;}
                                    }
                                }
                                // Finalize IIR filter, nuisance projection & 2x2 linear fit for all 14 slots.
                                const double stdDev=std::sqrt(variance);
                                std::vector<double> vTmp;
                                for(unsigned s=0;s<14u;++s) {
                                    if(slotMode[s]==3u)continue;
                                    auto& uVec=jacSlotUV5[s];
                                    if(slotMode[s]==2u) {
                                        double previous=0.0;
                                        for(auto& val:uVec){previous+=alpha*(val-previous);val=previous;}
                                    }
                                    vTmp=trajPtr[s]->rawSource;
                                    project(uVec,optics.nuisance);project(vTmp,optics.nuisance);
                                    const double uu2=inner(uVec,uVec),uv=inner(uVec,vTmp),vv=inner(vTmp,vTmp),determinant=uu2*vv-uv*uv;
                                    if(!(uu2>0)||!(vv>0)||!(determinant>128*epsilon*uu2*vv)){slotOk[s]=false;continue;}
                                    const double yu=inner(data,uVec),yv=inner(data,vTmp),b=(yu*vv-yv*uv)/determinant,d=(yv*uu2-yu*uv)/determinant;
                                    const double sourceAmp=d+(slotSourceRel[s]?slotAreaScale[s]*b:0.);
                                    double cost=0.0;
                                    slotReduced[s].resize(count);
                                    for(unsigned j=0;j<count;++j) {
                                        const double r=data[j]-b*uVec[j]-d*vTmp[j];cost+=r*r;
                                        slotReduced[s][j]=r/stdDev;
                                    }
                                    slotOk[s]=std::isfinite(cost)&&std::isfinite(b)&&std::isfinite(sourceAmp);
                                }
                            } else {
                                static constexpr std::array<unsigned,14> slotOrder{{12,13,0,1,2,3,4,5,6,7,8,9,10,11}};
                                std::atomic<std::size_t> nextWarm{0u};
                                std::atomic<unsigned> nextSlot{0u};
                                const auto runJac=[&](unsigned worker) noexcept {
                                    try {
                                        while(true) {
                                            const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                                            if(wi>=warmTasks.size())break;
                                            warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                                        }
                                        auto& ws=phaseWorkspacesV5[worker];
                                        auto& scratch=jacScratchV5[worker];
                                        while(true) {
                                            const unsigned orderIdx=nextSlot.fetch_add(1u,std::memory_order_relaxed);
                                            if(orderIdx>=14u)break;
                                            const unsigned s=slotOrder[orderIdx];
                                            const bool isP6=(s==12u),isM6=(s==13u);
                                            const Ground& g=isP6?*gP6:(isM6?*gM6:*gCur);
                                            const std::vector<double>* fl=isP6?fullP6:(isM6?fullM6:fullCur);
                                            const std::vector<double>* gs=isP6?subP6:(isM6?subM6:subCur);
                                            const conic_moments_v4::Bank* bk=isP6?bP6.get():(isM6?bM6.get():bCur.get());
                                            slotOk[s]=evaluateJacobianSlotV5(slotShapes[s],branch,curTraj,isP6||isM6,g,fl,gs,bk,ws,scratch,
                                                slotReduced[s],slotRefused[s],slotFallback[s],slotStats[s]);
                                        }
                                    } catch(...) {
                                        slotErrors[worker]=std::current_exception();
                                    }
                                };
                                runPoolOrSerial(jacWorkers,runJac);
                                for(unsigned i=0;i<warmEntryCount;++i)warmEntries[i]->markWarmedRange(warmRanges[i].first,warmRanges[i].second);
                                for(const auto& err:slotErrors)if(err)std::rethrow_exception(err);
                            }
                            const double jacWallUs=profile.enabled?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tJac0).count():0.0;
                            bool anyFallback=false,anyRefused=false,allOk=true;
                            for(unsigned s=0;s<14u;++s) {
                                if(slotFallback[s])anyFallback=true;
                                if(slotRefused[s])anyRefused=true;
                                if(!slotOk[s])allOk=false;
                            }
                            if(!anyFallback) {
                                ranParallelJac=true;
                                for(unsigned s=0;s<14u;++s) {
                                    ++diagnostic.basisEvaluations;
                                    diagnostic.regionalFields+=slotStats[s].regions;
                                    if(profile.enabled) {
                                        profile.conicRequests+=slotStats[s].requests;
                                        profile.conicFields+=slotStats[s].fields;
                                        profile.conicFallbacks+=slotStats[s].fallbacks;
                                        profile.parallelFields+=slotStats[s].regions;
                                        profile.conicRenderUs+=slotStats[s].renderUs;
                                        profile.regionalAccelerated+=slotStats[s].accelerated;
                                        profile.regionalNative+=slotStats[s].native;
                                        profile.conicMaximumError=std::max(profile.conicMaximumError,slotStats[s].maximumError);
                                    }
                                }
                                if(profile.enabled) {
                                    profile.calls[LocalProfile::BasisWork]+=14u;
                                    profile.micros[LocalProfile::BasisWork]+=jacWallUs;
                                    profile.micros[LocalProfile::Regional]+=jacWallUs;
                                    ++profile.parallelBatches;
                                    profile.parallelWorkersPeak=std::max<std::size_t>(profile.parallelWorkersPeak,jacWorkers);
                                }
                                if(anyRefused){diagnostic.refusal=22;complete=false;}
                                else if(!allOk){complete=false;}
                                else {
                                    for(unsigned coordinate=0;coordinate<7;++coordinate) {
                                        jacobian[coordinate].resize(count);
                                        const auto& a=slotReduced[2*coordinate];
                                        const auto& b=slotReduced[2*coordinate+1];
                                        const double span=coordSpan[coordinate];
                                        for(unsigned j=0;j<count;++j)jacobian[coordinate][j]=(a[j]-b[j])/span;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if(!ranParallelJac) {
                for(unsigned coordinate=0;coordinate<7;++coordinate) {
                    const double step=coordinate<4?p.pixelPitchRad/1024:coordinate<6?pixelArea/1024:cutStep/1024;
                    auto plus=current,minus=current;plus[coordinate]=std::min(upper[coordinate],current[coordinate]+step);
                    minus[coordinate]=std::max(lower[coordinate],current[coordinate]-step);
                    std::vector<double> a,b;
                    if(!(plus[coordinate]>minus[coordinate])||!solve(geometry(plus),branch,&a)||!solve(geometry(minus),branch,&b)) {complete=false;break;}
                    jacobian[coordinate].resize(count);
                    for(unsigned j=0;j<count;++j)jacobian[coordinate][j]=(a[j]-b[j])/(plus[coordinate]-minus[coordinate]);
                }
            }
            if(!complete)break;
            if(checkAnalyticJac&&analyticJacOk) {
                static std::atomic<unsigned> printed{0u};
                if(printed.fetch_add(1u,std::memory_order_relaxed)<16u) {
                    double rel[7]{};
                    for(unsigned cIdx=0u;cIdx<7u;++cIdx) {
                        double err2=0.0,ref2=0.0;
                        for(unsigned j=0u;j<count;++j) {
                            const double d=analyticJacCheck[cIdx][j]-jacobian[cIdx][j];
                            err2+=d*d;ref2+=jacobian[cIdx][j]*jacobian[cIdx][j];
                        }
                        rel[cIdx]=ref2>0.0?std::sqrt(err2/ref2):std::sqrt(err2);
                    }
                    std::fprintf(stderr,"ANALYTIC_JAC_CHECK iter=%u rel=[%.2e, %.2e, %.2e, %.2e, %.2e, %.2e, %.2e]\n",
                        iteration,rel[0],rel[1],rel[2],rel[3],rel[4],rel[5],rel[6]);
                    std::fflush(stderr);
                }
            }
            Shape lowerStep{},upperStep{};
            for(unsigned i=0;i<7;++i){lowerStep[i]=lower[i]-current[i];upperStep[i]=upper[i]-current[i];}
            bool accepted=false;
            double lastRelGain=1.0;
            for(unsigned trial=0;trial<12;++trial) {
                if(profile.enabled)++profile.trials;
                Shape delta{};if(!boxStep(jacobian,residual,lowerStep,upperStep,damping,delta,&profile))break;
                auto candidate=current;for(unsigned i=0;i<7;++i)candidate[i]=std::clamp(current[i]+delta[i],lower[i],upper[i]);
                candidate=squared(quantize(geometry(candidate)));if(exactCoordinates(candidate,current))break;
                std::vector<double> candidateResidual;
                const Shape candGeom=geometry(candidate);
                const auto fit=solve(candGeom,branch,&candidateResidual);
                if(fit)record(selected,geometry(candidate),branch,*fit);
                if(fit&&fit->cost<local->cost) {
                    const double gain=local->cost-fit->cost;
                    const double relGain=gain/std::max(local->cost,variance);
                    lastRelGain=relGain;
                    const double resNorm=fit->cost/variance;
                    const double tol=(resNorm>25.0*diagnostic.residualBound)?5e-3:((resNorm>10.0*diagnostic.residualBound)?1e-3:(resNorm>2.0*diagnostic.residualBound?1e-4:1e-7));
                    tinySteps=(relGain<tol)?(tinySteps+1u):0u;
                    double predicted=0;
                    for(unsigned j=0;j<count;++j) {
                        double value=residual[j];for(unsigned i=0;i<7;++i)value+=jacobian[i][j]*(candidate[i]-current[i]);predicted+=value*value;
                    }
                    const double reduction=inner(residual,residual)-predicted;
                    const double ratio=reduction>0?(local->cost-fit->cost)/(variance*reduction):0;
                    if(ratio>.75)damping=std::max(minimumDamping,damping/3);
                    else if(ratio<.25)damping=std::min(1/minimumDamping,damping*2);
                    current=candidate;local=fit;residual=std::move(candidateResidual);accepted=true;break;
                }
                damping=std::min(1/minimumDamping,damping*10);
            }
            const double curResNorm=local->cost/variance;
            const unsigned maxTiny=(curResNorm>10.0*diagnostic.residualBound)?2u:3u;
            const bool extremeClose=diagnostic.nullResidual>400.0*diagnostic.residualBound;
            const bool hopelessStart=
                (extremeClose&&iteration>=4u&&curResNorm>12.0*effBound&&lastRelGain<0.25)||
                (extremeClose&&iteration>=6u&&curResNorm>5.0*effBound)||
                (iteration>=6u&&curResNorm>20.0*effBound&&local->cost>0.20*startCost)||
                (iteration>=9u&&curResNorm>4.0*effBound)||
                (iteration>=15u&&curResNorm>25.0*diagnostic.residualBound);
            if(!accepted||diagnostic.refusal==21||tinySteps>=maxTiny||hopelessStart)break;
        }
    }
    Selected optimize() {
        profile.checkpoint("optimizer.begin");
        Selected selected;
        std::vector<std::pair<Shape,unsigned>> seenStarts;
        seenStarts.reserve(24);
        const auto continuation=[&](const Shape& initial,unsigned branch) {
            const Shape key=squared(quantize(initial));
            for(const auto& prev:seenStarts) {
                if(prev.second==branch&&exactCoordinates(prev.first,key))return;
            }
            seenStarts.push_back({key,branch});
            Selected local;trust(local,initial,branch);
            if(!std::isfinite(local.fit.cost))return;
            localModes.push_back(local);
            if(local.fit.cost<branchBest[branch].fit.cost)branchBest[branch]=local;
            record(selected,local.shape,branch,local.fit);
        };
        double x=0,y=0,width=2*p.pixelPitchRad,height=2*p.pixelPitchRad,proposalCut=nullCutoff;
        const auto& previous=measured.horizonDiagnostic;
        if(previous.fitAvailable&&std::all_of(previous.shape.begin(),previous.shape.end(),[](double v){return std::isfinite(v);})) {
            x=previous.shape[0];y=previous.shape[1];width=previous.shape[2];height=previous.shape[3];proposalCut=previous.shape[4];
        } else if(std::isfinite(measured.compactFitResidual)&&measured.compactFitSnr>0) {
            x=measured.fittedCentreXRad;y=measured.fittedCentreYRad;width=measured.fittedWidthRad;height=measured.fittedHeightRad;
        }
        // Retain the measured static solution as an INDEPENDENT continuation;
        // a different proposal's larger initial correlation must not suppress
        // its own convergent moving-source basin.
        const double effectiveResidualBound=diagnostic.residualBound+
            (diagnostic.nullResidual>400.0*diagnostic.residualBound?0.005*diagnostic.nullResidual:0.0);
        const auto explainedWithinBound=[&]() {
            return std::isfinite(selected.fit.cost)&&selected.fit.cost/variance<=effectiveResidualBound&&
                physical(selected.shape,selected.branch,selected.fit);
        };
        if(proposalCut>=low&&proposalCut<=high) {
            continuation({{x,y,x,y,width,height,proposalCut}},0);
            if(diagnostic.refusal==21)return selected;
            if(!alternateBranchPossible()&&explainedWithinBound())return selected;
        }
        // If a causal measured prior from the previous frame is available and the
        // static proposal did not already explain the measurement, try the primary
        // causal prior basin before the 10-start cold sweep so continuous tracking
        // avoids redundant cold starts while retaining full branch/mode admission.
        if(priorStart&&!explainedWithinBound()) {
            continuation(*priorStart,0);
            if(diagnostic.refusal==21)return selected;
            if(!alternateBranchPossible()&&explainedWithinBound())return selected;
        }
        const bool extremeCloseRange=diagnostic.nullResidual>400.0*diagnostic.residualBound;
        std::vector<double> starts;
        if(priorStart&&explainedWithinBound()) {
            starts.push_back((*priorStart)[6]);
        } else {
            const std::size_t maxStarts=extremeCloseRange?2u:5u;
            if(proposalCut>=low&&proposalCut<=high)starts.push_back(proposalCut);
            if(std::find(starts.begin(),starts.end(),nullCutoff)==starts.end())starts.push_back(nullCutoff);
            for(const auto& minimum:nullMinima) {
                if(starts.size()>=maxStarts)break;
                if(std::find(starts.begin(),starts.end(),minimum.cutoff)==starts.end())starts.push_back(minimum.cutoff);
            }
        }
        // Source-only proposal vectors depend on geometry/branch, never on
        // the background cutoff. Retain each exact phase vector once across
        // the at most 5 cutoff starts, preserving the original ranking order.
        struct RankSource {Shape shape;std::vector<double> projected;double norm2;};
        std::array<std::optional<std::vector<RankSource>>,2> rankBanks;
        for(std::size_t startIdx=0;startIdx<starts.size();++startIdx) {
            const double cutoff=starts[startIdx];
            const auto* ground=calibration(cutoff);if(!ground)break;
            auto residual=data;for(unsigned j=0;j<count;++j)residual[j]-=ground->amplitude*ground->wave[j];
            for(unsigned branch=0;branch<2;++branch) {
                if(branch==0&&selected.branch==0&&explainedWithinBound())continue;
                if(branch==1&&!alternateBranchPossible())continue;
                if(branch==1&&extremeCloseRange&&startIdx>0u&&
                   (!std::isfinite(selected.fit.cost)||selected.fit.cost/variance>15.0*effectiveResidualBound))continue;
                double best=-infinity;std::optional<Shape> initial;
                if(!rankBanks[branch]) {
                    rankBanks[branch].emplace();auto& bank=*rankBanks[branch];
                    std::vector<Shape> proposals;
                    proposals.reserve(branch==1?104:100);
                    // Exact original source-only proposal order and geometry.
                    for(const bool centred:{false,true})for(const bool compact:{false,true})
                    for(const double span:{0.,1.,2.,4.,8.,16.,32.})for(unsigned axis=0;axis<(span==0?1u:4u);++axis) {
                        const double cx=centred?0:x,cy=centred?0:y;
                        const double dx=axis<2?(axis==0?1:-1)*.5*span*p.pixelPitchRad:0;
                        const double dy=axis>=2?(axis==2?1:-1)*.5*span*p.pixelPitchRad:0;
                        proposals.push_back(quantize({{cx-dx,cy-dy,cx+dx,cy+dy,compact?2*p.pixelPitchRad:width,compact?2*p.pixelPitchRad:height,cutoff}}));
                    }
                    if(branch==1)for(const auto& q:fastProposals(cutoff,width,height))proposals.push_back(q);
                    // Deduplicate identical (q[0..5], branch) proposals across centred/compact quadrants
                    // and compute unique source waveforms concurrently in one parallel batch (0-ULP exact).
                    std::vector<Shape> uniqueShapes;
                    std::vector<std::size_t> proposalToUnique(proposals.size());
                    std::unordered_map<TrajKey,std::size_t,TrajKeyHash> seenKeys;
                    seenKeys.reserve(proposals.size()*2);
                    for(std::size_t idx=0;idx<proposals.size();++idx) {
                        const auto& q=proposals[idx];
                        const std::array<double,6> k6{{q[0],q[1],q[2],q[3],q[4],q[5]}};
                        const auto tk=makeTrajKeyV5(k6,branch);
                        const auto [it,inserted]=seenKeys.emplace(tk,uniqueShapes.size());
                        if(inserted)uniqueShapes.push_back(q);
                        proposalToUnique[idx]=it->second;
                    }
                    struct UniqueEval {bool ok=false;std::vector<double> projected;double norm2=0;};
                    std::vector<UniqueEval> uniqueResults(uniqueShapes.size());
                    const bool nearestArith=certifiedArithmeticV2();
                    const bool useFastSum=sourceWaveOpticsV5&&sourceWaveOpticsV5->eligibleOptics()&&nearestArith;
                    const double sigma=p.psfSigmaRad;
                    const auto evalUnique=[&](std::size_t uIdx,double* xProb,double* yProb) {
                        const auto& q=uniqueShapes[uIdx];
                        const auto ray=path(q,branch);if(!ray)return;
                        std::vector<double> raw;
                        if(ray->stationary) {
                            const auto direction=photonAtState(*ray,0.0);if(!(direction.x>0))return;
                            raw=optics.staticSourceRaw({{q[0],q[1],q[4],q[5]}});
                        } else {
                            raw.assign(count,0.0);
                            const bool useQuinticRank=regionalOperator==RegionalOperator::ConicFastV5&&nearestArith;
                            const auto& quinticRankTbl=gaussianPrimQuinticV5();
                            const auto gaussianPrimBitExact=[&](double z) noexcept -> double {
                                if(useQuinticRank)return quinticRankTbl.eval(z);
                                if(nearestArith){if(z>=9.5)return z;if(z<=-38.5)return 0.0;}
                                return z*.5*std::erfc(-z/std::sqrt(2.))+std::exp(-.5*z*z)/std::sqrt(2.*3.14159265358979323846);
                            };
                            const auto fillAxisProb=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,double rMin,double rMax) {
                                if(i0>i1)return;
                                if(extent==0.0) {
                                    const double invSqrt2Sigma=1.0/(std::sqrt(2.)*sigma);
                                    bool hasPrev=false;double prevHi=0.0,prevErfc=0.0;
                                    for(int i=i0;i<=i1;++i) {
                                        const unsigned u=static_cast<unsigned>(i);
                                        const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                                        if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                                        const double eLo=(hasPrev&&lo==prevHi)?prevErfc:std::erfc((centre-lo)*invSqrt2Sigma);
                                        const double eHi=std::erfc((centre-hi)*invSqrt2Sigma);
                                        hasPrev=true;prevHi=hi;prevErfc=eHi;
                                        prob[u]=.5*(eHi-eLo);
                                    }
                                } else {
                                    const double a=centre-.5*extent,b=centre+.5*extent;
                                    const auto integratedCdf=[&](double edge) noexcept -> double {
                                        const double za=(edge-a)/sigma,zb=(edge-b)/sigma;
                                        if(useQuinticRank)return sigma*quinticRankTbl.evalDiff(za,zb);
                                        if(nearestArith&&za>=9.5&&zb<=-9.5)return sigma*za;
                                        return sigma*(gaussianPrimBitExact(za)-gaussianPrimBitExact(zb));
                                    };
                                    bool hasPrev=false;double prevHi=0.0,prevInt=0.0;
                                    for(int i=i0;i<=i1;++i) {
                                        const unsigned u=static_cast<unsigned>(i);
                                        const double lo=(u-.5*dim)*p.pixelPitchRad,hi=lo+p.pixelPitchRad;
                                        if(lo>rMax||hi<rMin){hasPrev=false;continue;}
                                        const double intLo=(hasPrev&&lo==prevHi)?prevInt:integratedCdf(lo);
                                        const double intHi=integratedCdf(hi);
                                        hasPrev=true;prevHi=hi;prevInt=intHi;
                                        prob[u]=std::clamp(intHi-intLo,0.,std::min(b-a,hi-lo))/extent;
                                    }
                                }
                            };
                            for(unsigned j=0;j<count;++j) {
                                double rawAcc=0.0;
                                for(unsigned k=0;k<p.exposureSamples;++k) {
                                    const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                                    const double time=measured.exposureStartTimeS+(j+.5)/(c.frequencyHz*count)+
                                        p.integrationTimeS*((k+.5)/p.exposureSamples-.5)+.5*p.integrationTimeS/p.exposureSamples;
                                    const auto direction=photonAtState(*ray,time-measured.timeS);if(!(direction.x>0))return;
                                    const double rx=std::atan2(direction.y,direction.x),ry=std::atan2(direction.z,direction.x);
                                    const double xMin=rx-.5*q[4]-9*sigma,xMax=rx+.5*q[4]+9*sigma;
                                    int col0=std::max(0,static_cast<int>(std::floor(xMin/p.pixelPitchRad+.5*p.width))-1);
                                    int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax/p.pixelPitchRad+.5*p.width)));
                                    const double yMin=ry-.5*q[5]-9*sigma,yMax=ry+.5*q[5]+9*sigma;
                                    int row0=std::max(0,static_cast<int>(std::floor(yMin/p.pixelPitchRad+.5*p.height))-1);
                                    int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax/p.pixelPitchRad+.5*p.height)));
                                    if(sourceWaveOpticsV5&&!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1))continue;
                                    fillAxisProb(xProb,col0,col1,p.width,rx,q[4],xMin,xMax);
                                    fillAxisProb(yProb,row0,row1,p.height,ry,q[5],yMin,yMax);
                                    const bool sparseV5=col0<=col1&&row0<=row1&&sourceWaveOpticsV5&&(useQuinticRank&&useFastSum
                                        ?sourceWaveOpticsV5->addSampleRangeFastV5(rawAcc,xProb,yProb,
                                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                                            ti,nullptr)
                                        :sourceWaveOpticsV5->addSampleRange(rawAcc,xProb,yProb,
                                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                                            ti,nullptr,useFastSum));
                                    if(!sparseV5) {
                                        for(int rowI=row0;rowI<=row1;++rowI) {
                                            const unsigned row=static_cast<unsigned>(rowI);
                                            const double yv=yProb[row];if(yv==0.0)continue;
                                            for(int colI=col0;colI<=col1;++colI) {
                                                const unsigned col=static_cast<unsigned>(colI);
                                                const double xv=xProb[col];if(xv==0.0)continue;
                                                const auto index=static_cast<std::size_t>(row)*p.width+col;
                                                const double tw=optics.timeWeights[ti*pixels+index];if(tw==0.0)continue;
                                                rawAcc+=(yv*xv*optics.solidAngles[index]/pixelArea)*tw/p.exposureSamples;
                                            }
                                        }
                                    }
                                    for(int colI=col0;colI<=col1;++colI)xProb[static_cast<unsigned>(colI)]=0.0;
                                    for(int rowI=row0;rowI<=row1;++rowI)yProb[static_cast<unsigned>(rowI)]=0.0;
                                }
                                raw[j]=rawAcc;
                            }
                            raw=filter(std::move(raw),alpha);
                        }
                        project(raw,optics.nuisance);
                        const double norm2=inner(raw,raw);if(!(norm2>128*epsilon))return;
                        uniqueResults[uIdx]={true,std::move(raw),norm2};
                    };
                    const auto tRank0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                    const bool canPhaseBatchRank=!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&
                        useFastSum&&p.width<=128u&&p.height<=128u;
                    if(canPhaseBatchRank) {
                        struct RankDynJob {std::size_t uIdx=0;RayPath ray{};};
                        std::vector<RankDynJob> dynRank;
                        dynRank.reserve(uniqueShapes.size());
                        for(std::size_t u=0u;u<uniqueShapes.size();++u) {
                            const auto& q=uniqueShapes[u];
                            const auto ray=path(q,branch);if(!ray)continue;
                            if(ray->stationary) {
                                const auto direction=photonAtState(*ray,0.0);if(!(direction.x>0))continue;
                                auto raw=optics.staticSourceRaw({{q[0],q[1],q[4],q[5]}});
                                project(raw,optics.nuisance);
                                const double norm2=inner(raw,raw);
                                if(norm2>128*epsilon)uniqueResults[u]={true,std::move(raw),norm2};
                            } else {
                                dynRank.push_back({u,*ray});
                            }
                        }
                        if(!dynRank.empty()) {
                            const double invSigmaR=1.0/sigma,pitchR=p.pixelPitchRad,invPitchR=1.0/pitchR;
                            const auto& quinticRTbl=gaussianPrimQuinticV5();
                            const unsigned effMaxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
                            const unsigned workers=(effMaxW>=2u&&phasePoolV5.syncEnvironment())
                                ?std::min(effMaxW,count):1u;
                            constexpr std::size_t kRChunk=12u;
                            // Reorder dynRank so proposals sharing identical (q[0..3]) rays sit adjacent
                            // inside the same chunk and reuse photonAtState + fastAtanV5.
                            std::stable_sort(dynRank.begin(),dynRank.end(),[&](const RankDynJob& a,const RankDynJob& b) {
                                const auto& qa=uniqueShapes[a.uIdx];
                                const auto& qb=uniqueShapes[b.uIdx];
                                for(unsigned i=0u;i<4u;++i){if(qa[i]!=qb[i])return qa[i]<qb[i];}
                                return false;
                            });
                            const std::size_t nDynR=dynRank.size();
                            std::vector<std::size_t> rayRepR(nDynR,0u);
                            for(std::size_t d=0u;d<nDynR;++d) {
                                rayRepR[d]=d;
                                if(d>0u) {
                                    const auto& qp=uniqueShapes[dynRank[d-1u].uIdx];
                                    const auto& qc=uniqueShapes[dynRank[d].uIdx];
                                    if(exactScalar(qp[0],qc[0])&&exactScalar(qp[1],qc[1])&&
                                       exactScalar(qp[2],qc[2])&&exactScalar(qp[3],qc[3]))
                                        rayRepR[d]=rayRepR[d-1u];
                                }
                            }
                            std::vector<double> dynRaw(nDynR*count,0.0);
                            std::vector<std::atomic<unsigned char>> dFailR(nDynR);
                            for(std::size_t d=0u;d<nDynR;++d)dFailR[d].store(0u,std::memory_order_relaxed);
                            std::atomic<unsigned> nextJ{0u};
                            const double invFreqCntR=1.0/(c.frequencyHz*static_cast<double>(count));
                            const double invExpR=1.0/static_cast<double>(p.exposureSamples);
                            const double halfSubDtR=0.5*p.integrationTimeS*invExpR;
                            // Phase-outer parallel sweep: ONE barrier, L1/L2-resident phaseBaseWm[j] + P2D flat collapse + sparse delta!
                            const auto runRPhases=[&](unsigned) noexcept {
                                const auto fillAxisR=[&](double* prob,int i0,int i1,unsigned dim,double centre,double extent,
                                    double /*rMin*/,double /*rMax*/,unsigned& outFc0,unsigned& outFc1,double& outFlatV) noexcept {
                                    outFc0=dim;outFc1=0u;outFlatV=0.0;
                                    if(i0>i1)return;
                                    const double stepZ=pitchR*invSigmaR;
                                    const double startEdge=(static_cast<double>(i0)-0.5*dim)*pitchR;
                                    if(extent==0.0) {
                                        double z=(startEdge-centre)*invSigmaR;
                                        double prevCdf=quinticRTbl.evalCdf(z);
                                        for(int idx=i0;idx<=i1;++idx) {
                                            z+=stepZ;
                                            const double cHi=quinticRTbl.evalCdf(z);
                                            prob[static_cast<unsigned>(idx)]=cHi>prevCdf?(cHi-prevCdf):0.0;
                                            prevCdf=cHi;
                                        }
                                    } else {
                                        const double a=centre-.5*extent,b=centre+.5*extent;
                                        const double invExt=1.0/extent;
                                        const double maxSpan=std::min(extent,pitchR);
                                        const double scaleS=sigma*invExt;
                                        const double flatProb=maxSpan*invExt;
                                        outFlatV=flatProb;
                                        double za=(startEdge-a)*invSigmaR;
                                        double zb=(startEdge-b)*invSigmaR;
                                        double prevInt=quinticRTbl.evalDiff(za,zb);
                                        for(int idx=i0;idx<=i1;++idx) {
                                            const unsigned u=static_cast<unsigned>(idx);
                                            const double zaHi=za+stepZ,zbHi=zb+stepZ;
                                            if(za>=9.5&&zbHi<=-9.5) {
                                                prob[u]=flatProb;
                                                prevInt=zaHi;
                                                if(u<outFc0)outFc0=u;
                                                outFc1=u+1u;
                                            } else {
                                                const double intHi=quinticRTbl.evalDiff(zaHi,zbHi);
                                                const double diff=(intHi-prevInt)*scaleS;
                                                prob[u]=diff<=0.0?0.0:(diff>=flatProb?flatProb:diff);
                                                prevInt=intHi;
                                            }
                                            za=zaHi;zb=zbHi;
                                        }
                                    }
                                };
                                alignas(32) double xPBuf[kRChunk][128]{};
                                alignas(32) double yPBuf[kRChunk][128]{};
                                while(true) {
                                    const unsigned jStart=nextJ.fetch_add(8u,std::memory_order_relaxed);
                                    if(jStart>=count)break;
                                    const unsigned jEnd=std::min(count,jStart+8u);
                                    for(unsigned j=jStart;j<jEnd;++j) {
                                        const bool usePhaseFast=sourceWaveOpticsV5->hasPhaseDeltaFast(j);
                                        const double jBaseTime=measured.exposureStartTimeS+(static_cast<double>(j)+0.5)*invFreqCntR+halfSubDtR-measured.timeS;
                                        for(std::size_t cBegin=0u;cBegin<nDynR;cBegin+=kRChunk) {
                                            const std::size_t cLen=std::min(kRChunk,nDynR-cBegin);
                                            double phaseAcc[kRChunk]{};
                                            for(unsigned ek=0u;ek<p.exposureSamples;++ek) {
                                                const std::size_t ti=static_cast<std::size_t>(j)*p.exposureSamples+ek;
                                                const double relTime=jBaseTime+p.integrationTimeS*((static_cast<double>(ek)+0.5)*invExpR-0.5);
                                                unsigned batchK[kRChunk];
                                                const double* xPtrs[kRChunk];
                                                const double* yPtrs[kRChunk];
                                                int sCol0[kRChunk],sCol1[kRChunk],sRow0[kRChunk],sRow1[kRChunk];
                                                unsigned nAct=0u;
                                                unsigned uCol0=p.width,uCol1=0u,uRow0=p.height,uRow1=0u;
                                                double cachedRx[kRChunk]{},cachedRy[kRChunk]{};
                                                unsigned char cachedRayOk[kRChunk]{};
                                                for(std::size_t k=0u;k<cLen;++k) {
                                                    const std::size_t d=cBegin+k;
                                                    if(dFailR[d].load(std::memory_order_relaxed))continue;
                                                    const auto& job=dynRank[d];
                                                    const auto& q=uniqueShapes[job.uIdx];
                                                    double rx=0.0,ry=0.0;
                                                    if(rayRepR[d]>=cBegin&&rayRepR[d]<d) {
                                                        const std::size_t rk=rayRepR[d]-cBegin;
                                                        if(!cachedRayOk[rk]){dFailR[d].store(1u,std::memory_order_relaxed);continue;}
                                                        rx=cachedRx[rk];ry=cachedRy[rk];
                                                    } else {
                                                        const auto dir=photonAtState(job.ray,relTime);
                                                        if(!(dir.x>0)){cachedRayOk[k]=0u;dFailR[d].store(1u,std::memory_order_relaxed);continue;}
                                                        const double invDx=1.0/dir.x;
                                                        rx=fastAtanV5(dir.y*invDx);ry=fastAtanV5(dir.z*invDx);
                                                        cachedRx[k]=rx;cachedRy[k]=ry;cachedRayOk[k]=1u;
                                                    }
                                                    const double xMin=rx-.5*q[4]-9*sigma,xMax=rx+.5*q[4]+9*sigma;
                                                    int col0=std::max(0,static_cast<int>(std::floor(xMin*invPitchR+.5*p.width))-1);
                                                    int col1=std::min(static_cast<int>(p.width)-1,static_cast<int>(std::ceil(xMax*invPitchR+.5*p.width)));
                                                    const double yMin=ry-.5*q[5]-9*sigma,yMax=ry+.5*q[5]+9*sigma;
                                                    int row0=std::max(0,static_cast<int>(std::floor(yMin*invPitchR+.5*p.height))-1);
                                                    int row1=std::min(static_cast<int>(p.height)-1,static_cast<int>(std::ceil(yMax*invPitchR+.5*p.height)));
                                                    if(!sourceWaveOpticsV5->intersectActiveBounds(ti,col0,col1,row0,row1))continue;
                                                    unsigned fc0=0u,fc1=0u,fr0=0u,fr1=0u;
                                                    double flatX=0.0,flatY=0.0;
                                                    fillAxisR(xPBuf[k],col0,col1,p.width,rx,q[4],xMin,xMax,fc0,fc1,flatX);
                                                    fillAxisR(yPBuf[k],row0,row1,p.height,ry,q[5],yMin,yMax,fr0,fr1,flatY);
                                                    if(usePhaseFast&&((fc1>fc0+6u)&&(fr1>fr0+4u))) {
                                                        double subV=0.0;
                                                        if(!sourceWaveOpticsV5->evalPhaseSubFastV5(j,ek,xPBuf[k],yPBuf[k],
                                                            static_cast<unsigned>(col0),static_cast<unsigned>(col1+1),
                                                            static_cast<unsigned>(row0),static_cast<unsigned>(row1+1),
                                                            fc0,fc1,flatX,fr0,fr1,flatY,subV)) {
                                                            dFailR[d].store(1u,std::memory_order_relaxed);
                                                        } else {
                                                            phaseAcc[k]+=subV;
                                                        }
                                                        for(int ci=col0;ci<=col1;++ci)xPBuf[k][static_cast<unsigned>(ci)]=0.0;
                                                        for(int ri=row0;ri<=row1;++ri)yPBuf[k][static_cast<unsigned>(ri)]=0.0;
                                                        continue;
                                                    }
                                                    batchK[nAct]=static_cast<unsigned>(k);
                                                    xPtrs[nAct]=xPBuf[k];yPtrs[nAct]=yPBuf[k];
                                                    sCol0[nAct]=col0;sCol1[nAct]=col1;sRow0[nAct]=row0;sRow1[nAct]=row1;
                                                    ++nAct;
                                                    const unsigned uc0=static_cast<unsigned>(col0),uc1=static_cast<unsigned>(col1+1);
                                                    const unsigned ur0=static_cast<unsigned>(row0),ur1=static_cast<unsigned>(row1+1);
                                                    if(uc0<uCol0)uCol0=uc0;
                                                    if(uc1>uCol1)uCol1=uc1;
                                                    if(ur0<uRow0)uRow0=ur0;
                                                    if(ur1>uRow1)uRow1=ur1;
                                                }
                                                if(nAct>0u) {
                                                    double subVals[kRChunk]{};
                                                    if(!sourceWaveOpticsV5->addSampleRangeBatchFastV5(xPtrs,yPtrs,nAct,uCol0,uCol1,uRow0,uRow1,ti,subVals,sCol0,sCol1)) {
                                                        for(unsigned ai=0u;ai<nAct;++ai)dFailR[cBegin+batchK[ai]].store(1u,std::memory_order_relaxed);
                                                    } else {
                                                        for(unsigned ai=0u;ai<nAct;++ai)phaseAcc[batchK[ai]]+=subVals[ai];
                                                    }
                                                    for(unsigned ai=0u;ai<nAct;++ai) {
                                                        const unsigned k=batchK[ai];
                                                        for(int ci=sCol0[ai];ci<=sCol1[ai];++ci)xPBuf[k][static_cast<unsigned>(ci)]=0.0;
                                                        for(int ri=sRow0[ai];ri<=sRow1[ai];++ri)yPBuf[k][static_cast<unsigned>(ri)]=0.0;
                                                    }
                                                }
                                            }
                                            for(std::size_t k=0u;k<cLen;++k)dynRaw[(cBegin+k)*count+j]=phaseAcc[k];
                                        }
                                    }
                                }
                            };
                            runPoolOrSerial(workers,runRPhases);
                            for(std::size_t d=0u;d<nDynR;++d) {
                                if(dFailR[d].load(std::memory_order_relaxed))continue;
                                const double* src=dynRaw.data()+d*count;
                                std::vector<double> raw(count,0.0);
                                double prev=0.0;
                                for(unsigned j=0u;j<count;++j) {
                                    prev+=alpha*(src[j]-prev);
                                    raw[j]=prev;
                                }
                                project(raw,optics.nuisance);
                                const double norm2=inner(raw,raw);
                                if(norm2>128*epsilon)uniqueResults[dynRank[d].uIdx]={true,std::move(raw),norm2};
                            }
                        }
                    } else {
                        const unsigned rankWorkers=regionalOperator==RegionalOperator::ConicFastV5&&nearestArith
                            ?std::min(ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5),static_cast<unsigned>(uniqueShapes.size())):1u;
                        if(rankWorkers>=2&&phasePoolV5.syncEnvironment()) {
                            std::atomic<std::size_t> nextU{0};
                            const auto rankWork=[&](unsigned) noexcept {
                                if(p.width<=128u&&p.height<=128u) {
                                    std::array<double,128> xP{},yP{};
                                    while(true){const auto u=nextU.fetch_add(1,std::memory_order_relaxed);if(u>=uniqueShapes.size())break;evalUnique(u,xP.data(),yP.data());}
                                } else {
                                    std::vector<double> xP(p.width,0.0),yP(p.height,0.0);
                                    while(true){const auto u=nextU.fetch_add(1,std::memory_order_relaxed);if(u>=uniqueShapes.size())break;evalUnique(u,xP.data(),yP.data());}
                                }
                            };
                            phasePoolV5.run(rankWorkers,rankWork);
                        } else {
                            std::vector<double> xP(p.width,0.0),yP(p.height,0.0);
                            for(std::size_t u=0;u<uniqueShapes.size();++u)evalUnique(u,xP.data(),yP.data());
                        }
                    }
                    if(profile.enabled) {
                        profile.calls[LocalProfile::Prepare]+=uniqueShapes.size();
                        profile.micros[LocalProfile::Prepare]+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tRank0).count();
                    }
                    bank.reserve(proposals.size());
                    for(std::size_t idx=0;idx<proposals.size();++idx) {
                        const auto& res=uniqueResults[proposalToUnique[idx]];
                        if(res.ok)bank.push_back({proposals[idx],res.projected,res.norm2});
                    }
                }
                for(const auto& proposal:*rankBanks[branch]) {
                    auto q=proposal.shape;q[6]=cutoff;q=quantize(q);
                    const double correlation=inner(residual,proposal.projected),score=correlation*correlation/proposal.norm2;
                    if(score>best){best=score;initial=q;}
                }
                if(initial)continuation(*initial,branch);else searchUnresolved=true;
                if(diagnostic.refusal==21)return selected;
            }
            if(explainedWithinBound())break;
        }
        // Run every original cold-start continuation first. Only a remaining
        // failed residual can request independent causal measured-history
        // continuations; physical budgets, null updates, 7D curvature, finite
        // mirrors, domain/profile screens and admission remain unchanged below.
        if(priorStart&&(!std::isfinite(selected.fit.cost)||selected.fit.cost/variance>effectiveResidualBound)&&
           !(extremeCloseRange&&std::isfinite(selected.fit.cost)&&selected.fit.cost/variance>5.0*effectiveResidualBound)) {
            std::vector<double> priorCutoffs{(*priorStart)[6]};
            if(!exactScalar(nullCutoff,(*priorStart)[6]))priorCutoffs.push_back(nullCutoff);
            std::vector<std::array<double,2>> priorExtents{{(*priorStart)[4],(*priorStart)[5]}};
            const bool allowSwapExtents=!extremeCloseRange
                ? (std::max((*priorStart)[4],(*priorStart)[5])<=0.40*std::min(2*halfX,2*halfY)||
                   (std::isfinite(selected.fit.cost)&&selected.fit.cost/variance<=15.0*effectiveResidualBound))
                : (std::isfinite(selected.fit.cost)&&selected.fit.cost/variance<=4.0*effectiveResidualBound);
            if(allowSwapExtents&&(*priorStart)[4]!=(*priorStart)[5]) {
                if((*priorStart)[5]<=2*halfX&&(*priorStart)[4]<=2*halfY)
                    priorExtents.push_back({(*priorStart)[5],(*priorStart)[4]});
                const double side=std::max((*priorStart)[4],(*priorStart)[5]);
                if(side<=2*halfX&&side<=2*halfY)priorExtents.push_back({side,side});
            }
            for(const double cutoff:priorCutoffs) {
                for(const auto& extent:priorExtents) {
                    auto initial=*priorStart;
                    initial[4]=extent[0];initial[5]=extent[1];initial[6]=cutoff;
                    continuation(initial,0);
                    if(diagnostic.refusal==21)return selected;
                    if(std::isfinite(selected.fit.cost)&&selected.fit.cost/variance<=effectiveResidualBound)break;
                }
                if(std::isfinite(selected.fit.cost)&&selected.fit.cost/variance<=effectiveResidualBound)break;
            }
        }
        return selected;
    }
    bool evaluateInfoSlotV5(const Shape& shape,const Trajectory& traj,const Ground& ground,const Fit& fit,
        const std::vector<double>* fullPtrVec,const std::vector<double>* groundSubVec,
        const conic_moments_v4::Bank* bankPtr,conic_moments_v4::FieldWorkspace& workspace,
        JacWorkerScratch& scratch,std::vector<double>& outPred,bool& outRefused,bool& outNeedFallback,JacSlotStats& stats) const {
        if(traj.path.stationary){outNeedFallback=true;return false;}
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        const double sigma=p.psfSigmaRad;
        const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
        const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
        const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
        const std::vector<double>* p0Vec=nullptr;
        bool sourceRelativeGround=false;
        if(shape[4]==0||shape[5]==0||traj.minimumLevel>=shape[6]) {
            p0Vec=&ground.wave;
        } else if(traj.maximumLevel<shape[6]) {
            p0Vec=&ground.wave;
            sourceRelativeGround=true;
        } else {
            if(!bankPtr||!fullPtrVec||!groundSubVec){outNeedFallback=true;return false;}
            const auto& full=*fullPtrVec;
            const auto& groundSub=*groundSubVec;
            const auto nativeForward=unit(forward),nativeUp=unit(up);
            auto nativeRight=unit(cross(nativeForward,nativeUp));
            if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
            const auto nativeVertical=unit(cross(nativeRight,nativeForward));
            const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
            const auto eligible=[&](const std::array<double,4>& region) {
                const double leftE=std::max(fLeft,region[0]),rightE=std::min(fRight,region[1]);
                const double bottomE=std::max(fBottom,region[2]),topE=std::min(fTop,region[3]);
                if(!(rightE>leftE)||!(topE>bottomE))return true;
                const double maxTx=std::max(std::abs(std::tan(leftE)),std::abs(std::tan(rightE)));
                const double maxTy=std::max(std::abs(std::tan(bottomE)),std::abs(std::tan(topE)));
                const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
            };
            const double areaScale=(shape[4]*shape[5])/pixelArea;
            const double* groundSubPtr=groundSub.data();
            const double* subSourcePtr=traj.subexposureSource.size()==samples?traj.subexposureSource.data():nullptr;
            const double* fullPtr=full.data();
            auto& u=scratch.u;
            u.assign(count,0.0);
            for(unsigned j=0;j<count;++j) {
                double value=0.0;
                for(unsigned k=0;k<p.exposureSamples;++k) {
                    const auto ti=static_cast<std::size_t>(j)*p.exposureSamples+k;
                    if(traj.levelMin[ti]>=shape[6]){value+=groundSubPtr[ti];continue;}
                    if(subSourcePtr&&traj.levelMax[ti]<shape[6]) {
                        if(traj.x[ti]-.5*shape[4]>=fLeft&&traj.x[ti]+.5*shape[4]<=fRight&&
                           traj.y[ti]-.5*shape[5]>=fBottom&&traj.y[ti]+.5*shape[5]<=fTop) {
                            value+=groundSubPtr[ti]-areaScale*subSourcePtr[ti];
                            continue;
                        }
                        const std::array<double,4> regionClip{{traj.x[ti]-.5*shape[4],traj.x[ti]+.5*shape[4],traj.y[ti]-.5*shape[5],traj.y[ti]+.5*shape[5]}};
                        double occDot=0.0;
                        if(contractPureGroundClippedV5(ti,regionClip,fLeft,fRight,fBottom,fTop,occDot)) {
                            value+=groundSubPtr[ti]-occDot;
                            continue;
                        }
                    }
                    ++stats.regions;++stats.requests;
                    const double* occultedPtr=nullptr;
                    std::optional<std::vector<double>> fallbackOcculted;
                    const std::array<double,4> region{{traj.x[ti]-.5*shape[4],traj.x[ti]+.5*shape[4],traj.y[ti]-.5*shape[5],traj.y[ti]+.5*shape[5]}};
                    if(eligible(region)) {
                        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                        if(colReticleV5Ptr&&colReticleV5Ptr->ready) {
                            double occDot=0.0,maxErr=0.0;
                            if(bankPtr->evaluateFastContractV5(region,colReticleV5Ptr->view(ti),occDot,maxErr)) {
                                if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                ++stats.fields;stats.maximumError=std::max(stats.maximumError,maxErr);
                                value+=groundSubPtr[ti]-occDot;
                                continue;
                            }
                        }
                        const bool hasPre=ti<traj.precomputedRegions.size()&&traj.precomputedRegions[ti].valid;
                        const bool ok=hasPre
                            ?bankPtr->evaluateFastPreparedIntoV5(traj.precomputedRegions[ti],workspace)
                            :bankPtr->evaluateFastIntoV5(region,workspace);
                        if(profile.enabled)stats.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                        if(ok&&workspace.field.size()==pixels) {
                            ++stats.fields;stats.maximumError=std::max(stats.maximumError,workspace.maxError);
                            occultedPtr=workspace.field.data();
                        }
                    }
                    if(!occultedPtr) {
                        ++stats.fallbacks;
                        bool accelerated=false;
                        fallbackOcculted=exactCalibration
                            ?ThermalReticleReceiverV1::unitGroundFieldMemoV2(p,forward,up,shape[6],region,[&](){return &full;},&accelerated)
                            :ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,shape[6],region,[&](){return &full;},&accelerated);
                        if(accelerated)++stats.accelerated;else ++stats.native;
                        if(fallbackOcculted)occultedPtr=fallbackOcculted->data();
                    }
                    if(!occultedPtr){outRefused=true;return false;}
                    if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                        const std::size_t beginIdx=(*sparseOffsetV5Ptr)[ti],endIdx=(*sparseOffsetV5Ptr)[ti+1];
                        accumulateSparseDiffV5(value,fullPtr,occultedPtr,
                            sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                            beginIdx,endIdx,pixelArea,invExposureV5);
                    } else {
                        const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                        const double* solidPtr=optics.solidAngles.data();
                        for(std::size_t i=0;i<pixels;++i) {
                            const double field=fullPtr[i]-occultedPtr[i];
                            if(field==0.0)continue;
                            value+=field*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                        }
                    }
                }
                u[j]=value;
            }
            {
                double previous=0.0;
                for(auto& val:u){previous+=alpha*(val-previous);val=previous;}
            }
            project(u,optics.nuisance);
            p0Vec=&u;
        }
        const double d=effectiveSource(shape,sourceRelativeGround,fit);
        outPred.resize(count);
        const double* p0=p0Vec->data();
        const double* p1=traj.projectedSource.data();
        double* dst=outPred.data();
        for(unsigned j=0;j<count;++j)dst[j]=fit.background*p0[j]+d*p1[j];
        return true;
    }

    std::optional<Information> finalizeInformationFromPreds(
        const Shape& q,unsigned branch,const std::vector<double>& baseProj0,const std::vector<double>& baseProj1,
        const std::array<Shape,14>& slotShapes,const std::array<double,7>& coordDivisor,
        const std::array<const Trajectory*,14>& slotTrajs,const std::array<std::vector<double>,14>& slotPreds) {
        std::array<std::vector<double>,2> amplitude{{baseProj0,baseProj1}};
        for(unsigned colIdx=0;colIdx<2;++colIdx) {
            auto& column=amplitude[colIdx];
            if(colIdx==1) {
                for(unsigned pass=0;pass<2;++pass) {
                    const double a=inner(column,amplitude[0]);
                    for(unsigned j=0;j<count;++j)column[j]-=a*amplitude[0][j];
                }
            }
            const double length=std::sqrt(inner(column,column));if(!(length>128*epsilon))return std::nullopt;
            for(auto& value:column)value/=length;
        }
        std::array<std::vector<double>,7> jacobian;Shape norms{};
        std::array<std::array<V,7>,6> target{};
        for(unsigned coordinate=0;coordinate<7;++coordinate) {
            const auto& gp=slotShapes[2*coordinate];
            const auto& gm=slotShapes[2*coordinate+1];
            const double divisor=coordDivisor[coordinate];
            if(!(divisor>0))return std::nullopt;
            const double* aPtr=slotPreds[2*coordinate].data();
            const double* bPtr=slotPreds[2*coordinate+1].data();
            jacobian[coordinate].resize(count);
            for(unsigned j=0;j<count;++j)jacobian[coordinate][j]=(aPtr[j]-bPtr[j])/divisor;
            for(unsigned pass=0;pass<2;++pass)for(const auto& column:amplitude) {
                const double coefficient=inner(jacobian[coordinate],column);
                for(unsigned j=0;j<count;++j)jacobian[coordinate][j]-=coefficient*column[j];
            }
            double sum2=0.,maxAbs=0.;
            for(const auto value:jacobian[coordinate]) {
                const double av=std::abs(value);
                if(av>maxAbs)maxAbs=av;
                sum2+=av*av;
            }
            if(maxAbs>0.) {
                if(maxAbs>1e-150&&maxAbs<1e150)norms[coordinate]=std::sqrt(sum2);
                else {
                    double scaled=0.;
                    for(const auto value:jacobian[coordinate]){const double t=value/maxAbs;scaled+=t*t;}
                    norms[coordinate]=maxAbs*std::sqrt(scaled);
                }
            } else norms[coordinate]=0.;
            if(!std::isfinite(norms[coordinate]))return std::nullopt;
            if(norms[coordinate]==0)norms[coordinate]=1;
            if(coordinate<4) {
                const Trajectory* tp=slotTrajs[2*coordinate];
                const Trajectory* tm=slotTrajs[2*coordinate+1];
                std::optional<RayPath> rpOpt,rmOpt;
                const RayPath* rp=tp?&tp->path:((rpOpt=path(gp,branch))?&*rpOpt:nullptr);
                const RayPath* rm=tm?&tm->path:((rmOpt=path(gm,branch))?&*rmOpt:nullptr);
                if(!rp||!rm)return std::nullopt;
                target[0][coordinate]=scale(subtract(directionAt(*rp,measured.measurementTimeS-measured.timeS),directionAt(*rm,measured.measurementTimeS-measured.timeS)),1/divisor);
                target[1][coordinate]=scale(subtract(photonAtState(*rp,first-measured.timeS),photonAtState(*rm,first-measured.timeS)),1/divisor);
                target[2][coordinate]=scale(subtract(photonAtState(*rp,last-measured.timeS),photonAtState(*rm,last-measured.timeS)),1/divisor);
                target[3][coordinate]=scale(subtract(rp->readDerivative,rm->readDerivative),1/divisor);
                target[4][coordinate]=scale(subtract(directionAt(*rp,first-measured.timeS),directionAt(*rm,first-measured.timeS)),1/divisor);
                target[5][coordinate]=scale(subtract(directionAt(*rp,last-measured.timeS),directionAt(*rm,last-measured.timeS)),1/divisor);
            }
        }
        (void)q;
        std::array<Shape,7> gram{},vectors{};
        double trace=0;
        for(unsigned i=0;i<7;++i) {
            vectors[i][i]=1;
            for(unsigned j=0;j<7;++j)gram[i][j]=inner(jacobian[i],jacobian[j])/(norms[i]*norms[j]);
            trace+=gram[i][i];
        }
        for(unsigned sweep=0;sweep<64;++sweep) {
            bool changed=false;
            for(unsigned a=0;a<7;++a)for(unsigned b=a+1;b<7;++b) {
                const double off=gram[a][b];if(std::abs(off)<=32*epsilon*std::sqrt(std::abs(gram[a][a]*gram[b][b])))continue;
                const double tau=(gram[b][b]-gram[a][a])/(2*off);
                const double tangent=std::copysign(1.,tau)/(std::abs(tau)+std::hypot(1.,tau));
                const double cosine=1/std::sqrt(1+tangent*tangent),sine=tangent*cosine;
                const double aa=gram[a][a],bb=gram[b][b];gram[a][a]=aa-tangent*off;gram[b][b]=bb+tangent*off;gram[a][b]=gram[b][a]=0;
                for(unsigned k=0;k<7;++k)if(k!=a&&k!=b) {
                    const double ka=gram[k][a],kb=gram[k][b];gram[k][a]=gram[a][k]=cosine*ka-sine*kb;gram[k][b]=gram[b][k]=sine*ka+cosine*kb;
                }
                for(unsigned k=0;k<7;++k) {
                    const double ka=vectors[k][a],kb=vectors[k][b];vectors[k][a]=cosine*ka-sine*kb;vectors[k][b]=sine*ka+cosine*kb;
                }
                changed=true;
            }
            if(!changed)break;
        }
        const double rankTolerance=128*epsilon*trace;
        std::array<double,6> values{};
        for(unsigned modeIdx=0;modeIdx<7;++modeIdx) {
            const double eigenvalue=gram[modeIdx][modeIdx];if(!std::isfinite(eigenvalue)||eigenvalue<-rankTolerance)return std::nullopt;
            for(unsigned epoch=0;epoch<6;++epoch) {
                V projection{};
                for(unsigned i=0;i<7;++i)projection=add(projection,scale(target[epoch][i],vectors[i][modeIdx]/norms[i]));
                const double magnitude=dot(projection,projection);
                if(eigenvalue<=rankTolerance) {if(magnitude!=0)return std::nullopt;}
                else values[epoch]+=variance*magnitude/eigenvalue;
            }
        }
        for(unsigned epoch=0;epoch<6;++epoch)if(epoch!=3)for(unsigned i=0;i<4;++i)
            values[epoch]+=dot(target[epoch][i],target[epoch][i])*angularLattice*angularLattice/12;
        if(!std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x)&&x>=0;})||values[0]<=0)return std::nullopt;
        return Information{values[0],values[1],values[2],values[3],values[4],values[5]};
    }

    struct InfoBatchItemV5 {
        double cutoff=0.0;
        Fit fit{};
        const std::vector<double>* baseProj0=nullptr;
    };

    bool evaluateAnalyticInformationBatchV5(const Shape& geomShape,unsigned branch,const Trajectory* baseTraj,
        const std::vector<InfoBatchItemV5>& items,
        std::vector<std::optional<Information>>& outInfos,
        std::vector<unsigned char>& outHandled) {
        const std::size_t mCount=items.size();
        if(mCount==0u||mCount>128u||exactCalibration||regionalOperator!=RegionalOperator::ConicFastV5||
           !certifiedArithmeticV2()||!baseTraj||baseTraj->path.stationary||
           !colReticleV5Ptr||!colReticleV5Ptr->ready||!sourceWaveOpticsV5||!sourceWaveOpticsV5->eligibleOptics()||
           p.width>128u||p.height>128u)return false;
        const double minExtent=p.pixelPitchRad/32.0;
        const bool pointZero=(geomShape[4]==0.0&&geomShape[5]==0.0);
        if(!pointZero&&!(geomShape[4]>=minExtent&&geomShape[5]>=minExtent))return false;
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        if(baseTraj->x.size()!=samples||baseTraj->subexposureSource.size()!=samples)return false;

        const Shape baseSquared=squared(geomShape);
        const Shape dummyLo{{-halfX,-halfY,-halfX,-halfY,0.0,0.0,low}};
        const Shape dummyHi{{halfX,halfY,halfX,halfY,4*halfX*halfX,4*halfY*halfY,high}};
        RayPartialsV5 rayPartials{};
        if(!computeRayPartialsV5(baseSquared,branch,dummyLo,dummyHi,false,rayPartials))return false;
        for(unsigned coord=4u;coord<6u;++coord) {
            const double step=pixelArea/1024.0;
            auto plus=baseSquared,minus=baseSquared;
            plus[coord]+=step;minus[coord]=std::max(0.0,minus[coord]-step);
            if(!(plus[coord]>minus[coord])||!valid(geometry(plus))||!valid(geometry(minus)))return false;
        }
        std::array<std::array<V,7>,6> infoTarget{};
        buildInfoTargetFromRayPartialsV5(rayPartials,infoTarget);

        // Precompute full-frame cutoff derivatives in parallel across all distinct item cutoffs.
        std::vector<double> cutList;
        cutList.reserve(mCount);
        for(std::size_t m=0u;m<mCount;++m)cutList.push_back(items[m].cutoff);
        prepareGroundDerivsBatchV5(cutList);
        std::vector<const GroundDerivCache*> gDerivs(mCount,nullptr);
        std::vector<unsigned char> itemMode(mCount,0u); // 0=sky, 1=pureGroundInside, 2=straddle/clipped, 3=invalid
        std::vector<std::size_t> straddleItems;
        straddleItems.reserve(mCount);
        const double sigma=p.psfSigmaRad,margin=9.0*sigma;
        const double fLeft=std::max(-1.55,-halfX-margin),fRight=std::min(1.55,halfX+margin);
        const double fBottom=std::max(-1.55,-halfY-margin),fTop=std::min(1.55,halfY+margin);
        const double wBox=geomShape[4],hBox=geomShape[5],halfW=0.5*wBox,halfH=0.5*hBox;
        bool allInsideField=true;
        if(!pointZero) {
            for(std::size_t ti=0u;ti<samples;++ti) {
                const double xi=baseTraj->x[ti],yi=baseTraj->y[ti];
                if(xi-halfW<fLeft||xi+halfW>fRight||yi-halfH<fBottom||yi+halfH>fTop){allInsideField=false;break;}
            }
        }
        const double dCutStep=cutStep/1024.0;
        for(std::size_t m=0u;m<mCount;++m) {
            const double cut=items[m].cutoff;
            const double cp=std::min(high,cut+dCutStep),cm=std::max(low,cut-dCutStep);
            if(!(cp>cm)||!items[m].baseProj0){itemMode[m]=3u;continue;}
            if(!modeCache) {
                if(!calibration(cut)||!calibration(cp)||!calibration(cm)){itemMode[m]=3u;continue;}
            }
            const auto* gd=getOrComputeGroundDerivV5(cut);
            if(!gd||gd->dWave.size()!=count){itemMode[m]=3u;continue;}
            gDerivs[m]=gd;
            if(pointZero||baseTraj->minimumLevel>=cut) {
                itemMode[m]=0u;
            } else if(baseTraj->maximumLevel<cut&&allInsideField) {
                itemMode[m]=1u;
            } else {
                itemMode[m]=2u;
                straddleItems.push_back(m);
            }
        }
        // Re-resolve GroundDerivCache pointers after all LRU insertions.
        for(std::size_t m=0u;m<mCount;++m) {
            if(itemMode[m]==3u)continue;
            gDerivs[m]=nullptr;
            for(const auto& e:groundDerivCacheV5)if(exactScalar(e.cutoff,items[m].cutoff)){gDerivs[m]=&e;break;}
            if(!gDerivs[m])itemMode[m]=3u;
        }

        const auto nativeForward=unit(forward),nativeUp=unit(up);
        auto nativeRight=unit(cross(nativeForward,nativeUp));
        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
        const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
        const auto eligible=[&](double rL,double rR,double rB,double rT) noexcept {
            const double lE=std::max(fLeft,rL),rE=std::min(fRight,rR);
            const double bE=std::max(fBottom,rB),tE=std::min(fTop,rT);
            if(!(rE>lE)||!(tE>bE))return true;
            const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
            const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
            const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
            return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
        };
        const double areaScale=(wBox*hBox)/pixelArea;
        const double invArea=1.0/pixelArea;
        const double inv4W=pointZero?0.0:(1.0/(4.0*wBox)),inv4H=pointZero?0.0:(1.0/(4.0*hBox));
        const double dAreaDsw=pointZero?0.0:(hBox/(2.0*wBox*pixelArea)),dAreaDsh=pointZero?0.0:(wBox/(2.0*hBox*pixelArea));
        const double halfSubDt=0.5*p.integrationTimeS/static_cast<double>(p.exposureSamples);
        const double invFreqCount=1.0/(c.frequencyHz*static_cast<double>(count));
        const double invExp=1.0/static_cast<double>(p.exposureSamples);
        const double panelCap=std::max(p.pixelPitchRad,2.5*sigma);

        const std::size_t nStrad=straddleItems.size();
        std::vector<double> subDv(6u*samples,0.0);
        std::vector<double> subDu(nStrad*7u*samples,0.0);
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?maxW:1u;
        std::atomic<std::size_t> nextTi{0u};
        std::atomic<bool> failed{false};
        const auto runTi=[&](unsigned) noexcept {
            const unsigned w=p.width,h=p.height;
            alignas(32) double xP[128]{},dXc[128]{},dXs[128]{};
            alignas(32) double yP[128]{},dYc[128]{},dYs[128]{};
            alignas(32) double xPhi0[128]{},xPhi1[128]{},yPhi0[128]{},yPhi1[128]{};
            alignas(32) double tmpX[128]{},tmpY[128]{};
            alignas(32) double rowDotX0[128]{},rowDotX1[128]{},colDotY0[128]{},colDotY1[128]{};
            while(!failed.load(std::memory_order_relaxed)) {
                const std::size_t tiStart=nextTi.fetch_add(32u,std::memory_order_relaxed);
                if(tiStart>=samples)break;
                const std::size_t tiEnd=std::min(samples,tiStart+32u);
                for(std::size_t ti=tiStart;ti<tiEnd;++ti) {
                const unsigned j=static_cast<unsigned>(ti/p.exposureSamples);
                const unsigned k=static_cast<unsigned>(ti%p.exposureSamples);
                const double relTime=measured.exposureStartTimeS+(static_cast<double>(j)+0.5)*invFreqCount+
                    p.integrationTimeS*((static_cast<double>(k)+0.5)*invExp-0.5)+halfSubDt-measured.timeS;
                double dxDq[4],dyDq[4];
                rayPositionPartialsAtTimeV5(baseTraj->path,rayPartials,relTime,halfSubDt,dxDq,dyDq);

                const double xi=baseTraj->x[ti],yi=baseTraj->y[ti];
                unsigned xc0=w,xc1=0u,yr0=h,yr1=0u;
                unsigned fc0=w,fc1=0u,fr0=h,fr1=0u;
                double flatX=0.0,flatDXs=0.0,flatY=0.0,flatDYs=0.0;
                fillAxisProbAndDerivV5(xi,wBox,w,xP,dXc,dXs,xc0,xc1,&fc0,&fc1,&flatX,&flatDXs);
                fillAxisProbAndDerivV5(yi,hBox,h,yP,dYc,dYs,yr0,yr1,&fr0,&fr1,&flatY,&flatDYs);
                double dSdx=0.0,dSdy=0.0,dSdsw=0.0,dSdsh=0.0;
                if(xc0<xc1&&yr0<yr1) {
                    const bool okI=(fc1>fc0+6u&&fr1>fr0+4u&&sourceWaveOpticsV5->hasPhaseDeltaFast(j))
                        ?sourceWaveOpticsV5->addPhaseJac4FastV5(j,k,xP,dXc,dXs,yP,dYc,dYs,xc0,xc1,yr0,yr1,
                            fc0,fc1,flatX,flatDXs,fr0,fr1,flatY,flatDYs,dSdx,dSdy,dSdsw,dSdsh)
                        :sourceWaveOpticsV5->addSampleRangeJac4FastV5(xP,dXc,dXs,yP,dYc,dYs,xc0,xc1,yr0,yr1,ti,dSdx,dSdy,dSdsw,dSdsh);
                    if(!okI) {
                        failed.store(true,std::memory_order_relaxed);break;
                    }
                    std::fill_n(xP+xc0,xc1-xc0,0.0);std::fill_n(dXc+xc0,xc1-xc0,0.0);std::fill_n(dXs+xc0,xc1-xc0,0.0);
                    std::fill_n(yP+yr0,yr1-yr0,0.0);std::fill_n(dYc+yr0,yr1-yr0,0.0);std::fill_n(dYs+yr0,yr1-yr0,0.0);
                }
                for(unsigned pIdx=0u;pIdx<4u;++pIdx)subDv[pIdx*samples+ti]=dSdx*dxDq[pIdx]+dSdy*dyDq[pIdx];
                subDv[4u*samples+ti]=dSdsw;
                subDv[5u*samples+ti]=dSdsh;
                if(nStrad==0u)continue;

                const double x0=xi-halfW,x1=xi+halfW,y0=yi-halfH,y1=yi+halfH;
                const double tx0=std::max(fLeft,x0),tx1=std::min(fRight,x1);
                const double ty0=std::max(fBottom,y0),ty1=std::min(fTop,y1);
                const double lv0=baseTraj->levelMin[ti],lv1=baseTraj->levelMax[ti];
                const bool boxInside=(x0>=fLeft&&x1<=fRight&&y0>=fBottom&&y1<=fTop);
                const bool nonEmpty=(tx1>tx0&&ty1>ty0);
                const double sVal=baseTraj->subexposureSource[ti];
                const auto colW=colReticleV5Ptr->view(ti);
                const double invPitchInf=1.0/p.pixelPitchRad;
                const double tail95Inf=9.5*sigma;
                const unsigned cBox0Inf=nonEmpty?static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((tx0-tail95Inf)*invPitchInf+0.5*w)),0,static_cast<int>(w))):w;
                const unsigned cBox1Inf=nonEmpty?static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((tx1+tail95Inf)*invPitchInf+0.5*w)),0,static_cast<int>(w))):0u;
                const unsigned rBox0Inf=nonEmpty?static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((ty0-tail95Inf)*invPitchInf+0.5*h)),0,static_cast<int>(h))):h;
                const unsigned rBox1Inf=nonEmpty?static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((ty1+tail95Inf)*invPitchInf+0.5*h)),0,static_cast<int>(h))):0u;
                const bool colWActiveInf=(cBox0Inf<cBox1Inf&&rBox0Inf<rBox1Inf&&colWHasOverlapV5(colW,cBox0Inf,cBox1Inf,rBox0Inf,rBox1Inf));
                const double tanTy0Inf=nonEmpty?std::tan(ty0):0.0,tanTy1Inf=nonEmpty?std::tan(ty1):0.0;
                bool edgeReady=false;
                bool hasX0=false,hasX1=false,hasY0=false,hasY1=false;
                unsigned rX0Lo=h,rX0Hi=0u,rX1Lo=h,rX1Hi=0u;
                unsigned cY0Lo=w,cY0Hi=0u,cY1Lo=w,cY1Hi=0u;
                const auto ensureEdgeDots=[&]() noexcept {
                    if(edgeReady)return;
                    edgeReady=true;
                    if(x0>fLeft&&x0<fRight) {
                        unsigned c0=w,c1=0u;
                        fillPixelPhiV5(x0,w,xPhi0,c0,c1);
                        if(c0<c1) {
                            std::fill_n(rowDotX0,h,0.0);
                            for(unsigned col=c0;col<c1;++col) {
                                const double xv=xPhi0[col];if(xv==0.0)continue;
                                const unsigned wb=colW.rowBegin[col],we=colW.rowEnd[col];
                                if(wb>=we)continue;
                                const double* wp=colW.weights+colW.colOffsets[col];
                                for(unsigned row=wb;row<we;++row)rowDotX0[row]+=xv*wp[row-wb];
                                if(wb<rX0Lo)rX0Lo=wb;
                                if(we>rX0Hi)rX0Hi=we;
                            }
                            hasX0=(rX0Lo<rX0Hi);
                        }
                    }
                    if(x1>fLeft&&x1<fRight) {
                        unsigned c0=w,c1=0u;
                        fillPixelPhiV5(x1,w,xPhi1,c0,c1);
                        if(c0<c1) {
                            std::fill_n(rowDotX1,h,0.0);
                            for(unsigned col=c0;col<c1;++col) {
                                const double xv=xPhi1[col];if(xv==0.0)continue;
                                const unsigned wb=colW.rowBegin[col],we=colW.rowEnd[col];
                                if(wb>=we)continue;
                                const double* wp=colW.weights+colW.colOffsets[col];
                                for(unsigned row=wb;row<we;++row)rowDotX1[row]+=xv*wp[row-wb];
                                if(wb<rX1Lo)rX1Lo=wb;
                                if(we>rX1Hi)rX1Hi=we;
                            }
                            hasX1=(rX1Lo<rX1Hi);
                        }
                    }
                    const int boxC0=std::max(0,static_cast<int>(std::floor((tx0-margin)/p.pixelPitchRad+0.5*w))-1);
                    const int boxC1=std::min(static_cast<int>(w)-1,static_cast<int>(std::ceil((tx1+margin)/p.pixelPitchRad+0.5*w)));
                    if(boxC0<=boxC1) {
                        const unsigned uc0=static_cast<unsigned>(boxC0),uc1=static_cast<unsigned>(boxC1)+1u;
                        if(y0>fBottom&&y0<fTop) {
                            unsigned r0=h,r1=0u;
                            fillPixelPhiV5(y0,h,yPhi0,r0,r1);
                            if(r0<r1) {
                                for(unsigned col=uc0;col<uc1;++col) {
                                    const unsigned wb=colW.rowBegin[col],we=colW.rowEnd[col];
                                    const unsigned a0=wb>r0?wb:r0,a1=we<r1?we:r1;
                                    const double d=(a0<a1)?dotRangeV5(colW.weights+colW.colOffsets[col]+(a0-wb),yPhi0+a0,a1-a0):0.0;
                                    colDotY0[col]=d;
                                    if(d!=0.0){if(col<cY0Lo)cY0Lo=col;cY0Hi=col+1u;}
                                }
                                hasY0=(cY0Lo<cY0Hi);
                            }
                        }
                        if(y1>fBottom&&y1<fTop) {
                            unsigned r0=h,r1=0u;
                            fillPixelPhiV5(y1,h,yPhi1,r0,r1);
                            if(r0<r1) {
                                for(unsigned col=uc0;col<uc1;++col) {
                                    const unsigned wb=colW.rowBegin[col],we=colW.rowEnd[col];
                                    const unsigned a0=wb>r0?wb:r0,a1=we<r1?we:r1;
                                    const double d=(a0<a1)?dotRangeV5(colW.weights+colW.colOffsets[col]+(a0-wb),yPhi1+a0,a1-a0):0.0;
                                    colDotY1[col]=d;
                                    if(d!=0.0){if(col<cY1Lo)cY1Lo=col;cY1Hi=col+1u;}
                                }
                                hasY1=(cY1Lo<cY1Hi);
                            }
                        }
                    }
                };
                for(std::size_t si=0u;si<nStrad;++si) {
                    const std::size_t m=straddleItems[si];
                    const double cut=items[m].cutoff;
                    double dOccDx=0.0,dOccDy=0.0,dOccDsw=0.0,dOccDsh=0.0,dOccDc=0.0;
                    if(!nonEmpty||lv0>=cut) {
                        // Pure sky.
                    } else if(lv1<cut&&boxInside) {
                        dOccDx=areaScale*dSdx;
                        dOccDy=areaScale*dSdy;
                        dOccDsw=dAreaDsw*sVal+areaScale*dSdsw;
                        dOccDsh=dAreaDsh*sVal+areaScale*dSdsh;
                    } else if(!colWActiveInf) {
                        // Opaque reticle on box support at this subexposure: all occulted partials are identically 0.
                    } else {
                        if(!eligible(x0,x1,y0,y1)){failed.store(true,std::memory_order_relaxed);break;}
                        ensureEdgeDots();
                        double d0=0.0,d1=0.0,d2=0.0,d3=0.0;
                        if(hasX0) {
                            double yTop=ty0;
                            (void)solveHorizonYDerivFastV5(aa,bb,cc,x0,cut,ty0,ty1,tanTy0Inf,tanTy1Inf,yTop);
                            if(yTop>ty0) {
                                unsigned r0=h,r1=0u;
                                fillPixelIntegralAddV5(ty0,yTop,h,tmpY,r0,r1,false);
                                const unsigned a0=r0>rX0Lo?r0:rX0Lo,a1=r1<rX0Hi?r1:rX0Hi;
                                if(a0<a1)d0=-invArea*dotRangeV5(rowDotX0+a0,tmpY+a0,a1-a0);
                            }
                        }
                        if(hasX1) {
                            double yTop=ty0;
                            (void)solveHorizonYDerivFastV5(aa,bb,cc,x1,cut,ty0,ty1,tanTy0Inf,tanTy1Inf,yTop);
                            if(yTop>ty0) {
                                unsigned r0=h,r1=0u;
                                fillPixelIntegralAddV5(ty0,yTop,h,tmpY,r0,r1,false);
                                const unsigned a0=r0>rX1Lo?r0:rX1Lo,a1=r1<rX1Hi?r1:rX1Hi;
                                if(a0<a1)d1=+invArea*dotRangeV5(rowDotX1+a0,tmpY+a0,a1-a0);
                            }
                        }
                        double gLo0[3],gHi0[3],gLo1[3],gHi1[3];
                        const unsigned nG0=solveHorizonXIntervalsV5(aa,bb,cc,ty0,cut,tx0,tx1,gLo0,gHi0);
                        const unsigned nG1=solveHorizonXIntervalsV5(aa,bb,cc,ty1,cut,tx0,tx1,gLo1,gHi1);
                        if(hasY0&&nG0>0u) {
                            unsigned c0=w,c1=0u;
                            std::fill_n(tmpX+cY0Lo,cY0Hi-cY0Lo,0.0);
                            for(unsigned gi=0u;gi<nG0;++gi)fillPixelIntegralAddV5(gLo0[gi],gHi0[gi],w,tmpX,c0,c1,true);
                            const unsigned a0=c0>cY0Lo?c0:cY0Lo,a1=c1<cY0Hi?c1:cY0Hi;
                            if(a0<a1)d2=-invArea*dotRangeV5(colDotY0+a0,tmpX+a0,a1-a0);
                        }
                        if(hasY1&&nG1>0u) {
                            unsigned c0=w,c1=0u;
                            std::fill_n(tmpX+cY1Lo,cY1Hi-cY1Lo,0.0);
                            for(unsigned gi=0u;gi<nG1;++gi)fillPixelIntegralAddV5(gLo1[gi],gHi1[gi],w,tmpX,c0,c1,true);
                            const unsigned a0=c0>cY1Lo?c0:cY1Lo,a1=c1<cY1Hi?c1:cY1Hi;
                            if(a0<a1)d3=+invArea*dotRangeV5(colDotY1+a0,tmpX+a0,a1-a0);
                        }
                        if(nG0>0u) {
                            double hLo[4],hHi[4];
                            const unsigned nH=subtractIntervalsV5(gLo0,gHi0,nG0,gLo1,gHi1,nG1,hLo,hHi);
                            double accC=0.0;
                            for(unsigned seg=0u;seg<nH;++seg) {
                                const double sLo=hLo[seg],sHi=hHi[seg];
                                const unsigned sC0=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((sLo-tail95Inf)*invPitchInf+0.5*w)),0,static_cast<int>(w)));
                                const unsigned sC1=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((sHi+tail95Inf)*invPitchInf+0.5*w)),0,static_cast<int>(w)));
                                if(sC0>=sC1||!colWHasOverlapV5(colW,sC0,sC1,rBox0Inf,rBox1Inf))continue;
                                const unsigned nPanels=std::max(1u,static_cast<unsigned>(std::ceil((sHi-sLo)/panelCap)));
                                const double panelW=(sHi-sLo)/static_cast<double>(nPanels);
                                const double halfPW=0.5*panelW;
                                for(unsigned pi=0u;pi<nPanels;++pi) {
                                    const double xm=sLo+(static_cast<double>(pi)+0.5)*panelW;
                                    for(unsigned qk=0u;qk<3u;++qk) {
                                        const double xq=xm+halfPW*kGl3XV5[qk];
                                        double yq=0.0,dhdc=0.0;
                                        if(solveHorizonYDerivFastV5(aa,bb,cc,xq,cut,ty0,ty1,tanTy0Inf,tanTy1Inf,yq,&dhdc)!=1||!(dhdc>0.0))continue;
                                        unsigned c0=w,c1=0u,r0=h,r1=0u;
                                        fillPixelPhiV5(xq,w,tmpX,c0,c1);
                                        if(c0>=c1)continue;
                                        fillPixelPhiV5(yq,h,tmpY,r0,r1);
                                        if(r0>=r1)continue;
                                        accC+=halfPW*kGl3WV5[qk]*dhdc*invArea*contractColMajorV5(colW,tmpX,c0,c1,tmpY,r0,r1);
                                    }
                                }
                            }
                            dOccDc=accC;
                        }
                        dOccDx=d0+d1;
                        dOccDy=d2+d3;
                        dOccDsw=(d1-d0)*inv4W;
                        dOccDsh=(d3-d2)*inv4H;
                    }
                    double* dstBase=subDu.data()+(si*7u)*samples;
                    for(unsigned pIdx=0u;pIdx<4u;++pIdx)dstBase[pIdx*samples+ti]=-(dOccDx*dxDq[pIdx]+dOccDy*dyDq[pIdx]);
                    dstBase[4u*samples+ti]=-dOccDsw;
                    dstBase[5u*samples+ti]=-dOccDsh;
                    dstBase[6u*samples+ti]=-dOccDc;
                }
                }
            }
        };
        runPoolOrSerial(workers,runTi);
        if(failed.load(std::memory_order_relaxed))return false;

        std::array<std::vector<double>,6> dv{};
        for(unsigned k=0u;k<6u;++k) {
            dv[k].resize(count);
            const double* src=subDv.data()+k*samples;
            double prev=0.0;
            for(unsigned j=0u;j<count;++j) {
                double sum=0.0;
                const std::size_t bTi=static_cast<std::size_t>(j)*p.exposureSamples;
                for(unsigned e=0u;e<p.exposureSamples;++e)sum+=src[bTi+e];
                prev+=alpha*(sum-prev);
                dv[k][j]=prev;
            }
            project(dv[k],optics.nuisance);
        }

        std::vector<std::size_t> mToStrad(mCount,static_cast<std::size_t>(-1));
        for(std::size_t si=0u;si<nStrad;++si)mToStrad[straddleItems[si]]=si;
        std::array<std::vector<double>,7> jac{};
        for(unsigned k=0u;k<7u;++k)jac[k].resize(count);
        std::vector<double> uWork(count);
        const auto& srcProj=baseTraj->projectedSource;
        for(std::size_t m=0u;m<mCount;++m) {
            if(itemMode[m]==3u)continue;
            const Fit& fit=items[m].fit;
            const double b0=fit.background,d0=fit.source;
            if(itemMode[m]==0u) {
                for(unsigned k=0u;k<6u;++k)for(unsigned j=0u;j<count;++j)jac[k][j]=d0*dv[k][j];
                const auto& dg=gDerivs[m]->dWave;
                for(unsigned j=0u;j<count;++j)jac[6][j]=b0*dg[j];
            } else if(itemMode[m]==1u) {
                const double coeff=d0-b0*areaScale;
                for(unsigned k=0u;k<4u;++k)for(unsigned j=0u;j<count;++j)jac[k][j]=coeff*dv[k][j];
                for(unsigned j=0u;j<count;++j)jac[4][j]=coeff*dv[4][j]-b0*dAreaDsw*srcProj[j];
                for(unsigned j=0u;j<count;++j)jac[5][j]=coeff*dv[5][j]-b0*dAreaDsh*srcProj[j];
                const auto& dg=gDerivs[m]->dWave;
                for(unsigned j=0u;j<count;++j)jac[6][j]=b0*dg[j];
            } else {
                const std::size_t si=mToStrad[m];
                const double* srcBase=subDu.data()+(si*7u)*samples;
                for(unsigned k=0u;k<7u;++k) {
                    const double* src=srcBase+k*samples;
                    double prev=0.0;
                    for(unsigned j=0u;j<count;++j) {
                        double sum=0.0;
                        const std::size_t bTi=static_cast<std::size_t>(j)*p.exposureSamples;
                        for(unsigned e=0u;e<p.exposureSamples;++e)sum+=src[bTi+e];
                        prev+=alpha*(sum-prev);
                        uWork[j]=prev;
                    }
                    project(uWork,optics.nuisance);
                    if(k<6u) {
                        for(unsigned j=0u;j<count;++j)jac[k][j]=b0*uWork[j]+d0*dv[k][j];
                    } else {
                        const auto& dgW=gDerivs[m]->dWave;
                        for(unsigned j=0u;j<count;++j)jac[k][j]=b0*(dgW[j]+uWork[j]);
                    }
                }
            }
            outInfos[m]=finalizeInformationFromJacobian(*items[m].baseProj0,srcProj,jac,infoTarget);
            outHandled[m]=1u;
        }
        return true;
    }

    std::optional<Information> information(const Shape& q,unsigned branch,const Fit& fit) {
        LocalTimer timer(&profile,LocalProfile::Information);
        BasisView baseView;if(!basisView(q,branch,baseView))return std::nullopt;
        if(!exactCalibration&&regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
           colReticleV5Ptr&&colReticleV5Ptr->ready) {
            if(const Trajectory* bt=prepare(q,branch);bt&&!bt->path.stationary) {
                std::vector<InfoBatchItemV5> singleItem{{q[6],fit,baseView.proj0}};
                std::vector<std::optional<Information>> outInfos(1u);
                std::vector<unsigned char> outHandled(1u,0u);
                if(evaluateAnalyticInformationBatchV5(q,branch,bt,singleItem,outInfos,outHandled)&&outHandled[0]) {
                    return outInfos[0];
                }
            }
        }
        const Shape current=squared(q);
        std::array<Shape,14> slotShapes{};
        std::array<double,7> coordDivisor{};
        for(unsigned coordinate=0;coordinate<7;++coordinate) {
            const double step=coordinate<4?p.pixelPitchRad/1024:coordinate<6?pixelArea/1024:cutStep/1024;
            auto plus=current,minus=current;plus[coordinate]+=step;minus[coordinate]-=step;
            if(coordinate==4||coordinate==5)minus[coordinate]=std::max(0.,minus[coordinate]);
            if(coordinate==6){plus[6]=std::min(high,plus[6]);minus[6]=std::max(low,minus[6]);}
            coordDivisor[coordinate]=plus[coordinate]-minus[coordinate];
            slotShapes[2*coordinate]=geometry(plus);
            slotShapes[2*coordinate+1]=geometry(minus);
        }
        bool ranFastInfo=false;
        std::array<std::vector<double>,14> slotPreds{};
        std::array<const Trajectory*,14> slotTrajs{};
        const unsigned infoMaxW=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()
            ?ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5):1u;
        const bool canUseFastInfo=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
            ((infoMaxW>=2u&&phasePoolV5.syncEnvironment())||
             (infoMaxW==1u&&colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration));
        if(canUseFastInfo) {
            bool allInputsOk=true;
            for(unsigned coord=0;coord<7u;++coord) {
                if(!(coordDivisor[coord]>0)||!valid(slotShapes[2*coord])||!valid(slotShapes[2*coord+1])) {
                    allInputsOk=false;break;
                }
            }
            if(allInputsOk) {
                const double cutCur=q[6],cutP6=slotShapes[12][6],cutM6=slotShapes[13][6];
                const Trajectory* baseTraj=prepare(q,branch);
                const Ground* gCur=baseTraj?calibration(cutCur):nullptr;
                const Ground* gP6=gCur?calibration(cutP6):nullptr;
                const Ground* gM6=gP6?calibration(cutM6):nullptr;
                if(baseTraj&&gCur&&gP6&&gM6) {
                    bool trajsOk=true,anyRegional=false;
                    for(unsigned s=0;s<12u;++s) {
                        slotTrajs[s]=prepare(slotShapes[s],branch);
                        if(!slotTrajs[s]||slotTrajs[s]->path.stationary){trajsOk=false;break;}
                        if(slotShapes[s][4]>0&&slotShapes[s][5]>0&&
                           slotTrajs[s]->minimumLevel<cutCur&&slotTrajs[s]->maximumLevel>=cutCur)anyRegional=true;
                    }
                    slotTrajs[12]=baseTraj;slotTrajs[13]=baseTraj;
                    if(trajsOk&&baseTraj->path.stationary)trajsOk=false;
                    const bool p6Crosses=trajsOk&&q[4]>0&&q[5]>0&&baseTraj->minimumLevel<cutP6&&baseTraj->maximumLevel>=cutP6;
                    const bool m6Crosses=trajsOk&&q[4]>0&&q[5]>0&&baseTraj->minimumLevel<cutM6&&baseTraj->maximumLevel>=cutM6;
                    if(p6Crosses||m6Crosses)anyRegional=true;
                    if(trajsOk&&anyRegional) {
                        const bool curCrosses=[&](){
                            for(unsigned s=0;s<12u;++s)
                                if(slotShapes[s][4]>0&&slotShapes[s][5]>0&&slotTrajs[s]->minimumLevel<cutCur&&slotTrajs[s]->maximumLevel>=cutCur)
                                    return true;
                            return false;
                        }();
                        bool fieldsOk=true;
                        if(curCrosses)fieldsOk=fieldsOk&&(groundField(cutCur)!=nullptr);
                        if(p6Crosses)fieldsOk=fieldsOk&&(groundField(cutP6)!=nullptr);
                        if(m6Crosses)fieldsOk=fieldsOk&&(groundField(cutM6)!=nullptr);
                        if(fieldsOk) {
                            const auto findFull=[&](double cut) -> const std::vector<double>* {
                                for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cut))return &e.field;
                                return nullptr;
                            };
                            const std::vector<double>* fullCur=curCrosses?findFull(cutCur):nullptr;
                            const std::vector<double>* fullP6=p6Crosses?findFull(cutP6):nullptr;
                            const std::vector<double>* fullM6=m6Crosses?findFull(cutM6):nullptr;
                            if(fullCur)(void)groundSubexposuresV5(cutCur,*fullCur);
                            if(fullP6)(void)groundSubexposuresV5(cutP6,*fullP6);
                            if(fullM6)(void)groundSubexposuresV5(cutM6,*fullM6);
                            const auto findSub=[&](double cut) -> const std::vector<double>* {
                                for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cut))return &e.subexposure;
                                return nullptr;
                            };
                            const std::vector<double>* subCur=fullCur?findSub(cutCur):nullptr;
                            const std::vector<double>* subP6=fullP6?findSub(cutP6):nullptr;
                            const std::vector<double>* subM6=fullM6?findSub(cutM6):nullptr;
                            std::shared_ptr<conic_moments_v4::Bank> bCur=fullCur?getOrCreatePhaseBankV5(cutCur):nullptr;
                            std::shared_ptr<conic_moments_v4::Bank> bP6=fullP6?getOrCreatePhaseBankV5(cutP6):nullptr;
                            std::shared_ptr<conic_moments_v4::Bank> bM6=fullM6?getOrCreatePhaseBankV5(cutM6):nullptr;
                            struct WarmTask {const conic_moments_v4::Bank* bank;unsigned col;};
                            std::vector<WarmTask> warmTasks;
                            std::array<CachedPhaseBank*,3> warmEntries{};
                            std::array<std::pair<unsigned,unsigned>,3> warmRanges{};
                            unsigned warmEntryCount=0u;
                            const auto collectWarmInfo=[&](double cut,const std::shared_ptr<conic_moments_v4::Bank>& bk,const Trajectory* tr,double padX,double wBox) {
                                if(!bk||!tr)return;
                                double minX=infinity,maxX=-infinity;
                                const double marginW=9*p.psfSigmaRad,hxW=.5*p.width*p.pixelPitchRad,hyW=.5*p.height*p.pixelPitchRad;
                                const double fLW=std::max(-1.55,-hxW-marginW),fRW=std::min(1.55,hxW+marginW);
                                const double fBW=std::max(-1.55,-hyW-marginW),fTW=std::min(1.55,hyW+marginW);
                                const bool hasSub=!tr->subexposureSource.empty();
                                for(std::size_t ti=0;ti<tr->x.size();++ti) {
                                    if(tr->levelMin[ti]>=cut+padX)continue;
                                    if(hasSub&&tr->levelMax[ti]<cut-padX&&
                                       tr->x[ti]-.5*wBox>=fLW&&tr->x[ti]+.5*wBox<=fRW&&
                                       tr->y[ti]-.5*tr->shape[5]>=fBW&&tr->y[ti]+.5*tr->shape[5]<=fTW)continue;
                                    if(tr->x[ti]<minX)minX=tr->x[ti];
                                    if(tr->x[ti]>maxX)maxX=tr->x[ti];
                                }
                                if(!(minX<=maxX))return;
                                CachedPhaseBank* entry=nullptr;
                                for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,cut)){entry=&item;break;}
                                const double rLeft=std::max(fLW,minX-padX-.5*wBox),rRight=std::min(fRW,maxX+padX+.5*wBox);
                                unsigned cBegin=p.width,cEnd=0;
                                for(unsigned col=0;col<p.width;++col) {
                                    const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                                    const double cL=std::max(rLeft,std::max(-1.55,px0-marginW));
                                    const double cR=std::min(rRight,std::min(1.55,px1+marginW));
                                    if(cR>cL) {
                                        if(col<cBegin)cBegin=col;
                                        cEnd=col+1;
                                        if(!entry||!entry->columnWarmed(col))warmTasks.push_back({bk.get(),col});
                                    }
                                }
                                if(entry&&cBegin<cEnd&&warmEntryCount<3u) {
                                    warmEntries[warmEntryCount]=entry;
                                    warmRanges[warmEntryCount]={cBegin,cEnd};
                                    ++warmEntryCount;
                                }
                            };
                            if(bCur)collectWarmInfo(cutCur,bCur,baseTraj,2.0*p.pixelPitchRad/1024.0,q[4]+2.0*p.pixelPitchRad/1024.0);
                            if(bP6)collectWarmInfo(cutP6,bP6,baseTraj,0.0,q[4]);
                            if(bM6)collectWarmInfo(cutM6,bM6,baseTraj,0.0,q[4]);
                            std::array<bool,14> slotOk{},slotRefused{},slotFallback{};
                            std::array<JacSlotStats,14> slotStats{};
                            std::array<std::exception_ptr,maximumPhaseWorkersV5> slotErrors{};
                            const bool useBatchedInfo=(colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration&&
                                (bCur!=nullptr||(!p6Crosses&&!m6Crosses)));
                            const unsigned infoWorkers=useBatchedInfo?infoMaxW:std::min(infoMaxW,14u);
                            const auto tInfo0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                            if(useBatchedInfo) {
                                std::array<unsigned,14> slotMode{};
                                std::array<bool,14> slotSourceRel{};
                                std::array<double,14> slotAreaScale{};
                                bool anyStraddle=false;
                                for(unsigned s=0u;s<14u;++s) {
                                    const auto& qs=slotShapes[s];
                                    const auto* tr=slotTrajs[s];
                                    const bool isP6=(s==12u),isM6=(s==13u);
                                    const Ground& g=isP6?*gP6:(isM6?*gM6:*gCur);
                                    const std::vector<double>* fl=isP6?fullP6:(isM6?fullM6:fullCur);
                                    const std::vector<double>* gs=isP6?subP6:(isM6?subM6:subCur);
                                    const conic_moments_v4::Bank* bk=isP6?bP6.get():(isM6?bM6.get():bCur.get());
                                    slotAreaScale[s]=(qs[4]*qs[5])/pixelArea;
                                    if(qs[4]==0||qs[5]==0||tr->minimumLevel>=qs[6]) {
                                        jacSlotUV5[s]=g.wave;slotMode[s]=0u;slotSourceRel[s]=false;
                                    } else if(tr->maximumLevel<qs[6]) {
                                        jacSlotUV5[s]=g.wave;slotMode[s]=1u;slotSourceRel[s]=true;
                                    } else if(!bk||!fl||!gs) {
                                        slotFallback[s]=true;slotMode[s]=3u;
                                    } else {
                                        jacSlotUV5[s].assign(count,0.0);slotMode[s]=2u;slotSourceRel[s]=false;
                                        anyStraddle=true;
                                    }
                                }
                                if(anyStraddle) {
                                    const double sigma=p.psfSigmaRad;
                                    const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
                                    const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
                                    const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
                                    const auto nativeForward=unit(forward),nativeUp=unit(up);
                                    auto nativeRight=unit(cross(nativeForward,nativeUp));
                                    if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
                                    const auto nativeVertical=unit(cross(nativeRight,nativeForward));
                                    const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
                                    const auto eligible=[&](const std::array<double,4>& region) noexcept {
                                        const double lE=std::max(fLeft,region[0]),rE=std::min(fRight,region[1]);
                                        const double bE=std::max(fBottom,region[2]),tE=std::min(fTop,region[3]);
                                        if(!(rE>lE)||!(tE>bE))return true;
                                        const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
                                        const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
                                        const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                                        return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
                                    };
                                    const double* subCurPtr=subCur?subCur->data():nullptr;
                                    const double* subP6Ptr=subP6?subP6->data():nullptr;
                                    const double* subM6Ptr=subM6?subM6->data():nullptr;
                                    const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
                                    if(jacSubPhaseValsV5.size()<14u*samples)jacSubPhaseValsV5.resize(14u*samples);
                                    std::array<std::array<JacSlotStats,14>,maximumPhaseWorkersV5> wStats{};
                                    std::array<bool,maximumPhaseWorkersV5> wRefused{};
                                    std::atomic<std::size_t> nextWarm{0u};
                                    std::atomic<std::size_t> nextSample{0u};
                                    std::atomic<bool> stopEarly{false};
                                    const auto runPhases=[&](unsigned worker) noexcept {
                                        try {
                                            while(true) {
                                                const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                                                if(wi>=warmTasks.size())break;
                                                warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                                            }
                                            auto& ws=phaseWorkspacesV5[worker];
                                            auto& stArr=wStats[worker];
                                            const auto evalSingleSlotFallback=[&](unsigned s,std::size_t ti,const std::array<double,4>& region,
                                                const conic_moments_v4::ColumnWeightsView& colW,
                                                const conic_moments_v4::Bank* bk,const std::vector<double>* fl,const double* gsPtr,
                                                double& phaseVal) -> bool {
                                                auto& st=stArr[s];
                                                const double* occPtr=nullptr;
                                                std::optional<std::vector<double>> fbOcc;
                                                if(eligible(region)) {
                                                    const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                                                    double occDot=0.0,maxErr=0.0;
                                                    if(bk->evaluateFastContractV5(region,colW,occDot,maxErr)) {
                                                        if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                                        ++st.fields;st.maximumError=std::max(st.maximumError,maxErr);
                                                        phaseVal+=gsPtr[ti]-occDot;
                                                        return true;
                                                    }
                                                    const bool ok=bk->evaluateFastIntoV5(region,ws);
                                                    if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                                    if(ok&&ws.field.size()==pixels) {
                                                        ++st.fields;st.maximumError=std::max(st.maximumError,ws.maxError);
                                                        occPtr=ws.field.data();
                                                    }
                                                }
                                                if(!occPtr) {
                                                    ++st.fallbacks;
                                                    bool acc=false;
                                                    fbOcc=ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,slotShapes[s][6],region,[&](){return fl;},&acc);
                                                    if(acc)++st.accelerated;else ++st.native;
                                                    if(fbOcc)occPtr=fbOcc->data();
                                                }
                                                if(!occPtr){wRefused[worker]=true;stopEarly.store(true,std::memory_order_relaxed);return false;}
                                                const double* fullPtr=fl->data();
                                                if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                                                    const std::size_t bIdx=(*sparseOffsetV5Ptr)[ti],eIdx=(*sparseOffsetV5Ptr)[ti+1];
                                                    accumulateSparseDiffV5(phaseVal,fullPtr,occPtr,
                                                        sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                                                        bIdx,eIdx,pixelArea,invExposureV5);
                                                } else {
                                                    const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                                                    const double* solidPtr=optics.solidAngles.data();
                                                    for(std::size_t i=0;i<pixels;++i) {
                                                        const double fld=fullPtr[i]-occPtr[i];
                                                        if(fld==0.0)continue;
                                                        phaseVal+=fld*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                                                    }
                                                }
                                                return true;
                                            };
                                            std::array<unsigned,12> batchSlots{};
                                            std::array<std::array<double,4>,12> batchRegions{};
                                            std::array<double,12> batchDots{},batchErrs{};
                                            std::array<unsigned,2> extraSlots{};
                                            std::array<const conic_moments_v4::Bank*,2> extraBanks{};
                                            std::array<const std::vector<double>*,2> extraFulls{};
                                            std::array<const double*,2> extraSubs{};
                                            std::array<double,2> extraDots{},extraErrs{};
                                            std::array<bool,2> extraOk{};
                                            while(!stopEarly.load(std::memory_order_relaxed)) {
                                                const std::size_t ti=nextSample.fetch_add(1u,std::memory_order_relaxed);
                                                if(ti>=samples)break;
                                                std::array<double,14> tiVals{};
                                                const auto colW=colReticleV5Ptr->view(ti);
                                                unsigned nBatch=0u;
                                                for(unsigned s=0u;s<12u;++s) {
                                                    if(slotMode[s]!=2u)continue;
                                                    const auto* tr=slotTrajs[s];
                                                    const auto& qs=slotShapes[s];
                                                    if(tr->levelMin[ti]>=cutCur){tiVals[s]=subCurPtr[ti];continue;}
                                                    if(tr->subexposureSource.size()==samples&&tr->levelMax[ti]<cutCur) {
                                                        const double xi=tr->x[ti],yi=tr->y[ti],hw=0.5*qs[4],hh=0.5*qs[5];
                                                        if(xi-hw>=fLeft&&xi+hw<=fRight&&yi-hh>=fBottom&&yi+hh<=fTop) {
                                                            tiVals[s]=subCurPtr[ti]-slotAreaScale[s]*tr->subexposureSource[ti];
                                                            continue;
                                                        }
                                                        const std::array<double,4> regClip{{xi-hw,xi+hw,yi-hh,yi+hh}};
                                                        double occDot=0.0;
                                                        if(contractPureGroundClippedV5(ti,regClip,fLeft,fRight,fBottom,fTop,occDot)) {
                                                            tiVals[s]=subCurPtr[ti]-occDot;
                                                            continue;
                                                        }
                                                    }
                                                    ++stArr[s].regions;++stArr[s].requests;
                                                    const std::array<double,4> region{{tr->x[ti]-0.5*qs[4],tr->x[ti]+0.5*qs[4],tr->y[ti]-0.5*qs[5],tr->y[ti]+0.5*qs[5]}};
                                                    if(bCur&&eligible(region)) {
                                                        batchSlots[nBatch]=s;batchRegions[nBatch]=region;++nBatch;
                                                    } else {
                                                        if(!evalSingleSlotFallback(s,ti,region,colW,bCur.get(),fullCur,subCurPtr,tiVals[s]))break;
                                                    }
                                                }
                                                unsigned nExtra=0u;
                                                std::array<double,4> baseRegion{};
                                                for(unsigned s=12u;s<14u;++s) {
                                                    if(slotMode[s]!=2u||stopEarly.load(std::memory_order_relaxed))continue;
                                                    const auto* tr=slotTrajs[s];
                                                    const auto& qs=slotShapes[s];
                                                    const double cutS=qs[6];
                                                    const double* gsPtr=(s==12u)?subP6Ptr:subM6Ptr;
                                                    if(tr->levelMin[ti]>=cutS){tiVals[s]=gsPtr[ti];continue;}
                                                    if(tr->subexposureSource.size()==samples&&tr->levelMax[ti]<cutS) {
                                                        const double xi=tr->x[ti],yi=tr->y[ti],hw=0.5*qs[4],hh=0.5*qs[5];
                                                        if(xi-hw>=fLeft&&xi+hw<=fRight&&yi-hh>=fBottom&&yi+hh<=fTop) {
                                                            tiVals[s]=gsPtr[ti]-slotAreaScale[s]*tr->subexposureSource[ti];
                                                            continue;
                                                        }
                                                        const std::array<double,4> regClip{{xi-hw,xi+hw,yi-hh,yi+hh}};
                                                        double occDot=0.0;
                                                        if(contractPureGroundClippedV5(ti,regClip,fLeft,fRight,fBottom,fTop,occDot)) {
                                                            tiVals[s]=gsPtr[ti]-occDot;
                                                            continue;
                                                        }
                                                    }
                                                    ++stArr[s].regions;++stArr[s].requests;
                                                    const std::array<double,4> region{{tr->x[ti]-0.5*qs[4],tr->x[ti]+0.5*qs[4],tr->y[ti]-0.5*qs[5],tr->y[ti]+0.5*qs[5]}};
                                                    const conic_moments_v4::Bank* bk=(s==12u)?bP6.get():bM6.get();
                                                    const std::vector<double>* fl=(s==12u)?fullP6:fullM6;
                                                    if(bCur&&bk&&eligible(region)) {
                                                        baseRegion=region;
                                                        extraSlots[nExtra]=s;extraBanks[nExtra]=bk;extraFulls[nExtra]=fl;extraSubs[nExtra]=gsPtr;
                                                        ++nExtra;
                                                    } else {
                                                        if(!evalSingleSlotFallback(s,ti,region,colW,bk,fl,gsPtr,tiVals[s]))break;
                                                    }
                                                }
                                                if((nBatch>0u||nExtra>0u)&&!stopEarly.load(std::memory_order_relaxed)) {
                                                    const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                                                    const bool ok=(nExtra>0u)
                                                        ?bCur->evaluateFastContractBatchPlusBanksV5(
                                                            batchRegions.data(),nBatch,baseRegion,
                                                            extraBanks.data(),nExtra,colW,
                                                            batchDots.data(),batchErrs.data(),
                                                            extraDots.data(),extraErrs.data(),extraOk.data())
                                                        :bCur->evaluateFastContractBatchV5(
                                                            batchRegions.data(),nBatch,colW,batchDots.data(),batchErrs.data());
                                                    if(ok) {
                                                        unsigned okCount=nBatch;
                                                        for(unsigned ei=0u;ei<nExtra;++ei)if(extraOk[ei])++okCount;
                                                        const double dtUs=(profile.enabled&&okCount>0u)
                                                            ?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count()/static_cast<double>(okCount):0.0;
                                                        for(unsigned bi=0u;bi<nBatch;++bi) {
                                                            const unsigned s=batchSlots[bi];
                                                            tiVals[s]=subCurPtr[ti]-batchDots[bi];
                                                            ++stArr[s].fields;stArr[s].maximumError=std::max(stArr[s].maximumError,batchErrs[bi]);
                                                            if(profile.enabled)stArr[s].renderUs+=dtUs;
                                                        }
                                                        for(unsigned ei=0u;ei<nExtra;++ei) {
                                                            const unsigned s=extraSlots[ei];
                                                            if(extraOk[ei]) {
                                                                tiVals[s]=extraSubs[ei][ti]-extraDots[ei];
                                                                ++stArr[s].fields;stArr[s].maximumError=std::max(stArr[s].maximumError,extraErrs[ei]);
                                                                if(profile.enabled)stArr[s].renderUs+=dtUs;
                                                            } else {
                                                                if(!evalSingleSlotFallback(s,ti,baseRegion,colW,extraBanks[ei],extraFulls[ei],extraSubs[ei],tiVals[s]))break;
                                                            }
                                                        }
                                                    } else {
                                                        for(unsigned bi=0u;bi<nBatch;++bi) {
                                                            const unsigned s=batchSlots[bi];
                                                            if(!evalSingleSlotFallback(s,ti,batchRegions[bi],colW,bCur.get(),fullCur,subCurPtr,tiVals[s]))break;
                                                        }
                                                        for(unsigned ei=0u;ei<nExtra;++ei) {
                                                            if(stopEarly.load(std::memory_order_relaxed))break;
                                                            const unsigned s=extraSlots[ei];
                                                            if(!evalSingleSlotFallback(s,ti,baseRegion,colW,extraBanks[ei],extraFulls[ei],extraSubs[ei],tiVals[s]))break;
                                                        }
                                                    }
                                                }
                                                for(unsigned s=0u;s<14u;++s)if(slotMode[s]==2u)jacSubPhaseValsV5[s*samples+ti]=tiVals[s];
                                            }
                                        } catch(...) {
                                            slotErrors[worker]=std::current_exception();
                                        }
                                    };
                                    runPoolOrSerial(infoWorkers,runPhases);
                                    for(unsigned i=0;i<warmEntryCount;++i)warmEntries[i]->markWarmedRange(warmRanges[i].first,warmRanges[i].second);
                                    for(const auto& err:slotErrors)if(err)std::rethrow_exception(err);
                                    for(unsigned s=0u;s<14u;++s) {
                                        if(slotMode[s]!=2u)continue;
                                        const double* subSrc=jacSubPhaseValsV5.data()+s*samples;
                                        for(unsigned j=0u;j<count;++j) {
                                            double sum=0.0;
                                            const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                                            for(unsigned k=0u;k<p.exposureSamples;++k)sum+=subSrc[baseTi+k];
                                            jacSlotUV5[s][j]=sum;
                                        }
                                    }
                                    bool anyWRefused=false;
                                    for(unsigned w=0u;w<infoWorkers;++w) {
                                        if(wRefused[w])anyWRefused=true;
                                        for(unsigned s=0u;s<14u;++s) {
                                            slotStats[s].regions+=wStats[w][s].regions;
                                            slotStats[s].requests+=wStats[w][s].requests;
                                            slotStats[s].fields+=wStats[w][s].fields;
                                            slotStats[s].fallbacks+=wStats[w][s].fallbacks;
                                            slotStats[s].accelerated+=wStats[w][s].accelerated;
                                            slotStats[s].native+=wStats[w][s].native;
                                            slotStats[s].renderUs+=wStats[w][s].renderUs;
                                            slotStats[s].maximumError=std::max(slotStats[s].maximumError,wStats[w][s].maximumError);
                                        }
                                    }
                                    if(anyWRefused) {
                                        for(unsigned s=0u;s<14u;++s)if(slotMode[s]==2u){slotRefused[s]=true;slotMode[s]=3u;}
                                    }
                                }
                                for(unsigned s=0u;s<14u;++s) {
                                    if(slotMode[s]==3u)continue;
                                    auto& uVec=jacSlotUV5[s];
                                    if(slotMode[s]==2u) {
                                        double previous=0.0;
                                        for(auto& val:uVec){previous+=alpha*(val-previous);val=previous;}
                                        project(uVec,optics.nuisance);
                                    }
                                    const double d=effectiveSource(slotShapes[s],slotSourceRel[s],fit);
                                    slotPreds[s].resize(count);
                                    const double* p0=uVec.data();
                                    const double* p1=slotTrajs[s]->projectedSource.data();
                                    double* dst=slotPreds[s].data();
                                    for(unsigned j=0u;j<count;++j)dst[j]=fit.background*p0[j]+d*p1[j];
                                    slotOk[s]=true;
                                }
                            } else {
                                std::atomic<std::size_t> nextWarm{0u};
                                std::atomic<unsigned> nextSlot{0u};
                                const auto runInfo=[&](unsigned worker) noexcept {
                                    try {
                                        while(true) {
                                            const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                                            if(wi>=warmTasks.size())break;
                                            warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                                        }
                                        auto& ws=phaseWorkspacesV5[worker];
                                        auto& scratch=jacScratchV5[worker];
                                        while(true) {
                                            const unsigned s=nextSlot.fetch_add(1u,std::memory_order_relaxed);
                                            if(s>=14u)break;
                                            const bool isP6=(s==12u),isM6=(s==13u);
                                            const Ground& g=isP6?*gP6:(isM6?*gM6:*gCur);
                                            const std::vector<double>* fl=isP6?fullP6:(isM6?fullM6:fullCur);
                                            const std::vector<double>* gs=isP6?subP6:(isM6?subM6:subCur);
                                            const conic_moments_v4::Bank* bk=isP6?bP6.get():(isM6?bM6.get():bCur.get());
                                            slotOk[s]=evaluateInfoSlotV5(slotShapes[s],*slotTrajs[s],g,fit,fl,gs,bk,ws,scratch,
                                                slotPreds[s],slotRefused[s],slotFallback[s],slotStats[s]);
                                        }
                                    } catch(...) {
                                        slotErrors[worker]=std::current_exception();
                                    }
                                };
                                runPoolOrSerial(infoWorkers,runInfo);
                                for(unsigned i=0;i<warmEntryCount;++i)warmEntries[i]->markWarmedRange(warmRanges[i].first,warmRanges[i].second);
                                for(const auto& err:slotErrors)if(err)std::rethrow_exception(err);
                            }
                            const double infoWallUs=profile.enabled?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tInfo0).count():0.0;
                            bool anyFallback=false,anyRefused=false,allOk=true;
                            for(unsigned s=0;s<14u;++s) {
                                if(slotFallback[s])anyFallback=true;
                                if(slotRefused[s])anyRefused=true;
                                if(!slotOk[s])allOk=false;
                            }
                            if(!anyFallback) {
                                ranFastInfo=true;
                                for(unsigned s=0;s<14u;++s) {
                                    ++diagnostic.basisEvaluations;
                                    diagnostic.regionalFields+=slotStats[s].regions;
                                    if(profile.enabled) {
                                        profile.conicRequests+=slotStats[s].requests;
                                        profile.conicFields+=slotStats[s].fields;
                                        profile.conicFallbacks+=slotStats[s].fallbacks;
                                        profile.parallelFields+=slotStats[s].regions;
                                        profile.conicRenderUs+=slotStats[s].renderUs;
                                        profile.regionalAccelerated+=slotStats[s].accelerated;
                                        profile.regionalNative+=slotStats[s].native;
                                        profile.conicMaximumError=std::max(profile.conicMaximumError,slotStats[s].maximumError);
                                    }
                                }
                                if(profile.enabled) {
                                    profile.calls[LocalProfile::BasisWork]+=14u;
                                    profile.micros[LocalProfile::BasisWork]+=infoWallUs;
                                    profile.micros[LocalProfile::Regional]+=infoWallUs;
                                    ++profile.parallelBatches;
                                    profile.parallelWorkersPeak=std::max<std::size_t>(profile.parallelWorkersPeak,infoWorkers);
                                }
                                if(anyRefused){diagnostic.refusal=22;return std::nullopt;}
                                if(!allOk)return std::nullopt;
                            }
                        }
                    }
                }
            }
        }
        if(!ranFastInfo) {
            const auto fillPrediction=[&](const Shape& shape,std::vector<double>& out)->bool {
                BasisView view;if(!basisView(shape,branch,view))return false;
                const double d=effectiveSource(shape,view.sourceRelativeGround,fit);
                const double* p0=view.proj0->data();
                const double* p1=view.proj1->data();
                out.resize(count);
                double* dst=out.data();
                for(unsigned j=0;j<count;++j)dst[j]=fit.background*p0[j]+d*p1[j];
                return true;
            };
            for(unsigned coordinate=0;coordinate<7;++coordinate) {
                if(!(coordDivisor[coordinate]>0))return std::nullopt;
                if(!fillPrediction(slotShapes[2*coordinate],slotPreds[2*coordinate])||
                   !fillPrediction(slotShapes[2*coordinate+1],slotPreds[2*coordinate+1]))return std::nullopt;
                if(coordinate<4&&modeCache) {
                    slotTrajs[2*coordinate]=prepare(slotShapes[2*coordinate],branch);
                    slotTrajs[2*coordinate+1]=prepare(slotShapes[2*coordinate+1],branch);
                }
            }
        }
        return finalizeInformationFromPreds(q,branch,*baseView.proj0,*baseView.proj1,slotShapes,coordDivisor,slotTrajs,slotPreds);
    }

    // Cascaded multi-bank certified subset refusal across <= 128 straddling cutoffs
    // of one trajectory, reusing all evaluated subset subexposures in solveTileBatchV5.
    void batchSubsetRefusalTileV5(const Shape& geomShape,unsigned branch,const Trajectory* baseTraj,
        const std::vector<double>& candCuts,double maximumCost,
        std::vector<unsigned char>& outRefused,std::vector<double>& outSubVals,
        std::vector<unsigned char>& outPhaseDone) {
        const std::size_t mCount=candCuts.size();
        outRefused.assign(mCount,0u);
        outPhaseDone.assign(count,0u);
        outSubVals.clear();
        if(mCount<2u||mCount>128u||!baseTraj||baseTraj->path.stationary||
           !(geomShape[4]>0.0&&geomShape[5]>0.0)||!(maximumCost>=0.0)||!std::isfinite(maximumCost)||
           !colReticleV5Ptr||!colReticleV5Ptr->ready||exactCalibration)return;
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        if(baseTraj->x.size()!=samples)return;
        prepareSubsetMaps();
        if(subsetMaps.empty())return;
        LocalTimer timer(&profile,LocalProfile::SubsetWork);

        // Validate every required region once across the trajectory (mirrors certifiedModeRefusal).
        const double halfW=0.5*geomShape[4],halfH=0.5*geomShape[5];
        double invalidMinLevel=infinity;
        for(std::size_t ti=0u;ti<samples;++ti) {
            const double x0=baseTraj->x[ti]-halfW,x1=baseTraj->x[ti]+halfW;
            const double y0=baseTraj->y[ti]-halfH,y1=baseTraj->y[ti]+halfH;
            if(!std::isfinite(x0)||!std::isfinite(x1)||!std::isfinite(y0)||!std::isfinite(y1)||
               std::abs(x0)>1.55||std::abs(x1)>1.55||std::abs(y0)>1.55||std::abs(y1)>1.55||
               !(x1>x0)||!(y1>y0)) {
                if(baseTraj->levelMin[ti]<invalidMinLevel)invalidMinLevel=baseTraj->levelMin[ti];
            }
        }
        std::vector<unsigned char> alive(mCount,0u);
        std::vector<double> activeCutsForPrep;
        activeCutsForPrep.reserve(mCount);
        for(std::size_t m=0u;m<mCount;++m) {
            const double cut=candCuts[m];
            Shape q=geomShape;q[6]=cut;
            if(!valid(q))continue;
            if(lastBasis&&lastShape&&exactCoordinates(*lastShape,q)&&lastBranch==branch)continue;
            if(!(baseTraj->minimumLevel<cut&&baseTraj->maximumLevel>=cut))continue;
            if(invalidMinLevel<cut)continue;
            if(!calibration(cut))continue;
            alive[m]=1u;
            activeCutsForPrep.push_back(cut);
        }
        if(activeCutsForPrep.empty())return;
        prepareGroundFieldsOnlyBatchV5(activeCutsForPrep);

        std::vector<const std::vector<double>*> fullPtrs(mCount,nullptr);
        std::vector<GroundSubCache*> subEntries(mCount,nullptr);
        std::vector<std::shared_ptr<conic_moments_v4::Bank>> bankHolders(mCount);
        std::vector<const conic_moments_v4::Bank*> bankPtrs(mCount,nullptr);
        const bool canShareSub=(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u);
        for(std::size_t m=0u;m<mCount;++m) {
            if(!alive[m])continue;
            const double cut=candCuts[m];
            const std::vector<double>* fl=groundField(cut);
            if(!fl){alive[m]=0u;continue;}
            bool foundSub=false;
            for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cut)){foundSub=true;break;}
            if(!foundSub) {
                std::vector<double> cachedSub;
                bool hitShared=false;
                if(canShareSub) {
                    const auto sk=SharedGroundSubCacheV5::makeKey(colReticleV5Ptr,p,count,forward,up,cut);
                    hitShared=SharedGroundSubCacheV5::lookup(sk,cachedSub)&&cachedSub.size()==samples;
                }
                if(groundSubCacheV5.size()>=activeMaxPhaseBanksV5())groundSubCacheV5.pop_back();
                if(hitShared) {
                    groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{cut,std::move(cachedSub),{},true});
                } else {
                    groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{cut,std::vector<double>(samples,0.0),std::vector<unsigned char>(samples,0u),false});
                }
            }
            // Attach already-cached banks, or create banks up-front for wide boxes (>2*pitch)
            // where Bank multi-cutoff batching beats zero-bank direct GL even on Stage 0.
            for(const auto& bItem:phaseBankCacheV5) {
                if(exactScalar(bItem.cutoff,cut)){bankHolders[m]=bItem.bank;bankPtrs[m]=bItem.bank.get();break;}
            }
            if(!bankPtrs[m]&&geomShape[4]>2.0*p.pixelPitchRad) {
                bankHolders[m]=getOrCreatePhaseBankV5(cut);
                bankPtrs[m]=bankHolders[m].get();
            }
        }
        std::vector<const std::vector<double>*> subPtrs(mCount,nullptr);
        for(std::size_t m=0u;m<mCount;++m) {
            if(!alive[m])continue;
            const double cut=candCuts[m];
            for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cut)){fullPtrs[m]=&e.field;break;}
            for(auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cut)){subEntries[m]=&e;subPtrs[m]=&e.subexposure;break;}
            if(!fullPtrs[m]||!subPtrs[m])alive[m]=0u;
        }

        const double sigma=p.psfSigmaRad;
        const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
        const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
        const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
        const double areaScale=(geomShape[4]*geomShape[5])/pixelArea;
        const auto nativeForward=unit(forward),nativeUp=unit(up);
        auto nativeRight=unit(cross(nativeForward,nativeUp));
        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
        const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
        const auto eligible=[&](const std::array<double,4>& region) noexcept {
            const double lE=std::max(fLeft,region[0]),rE=std::min(fRight,region[1]);
            const double bE=std::max(fBottom,region[2]),tE=std::min(fTop,region[3]);
            if(!(rE>lE)||!(tE>bE))return true;
            const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
            const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
            const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
            return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
        };

        outSubVals.assign(mCount*samples,0.0);
        const bool hasSubSource=(baseTraj->subexposureSource.size()==samples);
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?maxW:1u;
        const auto& sourceProjected=baseTraj->projectedSource;
        const double beta=1-alpha,tiny=std::numeric_limits<double>::denorm_min();
        const double lop=upperPositive(std::sqrt(1+static_cast<long double>(beta)*beta));
        const double sourceNorm=vectorUpper(sourceProjected);
        const auto fullNorm=std::sqrt((static_cast<long double>(maximumCost)+count*tiny)/(1-roundGamma(2*count+8)));

        std::vector<unsigned char> itemFailed(mCount,0u);
        std::size_t stageIdx=0u;
        for(const auto& map:subsetMaps) {
            const bool isStage0=(stageIdx++==0u);
            std::vector<std::size_t> aliveList;
            aliveList.reserve(mCount);
            for(std::size_t m=0u;m<mCount;++m)if(alive[m]&&!itemFailed[m])aliveList.push_back(m);
            if(aliveList.empty())break;
            // For Stage 1+ survivors that still have no bank, create their banks now
            // (or stay zero-bank if box is narrow and direct GL is cheaper).
            if(!isStage0&&geomShape[4]>1.5*p.pixelPitchRad) {
                for(const std::size_t m:aliveList) {
                    if(!bankPtrs[m]) {
                        bankHolders[m]=getOrCreatePhaseBankV5(candCuts[m]);
                        bankPtrs[m]=bankHolders[m].get();
                    }
                }
            }
            std::vector<std::size_t> newTis;
            newTis.reserve(map.phases.size()*p.exposureSamples);
            for(const unsigned j:map.phases) {
                if(j>=count||outPhaseDone[j])continue;
                for(unsigned k=0u;k<p.exposureSamples;++k)
                    newTis.push_back(static_cast<std::size_t>(j)*p.exposureSamples+k);
            }
            if(!newTis.empty()) {
                // Lazily compute groundSub[ti] ONLY for this stage's newTis across alive cutoffs!
                std::vector<std::size_t> needSubM;
                needSubM.reserve(aliveList.size());
                for(const std::size_t m:aliveList) {
                    auto* se=subEntries[m];
                    if(!se||se->allKnown)continue;
                    bool anyMiss=false;
                    for(const std::size_t ti:newTis)if(ti>=se->tiKnown.size()||!se->tiKnown[ti]){anyMiss=true;break;}
                    if(anyMiss)needSubM.push_back(m);
                }
                if(!needSubM.empty()) {
                    std::atomic<std::size_t> nextSubI{0u};
                    const unsigned subW=std::min(workers,static_cast<unsigned>(needSubM.size()));
                    const auto runLazySub=[&](unsigned) noexcept {
                        while(true) {
                            const std::size_t idx=nextSubI.fetch_add(1u,std::memory_order_relaxed);
                            if(idx>=needSubM.size())break;
                            const std::size_t m=needSubM[idx];
                            computeGroundSubForTisSerialV5(*fullPtrs[m],newTis,subEntries[m]->subexposure,subEntries[m]->tiKnown);
                        }
                    };
                    runPoolOrSerial(subW,runLazySub);
                }
                // Warm only columns touched by this stage's phases across alive banks.
                double minX=infinity,maxX=-infinity;
                for(const std::size_t ti:newTis) {
                    if(baseTraj->x[ti]<minX)minX=baseTraj->x[ti];
                    if(baseTraj->x[ti]>maxX)maxX=baseTraj->x[ti];
                }
                struct WarmTask {const conic_moments_v4::Bank* bank;unsigned col;};
                std::vector<WarmTask> warmTasks;
                std::vector<std::tuple<CachedPhaseBank*,unsigned,unsigned>> warmRanges;
                if(minX<=maxX) {
                    const double rLeft=std::max(fLeft,minX-halfW),rRight=std::min(fRight,maxX+halfW);
                    unsigned cBegin=p.width,cEnd=0u;
                    for(unsigned col=0u;col<p.width;++col) {
                        const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                        const double cL=std::max(rLeft,std::max(-1.55,px0-margin));
                        const double cR=std::min(rRight,std::min(1.55,px1+margin));
                        if(cR>cL){if(col<cBegin)cBegin=col;cEnd=col+1u;}
                    }
                    if(cBegin<cEnd) {
                        for(const std::size_t m:aliveList) {
                            if(!bankPtrs[m])continue;
                            CachedPhaseBank* entry=nullptr;
                            for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,candCuts[m])){entry=&item;break;}
                            for(unsigned col=cBegin;col<cEnd;++col)
                                if(!entry||!entry->columnWarmed(col))warmTasks.push_back({bankPtrs[m],col});
                            if(entry)warmRanges.emplace_back(entry,cBegin,cEnd);
                        }
                    }
                }
                std::vector<std::atomic<unsigned char>> stageFail(mCount);
                for(std::size_t m=0u;m<mCount;++m)stageFail[m].store(itemFailed[m],std::memory_order_relaxed);
                std::array<JacSlotStats,maximumPhaseWorkersV5> wStats{};
                std::array<std::exception_ptr,maximumPhaseWorkersV5> wErrors{};
                std::atomic<std::size_t> nextWarm{0u};
                std::atomic<std::size_t> nextIdx{0u};
                const unsigned stageWorkers=std::min(workers,static_cast<unsigned>(std::max<std::size_t>(1u,newTis.size()+warmTasks.size())));
                const auto runStage=[&](unsigned worker) noexcept {
                    try {
                        while(true) {
                            const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                            if(wi>=warmTasks.size())break;
                            warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                        }
                        auto& ws=phaseWorkspacesV5[worker];
                        auto& st=wStats[worker];
                        const auto evalFb=[&](std::size_t m,std::size_t ti,const std::array<double,4>& region,
                            const conic_moments_v4::ColumnWeightsView& colW,double& outVal) -> bool {
                            const conic_moments_v4::Bank* bk=bankPtrs[m];
                            const std::vector<double>* fl=fullPtrs[m];
                            const double* gsPtr=subPtrs[m]->data();
                            const double* occPtr=nullptr;
                            std::optional<std::vector<double>> fbOcc;
                            if(bk&&eligible(region)) {
                                double occDot=0.0,maxErr=0.0;
                                if(bk->evaluateFastContractV5(region,colW,occDot,maxErr)) {
                                    ++st.fields;st.maximumError=std::max(st.maximumError,maxErr);
                                    outVal=gsPtr[ti]-occDot;return true;
                                }
                                if(bk->evaluateFastIntoV5(region,ws)&&ws.field.size()==pixels) {
                                    ++st.fields;st.maximumError=std::max(st.maximumError,ws.maxError);
                                    occPtr=ws.field.data();
                                }
                            }
                            if(!occPtr) {
                                ++st.fallbacks;bool acc=false;
                                fbOcc=ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,candCuts[m],region,[&](){return fl;},&acc);
                                if(acc)++st.accelerated;else ++st.native;
                                if(fbOcc)occPtr=fbOcc->data();
                            }
                            if(!occPtr){stageFail[m].store(1u,std::memory_order_relaxed);return false;}
                            double val=0.0;const double* fullPtr=fl->data();
                            if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                                const std::size_t bIdx=(*sparseOffsetV5Ptr)[ti],eIdx=(*sparseOffsetV5Ptr)[ti+1];
                                accumulateSparseDiffV5(val,fullPtr,occPtr,sparsePixelV5Ptr->data(),
                                    sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),bIdx,eIdx,pixelArea,invExposureV5);
                            } else {
                                const double* wPtr=optics.timeWeights.data()+ti*pixels;
                                const double* sPtr=optics.solidAngles.data();
                                for(std::size_t i=0u;i<pixels;++i) {
                                    const double fld=fullPtr[i]-occPtr[i];
                                    if(fld!=0.0)val+=fld*sPtr[i]*wPtr[i]/pixelArea/p.exposureSamples;
                                }
                            }
                            outVal=val;return true;
                        };
                        std::array<std::size_t,128> actIdx{};
                        std::array<const conic_moments_v4::Bank*,128> actBanks{};
                        std::array<double,128> actDots{},actErrs{};
                        std::array<unsigned char,128> actOks{};
                        while(true) {
                            const std::size_t idx=nextIdx.fetch_add(1u,std::memory_order_relaxed);
                            if(idx>=newTis.size())break;
                            const std::size_t ti=newTis[idx];
                            const double xi=baseTraj->x[ti],yi=baseTraj->y[ti];
                            const double lv0=baseTraj->levelMin[ti],lv1=baseTraj->levelMax[ti];
                            const std::array<double,4> baseRegion{{xi-halfW,xi+halfW,yi-halfH,yi+halfH}};
                            const bool insideField=(xi-halfW>=fLeft&&xi+halfW<=fRight&&yi-halfH>=fBottom&&yi+halfH<=fTop);
                            bool haveClipDot=false,clipDotOk=false;double clipDotVal=0.0;
                            const auto colW=colReticleV5Ptr->view(ti);
                            const bool regElig=eligible(baseRegion);
                            unsigned nAct=0u;
                            for(const std::size_t m:aliveList) {
                                if(stageFail[m].load(std::memory_order_relaxed))continue;
                                const double cut=candCuts[m];
                                const double* gsPtr=subPtrs[m]->data();
                                if(lv0>=cut){outSubVals[m*samples+ti]=gsPtr[ti];continue;}
                                if(hasSubSource&&lv1<cut) {
                                    if(insideField){outSubVals[m*samples+ti]=gsPtr[ti]-areaScale*baseTraj->subexposureSource[ti];continue;}
                                    if(!haveClipDot){clipDotOk=contractPureGroundClippedV5(ti,baseRegion,fLeft,fRight,fBottom,fTop,clipDotVal);haveClipDot=true;}
                                    if(clipDotOk){outSubVals[m*samples+ti]=gsPtr[ti]-clipDotVal;continue;}
                                }
                                ++st.regions;++st.requests;
                                if(bankPtrs[m]) {
                                    actIdx[nAct]=m;actBanks[nAct]=bankPtrs[m];++nAct;
                                } else if(regElig) {
                                    const double occDot=evaluateDirectOccDotV5(colW,aa,bb,cc,fLeft,fRight,fBottom,fTop,
                                        baseRegion[0],baseRegion[1],baseRegion[2],baseRegion[3],cut);
                                    outSubVals[m*samples+ti]=gsPtr[ti]-occDot;
                                    ++st.fields;
                                } else {
                                    double v=0.0;
                                    if(evalFb(m,ti,baseRegion,colW,v))outSubVals[m*samples+ti]=v;
                                }
                            }
                            if(nAct==0u)continue;
                            if(regElig) {
                                const bool ok=conic_moments_v4::Bank::evaluateFastContractBatchMultiBanksV5(
                                    &baseRegion,1u,actBanks.data(),nullptr,nAct,nullptr,nullptr,0u,colW,
                                    actDots.data(),actErrs.data(),actOks.data(),nullptr,nullptr,nullptr);
                                for(unsigned ai=0u;ai<nAct;++ai) {
                                    const std::size_t m=actIdx[ai];
                                    if(ok&&actOks[ai]) {
                                        outSubVals[m*samples+ti]=subPtrs[m]->data()[ti]-actDots[ai];
                                        ++st.fields;st.maximumError=std::max(st.maximumError,actErrs[ai]);
                                    } else {
                                        double v=0.0;
                                        if(evalFb(m,ti,baseRegion,colW,v))outSubVals[m*samples+ti]=v;
                                    }
                                }
                            } else {
                                for(unsigned ai=0u;ai<nAct;++ai) {
                                    const std::size_t m=actIdx[ai];
                                    double v=0.0;
                                    if(evalFb(m,ti,baseRegion,colW,v))outSubVals[m*samples+ti]=v;
                                }
                            }
                        }
                    } catch(...) {
                        wErrors[worker]=std::current_exception();
                    }
                };
                runPoolOrSerial(stageWorkers,runStage);
                for(const auto& wr:warmRanges)std::get<0>(wr)->markWarmedRange(std::get<1>(wr),std::get<2>(wr));
                for(const auto& err:wErrors)if(err)std::rethrow_exception(err);
                for(std::size_t m=0u;m<mCount;++m)if(stageFail[m].load(std::memory_order_relaxed))itemFailed[m]=1u;
                for(unsigned w=0u;w<stageWorkers;++w) {
                    diagnostic.regionalFields+=wStats[w].regions;
                    if(profile.enabled) {
                        profile.conicRequests+=wStats[w].requests;profile.conicFields+=wStats[w].fields;
                        profile.conicFallbacks+=wStats[w].fallbacks;profile.parallelFields+=wStats[w].regions;
                        profile.regionalAccelerated+=wStats[w].accelerated;profile.regionalNative+=wStats[w].native;
                        profile.conicMaximumError=std::max(profile.conicMaximumError,wStats[w].maximumError);
                    }
                }
                for(const unsigned j:map.phases)if(j<count)outPhaseDone[j]=1u;
            }
            const auto rows=map.phases.size();if(rows==0u||rows>count)continue;
            std::vector<double> sourceInput(rows);
            for(std::size_t row=0u;row<rows;++row) {
                const auto j=map.phases[row];
                sourceInput[row]=std::fma(-beta,sourceProjected[j-1u],sourceProjected[j]);
            }
            const auto apply=[&](const std::vector<double>& values) {
                std::vector<double> result(rows,0.0);
                for(std::size_t row=0u;row<rows;++row)
                    for(std::size_t col=0u;col<rows;++col)result[row]+=map.matrix[row][col]*values[col];
                return result;
            };
            const std::vector<double> colSrc=apply(sourceInput);
            const double sourceInputNorm=vectorUpper(sourceInput);
            const double poleError=upperPositive(std::sqrt(static_cast<long double>(rows))*roundGamma(20)*polePhaseBound+16*static_cast<double>(rows)*tiny);
            const double projectionError=upperPositive(projectionRoundFactor*backgroundNormBound+4*static_cast<double>(count*optics.nuisance.size())*tiny*(1+projectionRoundFactor));
            const double projectedNorm=upperPositive((1+projectionRoundFactor)*backgroundNormBound);
            const double sourceError=upperPositive(map.operatorBound*(roundGamma(2)*sourceInputNorm+lop*roundGamma(5)*sourceNorm+static_cast<double>(rows)*tiny)+
                roundGamma(2*rows+4)*map.matrixNorm*sourceInputNorm+static_cast<double>(rows*rows)*tiny);
            const double allowed=upperPositive(map.operatorBound*lop*fullNorm);
            std::vector<double> input(rows);
            for(const std::size_t m:aliveList) {
                if(itemFailed[m])continue;
                if(profile.enabled)++profile.subsetChecks;
                const double* src=outSubVals.data()+m*samples;
                for(std::size_t row=0u;row<rows;++row) {
                    const auto j=map.phases[row];
                    double sum=0.0;
                    const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                    for(unsigned k=0u;k<p.exposureSamples;++k)sum+=src[baseTi+k];
                    input[row]=alpha*sum;
                }
                const double inputNorm=vectorUpper(input);
                const double backgroundError=upperPositive(map.operatorBound*(poleError+lop*(projectionError+roundGamma(5)*projectedNorm))+
                    map.coefficientLeak+roundGamma(2*rows+4)*map.matrixNorm*inputNorm+static_cast<double>(rows*rows)*tiny);
                std::array<std::vector<double>,2> columns{{apply(input),colSrc}};
                if(certifiedSubsetRefusalV2(map.target,std::move(columns),map.targetError,{{backgroundError,sourceError}},allowed)) {
                    if(profile.enabled)++profile.subsetRefusals;
                    outRefused[m]=1u;
                    alive[m]=0u;
                }
            }
        }
        for(std::size_t m=0u;m<mCount;++m) {
            if(outRefused[m]==0u&&(!alive[m]||itemFailed[m]))outRefused[m]=2u;
        }
        if(profile.enabled) {
            for(std::size_t m=0u;m<mCount;++m)if(alive[m]&&!itemFailed[m])++profile.subsetFallbacks;
        }
    }

    struct TileSolveResultV5 {
        bool valid=false,refused=false;
        Fit fit{};
        std::vector<double> raw0,proj0;
    };

    void solveTileBatchV5(const Shape& geomShape,unsigned branch,const Trajectory* baseTraj,
        const std::vector<double>& cutoffsIn,std::vector<TileSolveResultV5>& outResults,
        const std::vector<double>* precompSubVals=nullptr,
        const std::vector<unsigned char>* precompPhaseDone=nullptr,
        const std::vector<std::size_t>* precompIdxMap=nullptr) {
        const std::size_t mCount=cutoffsIn.size();
        outResults.clear();
        outResults.resize(mCount);
        if(mCount==0u||mCount>128u||!baseTraj||baseTraj->path.stationary||
           !(geomShape[4]>0.0&&geomShape[5]>0.0)||!colReticleV5Ptr||!colReticleV5Ptr->ready||exactCalibration)return;
        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        if(baseTraj->x.size()!=samples)return;
        prepareGroundFieldsBatchV5(cutoffsIn);

        std::vector<const std::vector<double>*> fullPtrs(mCount,nullptr);
        std::vector<const std::vector<double>*> subPtrs(mCount,nullptr);
        std::vector<std::shared_ptr<conic_moments_v4::Bank>> bankHolders(mCount);
        std::vector<const conic_moments_v4::Bank*> bankPtrs(mCount,nullptr);
        std::vector<unsigned char> itemReady(mCount,0u);
        for(std::size_t m=0u;m<mCount;++m) {
            const double cut=cutoffsIn[m];
            const Ground* g=calibration(cut,false);
            if(!g)continue;
            const std::vector<double>* fl=groundField(cut);
            if(!fl)continue;
            (void)groundSubexposuresV5(cut,*fl);
            const auto findFull=[&](double cVal) -> const std::vector<double>* {
                for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cVal))return &e.field;
                return nullptr;
            };
            const auto findSub=[&](double cVal) -> const std::vector<double>* {
                for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cVal))return &e.subexposure;
                return nullptr;
            };
            fullPtrs[m]=findFull(cut);
            subPtrs[m]=findSub(cut);
            bankHolders[m]=getOrCreatePhaseBankV5(cut);
            bankPtrs[m]=bankHolders[m].get();
            if(fullPtrs[m]&&subPtrs[m]&&bankPtrs[m])itemReady[m]=1u;
        }
        // Re-resolve pointers after all groundField/groundSubexposuresV5 insertions.
        for(std::size_t m=0u;m<mCount;++m) {
            if(!itemReady[m])continue;
            const double cut=cutoffsIn[m];
            fullPtrs[m]=nullptr;subPtrs[m]=nullptr;
            for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cut)){fullPtrs[m]=&e.field;break;}
            for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cut)){subPtrs[m]=&e.subexposure;break;}
            if(!fullPtrs[m]||!subPtrs[m])itemReady[m]=0u;
        }

        const double sigma=p.psfSigmaRad;
        const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
        const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
        const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
        const double halfW=0.5*geomShape[4],halfH=0.5*geomShape[5];
        const double areaScale=(geomShape[4]*geomShape[5])/pixelArea;

        struct WarmTask {const conic_moments_v4::Bank* bank;unsigned col;};
        std::vector<WarmTask> warmTasks;
        std::vector<std::tuple<CachedPhaseBank*,unsigned,unsigned>> warmRanges;
        double minX=infinity,maxX=-infinity;
        for(std::size_t ti=0u;ti<samples;++ti) {
            if(baseTraj->x[ti]<minX)minX=baseTraj->x[ti];
            if(baseTraj->x[ti]>maxX)maxX=baseTraj->x[ti];
        }
        if(minX<=maxX) {
            const double rLeft=std::max(fLeft,minX-halfW),rRight=std::min(fRight,maxX+halfW);
            unsigned cBegin=p.width,cEnd=0u;
            for(unsigned col=0u;col<p.width;++col) {
                const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                const double cL=std::max(rLeft,std::max(-1.55,px0-margin));
                const double cR=std::min(rRight,std::min(1.55,px1+margin));
                if(cR>cL){if(col<cBegin)cBegin=col;cEnd=col+1u;}
            }
            if(cBegin<cEnd) {
                for(std::size_t m=0u;m<mCount;++m) {
                    if(!itemReady[m])continue;
                    CachedPhaseBank* entry=nullptr;
                    for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,cutoffsIn[m])){entry=&item;break;}
                    for(unsigned col=cBegin;col<cEnd;++col) {
                        if(!entry||!entry->columnWarmed(col))warmTasks.push_back({bankPtrs[m],col});
                    }
                    if(entry)warmRanges.emplace_back(entry,cBegin,cEnd);
                }
            }
        }

        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?maxW:1u;
        const auto nativeForward=unit(forward),nativeUp=unit(up);
        auto nativeRight=unit(cross(nativeForward,nativeUp));
        if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto nativeVertical=unit(cross(nativeRight,nativeForward));
        const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
        const auto eligible=[&](const std::array<double,4>& region) noexcept {
            const double lE=std::max(fLeft,region[0]),rE=std::min(fRight,region[1]);
            const double bE=std::max(fBottom,region[2]),tE=std::min(fTop,region[3]);
            if(!(rE>lE)||!(tE>bE))return true;
            const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
            const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
            const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
            return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
        };

        std::vector<double> subVals(mCount*samples,0.0);
        std::vector<std::atomic<unsigned char>> itemRefused(mCount);
        for(std::size_t m=0u;m<mCount;++m)itemRefused[m].store(0u,std::memory_order_relaxed);
        std::array<JacSlotStats,maximumPhaseWorkersV5> wStats{};
        std::array<std::exception_ptr,maximumPhaseWorkersV5> wErrors{};
        std::atomic<std::size_t> nextWarm{0u};
        std::atomic<std::size_t> nextTi{0u};
        const bool hasSubSource=(baseTraj->subexposureSource.size()==samples);
        const auto tSolve0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};

        const auto runSolve=[&](unsigned worker) noexcept {
            try {
                while(true) {
                    const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                    if(wi>=warmTasks.size())break;
                    warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                }
                auto& ws=phaseWorkspacesV5[worker];
                auto& st=wStats[worker];
                const auto evalFallback=[&](std::size_t m,std::size_t ti,const std::array<double,4>& region,
                    const conic_moments_v4::ColumnWeightsView& colW,double& outVal) -> bool {
                    const conic_moments_v4::Bank* bk=bankPtrs[m];
                    const std::vector<double>* fl=fullPtrs[m];
                    const double* gsPtr=subPtrs[m]->data();
                    const double* occPtr=nullptr;
                    std::optional<std::vector<double>> fbOcc;
                    if(eligible(region)) {
                        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                        double occDot=0.0,maxErr=0.0;
                        if(bk->evaluateFastContractV5(region,colW,occDot,maxErr)) {
                            if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                            ++st.fields;st.maximumError=std::max(st.maximumError,maxErr);
                            outVal=gsPtr[ti]-occDot;
                            return true;
                        }
                        const bool ok=bk->evaluateFastIntoV5(region,ws);
                        if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                        if(ok&&ws.field.size()==pixels) {
                            ++st.fields;st.maximumError=std::max(st.maximumError,ws.maxError);
                            occPtr=ws.field.data();
                        }
                    }
                    if(!occPtr) {
                        ++st.fallbacks;
                        bool acc=false;
                        fbOcc=ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,cutoffsIn[m],region,[&](){return fl;},&acc);
                        if(acc)++st.accelerated;else ++st.native;
                        if(fbOcc)occPtr=fbOcc->data();
                    }
                    if(!occPtr){itemRefused[m].store(1u,std::memory_order_relaxed);return false;}
                    double val=0.0;
                    const double* fullPtr=fl->data();
                    if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                        const std::size_t bIdx=(*sparseOffsetV5Ptr)[ti],eIdx=(*sparseOffsetV5Ptr)[ti+1];
                        accumulateSparseDiffV5(val,fullPtr,occPtr,
                            sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                            bIdx,eIdx,pixelArea,invExposureV5);
                    } else {
                        const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                        const double* solidPtr=optics.solidAngles.data();
                        for(std::size_t i=0;i<pixels;++i) {
                            const double fld=fullPtr[i]-occPtr[i];
                            if(fld==0.0)continue;
                            val+=fld*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                        }
                    }
                    outVal=val;
                    return true;
                };
                std::array<std::size_t,128> actIdx{};
                std::array<const conic_moments_v4::Bank*,128> actBanks{};
                std::array<double,128> actDots{},actErrs{};
                std::array<unsigned char,128> actOks{};
                const bool hasPrecomp=(precompSubVals&&precompPhaseDone&&precompIdxMap&&
                    precompPhaseDone->size()==count&&precompIdxMap->size()==mCount);
                while(true) {
                    const std::size_t ti=nextTi.fetch_add(1u,std::memory_order_relaxed);
                    if(ti>=samples)break;
                    const bool phasePrecomp=hasPrecomp&&(*precompPhaseDone)[ti/p.exposureSamples];
                    if(phasePrecomp) {
                        bool allPrecomp=true;
                        for(std::size_t m=0u;m<mCount;++m) {
                            if(!itemReady[m])continue;
                            const std::size_t pm=(*precompIdxMap)[m];
                            if(pm!=static_cast<std::size_t>(-1)&&pm*samples+ti<precompSubVals->size()) {
                                subVals[m*samples+ti]=(*precompSubVals)[pm*samples+ti];
                            } else {
                                allPrecomp=false;
                            }
                        }
                        if(allPrecomp)continue;
                    }
                    const double xi=baseTraj->x[ti],yi=baseTraj->y[ti];
                    const double lv0=baseTraj->levelMin[ti],lv1=baseTraj->levelMax[ti];
                    const std::array<double,4> baseRegion{{xi-halfW,xi+halfW,yi-halfH,yi+halfH}};
                    const bool insideField=(xi-halfW>=fLeft&&xi+halfW<=fRight&&yi-halfH>=fBottom&&yi+halfH<=fTop);
                    bool haveClipDot=false,clipDotOk=false;
                    double clipDotVal=0.0;
                    const auto colW=colReticleV5Ptr->view(ti);
                    unsigned nAct=0u;
                    for(std::size_t m=0u;m<mCount;++m) {
                        if(!itemReady[m]||itemRefused[m].load(std::memory_order_relaxed))continue;
                        if(phasePrecomp&&(*precompIdxMap)[m]!=static_cast<std::size_t>(-1)&&
                           (*precompIdxMap)[m]*samples+ti<precompSubVals->size())continue;
                        const double cut=cutoffsIn[m];
                        const double* gsPtr=subPtrs[m]->data();
                        if(lv0>=cut){subVals[m*samples+ti]=gsPtr[ti];continue;}
                        if(hasSubSource&&lv1<cut) {
                            if(insideField) {
                                subVals[m*samples+ti]=gsPtr[ti]-areaScale*baseTraj->subexposureSource[ti];
                                continue;
                            }
                            if(!haveClipDot) {
                                clipDotOk=contractPureGroundClippedV5(ti,baseRegion,fLeft,fRight,fBottom,fTop,clipDotVal);
                                haveClipDot=true;
                            }
                            if(clipDotOk) {
                                subVals[m*samples+ti]=gsPtr[ti]-clipDotVal;
                                continue;
                            }
                        }
                        ++st.regions;++st.requests;
                        actIdx[nAct]=m;
                        actBanks[nAct]=bankPtrs[m];
                        ++nAct;
                    }
                    if(nAct==0u)continue;
                    if(eligible(baseRegion)) {
                        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                        const bool ok=conic_moments_v4::Bank::evaluateFastContractBatchMultiBanksV5(
                            &baseRegion,1u,actBanks.data(),nullptr,nAct,
                            nullptr,nullptr,0u,colW,
                            actDots.data(),actErrs.data(),actOks.data(),
                            nullptr,nullptr,nullptr);
                        const double dtUs=profile.enabled
                            ?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count():0.0;
                        unsigned okCnt=0u;
                        if(ok)for(unsigned ai=0u;ai<nAct;++ai)if(actOks[ai])++okCnt;
                        const double perFieldUs=(profile.enabled&&okCnt>0u)?(dtUs/static_cast<double>(okCnt)):0.0;
                        for(unsigned ai=0u;ai<nAct;++ai) {
                            const std::size_t m=actIdx[ai];
                            if(ok&&actOks[ai]) {
                                subVals[m*samples+ti]=subPtrs[m]->data()[ti]-actDots[ai];
                                ++st.fields;st.maximumError=std::max(st.maximumError,actErrs[ai]);
                                if(profile.enabled)st.renderUs+=perFieldUs;
                            } else {
                                double v=0.0;
                                if(evalFallback(m,ti,baseRegion,colW,v))subVals[m*samples+ti]=v;
                            }
                        }
                    } else {
                        for(unsigned ai=0u;ai<nAct;++ai) {
                            const std::size_t m=actIdx[ai];
                            double v=0.0;
                            if(evalFallback(m,ti,baseRegion,colW,v))subVals[m*samples+ti]=v;
                        }
                    }
                }
            } catch(...) {
                wErrors[worker]=std::current_exception();
            }
        };
        runPoolOrSerial(workers,runSolve);
        const double wallUs=profile.enabled?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tSolve0).count():0.0;
        for(const auto& wr:warmRanges)std::get<0>(wr)->markWarmedRange(std::get<1>(wr),std::get<2>(wr));
        for(const auto& err:wErrors)if(err)std::rethrow_exception(err);

        for(unsigned w=0u;w<workers;++w) {
            diagnostic.regionalFields+=wStats[w].regions;
            if(profile.enabled) {
                profile.conicRequests+=wStats[w].requests;
                profile.conicFields+=wStats[w].fields;
                profile.conicFallbacks+=wStats[w].fallbacks;
                profile.parallelFields+=wStats[w].regions;
                profile.conicRenderUs+=wStats[w].renderUs;
                profile.regionalAccelerated+=wStats[w].accelerated;
                profile.regionalNative+=wStats[w].native;
                profile.conicMaximumError=std::max(profile.conicMaximumError,wStats[w].maximumError);
            }
        }
        if(profile.enabled) {
            profile.calls[LocalProfile::BasisWork]+=mCount;
            profile.micros[LocalProfile::BasisWork]+=wallUs;
            profile.micros[LocalProfile::Regional]+=wallUs;
            ++profile.parallelBatches;
            profile.parallelWorkersPeak=std::max<std::size_t>(profile.parallelWorkersPeak,workers);
        }

        const auto& v=baseTraj->projectedSource;
        const double vv=inner(v,v);
        const double yv=inner(data,v);
        for(std::size_t m=0u;m<mCount;++m) {
            ++diagnostic.basisEvaluations;
            if(!itemReady[m])continue;
            if(itemRefused[m].load(std::memory_order_relaxed)){outResults[m].refused=true;continue;}
            auto& res=outResults[m];
            res.raw0.resize(count);
            const double* src=subVals.data()+m*samples;
            double prev=0.0;
            for(unsigned j=0u;j<count;++j) {
                double sum=0.0;
                const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                for(unsigned k=0u;k<p.exposureSamples;++k)sum+=src[baseTi+k];
                prev+=alpha*(sum-prev);
                res.raw0[j]=prev;
            }
            res.proj0=res.raw0;
            project(res.proj0,optics.nuisance);
            const auto& u=res.proj0;
            const double uu2=inner(u,u),uv=inner(u,v),determinant=uu2*vv-uv*uv;
            if(!(uu2>0)||!(vv>0)||!(determinant>128*epsilon*uu2*vv))continue;
            const double yu=inner(data,u),b=(yu*vv-yv*uv)/determinant,d=(yv*uu2-yu*uv)/determinant;
            Fit fit;fit.cost=0.0;fit.background=b;fit.source=d;
            for(unsigned j=0u;j<count;++j) {
                const double r=data[j]-b*u[j]-d*v[j];
                fit.cost+=r*r;
            }
            if(std::isfinite(fit.cost)&&std::isfinite(b)&&std::isfinite(d)) {
                res.fit=fit;
                res.valid=true;
            }
        }
        (void)branch;
    }

    void informationBatchV5(const Shape& geomShape,unsigned branch,const Trajectory* baseTraj,
        const std::vector<InfoBatchItemV5>& items,
        std::vector<std::optional<Information>>& outInfos,
        std::vector<unsigned char>& outHandled) {
        const std::size_t mCount=items.size();
        outInfos.assign(mCount,std::nullopt);
        outHandled.assign(mCount,0u);
        if(mCount==0u||mCount>128u||!baseTraj||baseTraj->path.stationary||
           !(geomShape[4]>0.0&&geomShape[5]>0.0)||!colReticleV5Ptr||!colReticleV5Ptr->ready||exactCalibration)return;
        LocalTimer timer(&profile,LocalProfile::Information);
        {
            if(evaluateAnalyticInformationBatchV5(geomShape,branch,baseTraj,items,outInfos,outHandled)) {
                return;
            }
        }

        const Shape baseSquared=squared(geomShape);
        std::array<Shape,14> geomSlotShapes{};
        std::array<double,7> baseDivisor{};
        for(unsigned coordinate=0u;coordinate<6u;++coordinate) {
            const double step=coordinate<4u?p.pixelPitchRad/1024:pixelArea/1024;
            auto plus=baseSquared,minus=baseSquared;
            plus[coordinate]+=step;minus[coordinate]-=step;
            if(coordinate==4u||coordinate==5u)minus[coordinate]=std::max(0.,minus[coordinate]);
            baseDivisor[coordinate]=plus[coordinate]-minus[coordinate];
            geomSlotShapes[2*coordinate]=geometry(plus);
            geomSlotShapes[2*coordinate+1]=geometry(minus);
            if(!(baseDivisor[coordinate]>0)||!valid(geomSlotShapes[2*coordinate])||!valid(geomSlotShapes[2*coordinate+1]))return;
        }
        {
            std::vector<std::pair<Shape,unsigned>> slotBatch;
            slotBatch.reserve(12u);
            for(unsigned s=0u;s<12u;++s)slotBatch.emplace_back(geomSlotShapes[s],branch);
            prepareModeBatchV5(slotBatch);
        }
        std::array<const Trajectory*,14> slotTrajs{};
        std::array<double,14> slotAreaScale{};
        for(unsigned s=0u;s<12u;++s) {
            slotTrajs[s]=prepare(geomSlotShapes[s],branch);
            if(!slotTrajs[s]||slotTrajs[s]->path.stationary)return;
            slotAreaScale[s]=(geomSlotShapes[s][4]*geomSlotShapes[s][5])/pixelArea;
        }
        slotTrajs[12]=baseTraj;slotTrajs[13]=baseTraj;
        slotAreaScale[12]=(geomShape[4]*geomShape[5])/pixelArea;
        slotAreaScale[13]=slotAreaScale[12];

        const std::size_t samples=static_cast<std::size_t>(count)*p.exposureSamples;
        const double dCut=cutStep/1024.0;
        struct ItemPrep {
            bool ready=false;
            double cutCur=0.0,cutP6=0.0,cutM6=0.0,div6=0.0;
            const Ground* gCur=nullptr;
            const Ground* gP6=nullptr;
            const Ground* gM6=nullptr;
            bool curCrosses=false,p6Crosses=false,m6Crosses=false;
            const std::vector<double>* fullCur=nullptr;
            const std::vector<double>* fullP6=nullptr;
            const std::vector<double>* fullM6=nullptr;
            const std::vector<double>* subCur=nullptr;
            const std::vector<double>* subP6=nullptr;
            const std::vector<double>* subM6=nullptr;
            std::shared_ptr<conic_moments_v4::Bank> bCur,bP6,bM6;
            std::array<unsigned,14> slotMode{};
            std::array<bool,14> slotSourceRel{};
        };
        std::vector<ItemPrep> preps(mCount);
        bool anyStraddleAll=false;
        // Pre-compute missing calibrations and straddling full fields in parallel before serial commit.
        {
            std::vector<double> missCals,straddleFields;
            std::vector<std::uint64_t> seenCal,seenFld;
            for(std::size_t m=0u;m<mCount;++m) {
                auto& ip=preps[m];
                ip.cutCur=items[m].cutoff;
                ip.cutP6=std::min(high,ip.cutCur+dCut);
                ip.cutM6=std::max(low,ip.cutCur-dCut);
                ip.div6=ip.cutP6-ip.cutM6;
                if(!(ip.div6>0.0))continue;
                for(const double cut:{ip.cutCur,ip.cutP6,ip.cutM6}) {
                    const auto key=cutoffBits(cut);
                    if(groundIndex.find(key)==groundIndex.end()&&
                       std::find(seenCal.begin(),seenCal.end(),key)==seenCal.end()) {
                        seenCal.push_back(key);missCals.push_back(cut);
                    }
                }
                for(unsigned s=0u;s<12u;++s) {
                    if(geomSlotShapes[s][4]>0.0&&geomSlotShapes[s][5]>0.0&&
                       slotTrajs[s]->minimumLevel<ip.cutCur&&slotTrajs[s]->maximumLevel>=ip.cutCur) {
                        ip.curCrosses=true;break;
                    }
                }
                ip.p6Crosses=(baseTraj->minimumLevel<ip.cutP6&&baseTraj->maximumLevel>=ip.cutP6);
                ip.m6Crosses=(baseTraj->minimumLevel<ip.cutM6&&baseTraj->maximumLevel>=ip.cutM6);
                const auto queueFld=[&](bool cr,double cut) {
                    if(!cr)return;
                    const auto key=cutoffBits(cut);
                    if(std::find(seenFld.begin(),seenFld.end(),key)==seenFld.end()) {
                        seenFld.push_back(key);straddleFields.push_back(cut);
                    }
                };
                queueFld(ip.curCrosses,ip.cutCur);
                queueFld(ip.p6Crosses,ip.cutP6);
                queueFld(ip.m6Crosses,ip.cutM6);
            }
            const unsigned calMaxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
            if(missCals.size()>=2u&&calMaxW>=2u&&grounds.size()+missCals.size()<=maximumGrounds&&phasePoolV5.syncEnvironment()) {
                std::vector<Ground> calOut(missCals.size());
                std::vector<unsigned char> calOk(missCals.size(),0u);
                std::atomic<std::size_t> nextC{0u};
                const unsigned cw=std::min(calMaxW,static_cast<unsigned>(missCals.size()));
                const auto tCal0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                const auto calWork=[&](unsigned) noexcept {
                    while(true) {
                        const std::size_t ci=nextC.fetch_add(1u,std::memory_order_relaxed);
                        if(ci>=missCals.size())break;
                        calOk[ci]=evaluateGroundStateless(missCals[ci],calOut[ci])?1u:0u;
                    }
                };
                phasePoolV5.run(cw,calWork);
                if(profile.enabled) {
                    profile.calls[LocalProfile::GroundWave]+=missCals.size();
                    profile.micros[LocalProfile::GroundWave]+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tCal0).count();
                }
                for(std::size_t ci=0u;ci<missCals.size();++ci) {
                    if(calOk[ci])(void)commitEvaluatedGround(std::move(calOut[ci]),true);
                }
            }
            if(straddleFields.size()>=2u)prepareGroundFieldsBatchV5(straddleFields);
        }
        for(std::size_t m=0u;m<mCount;++m) {
            auto& ip=preps[m];
            if(!(ip.div6>0.0))continue;
            ip.gCur=calibration(ip.cutCur);
            ip.gP6=ip.gCur?calibration(ip.cutP6):nullptr;
            ip.gM6=ip.gP6?calibration(ip.cutM6):nullptr;
            if(!ip.gCur||!ip.gP6||!ip.gM6)break; // preserve exact ground-budget refusal order
            bool fOk=true;
            if(ip.curCrosses)fOk=fOk&&(groundField(ip.cutCur)!=nullptr);
            if(ip.p6Crosses)fOk=fOk&&(groundField(ip.cutP6)!=nullptr);
            if(ip.m6Crosses)fOk=fOk&&(groundField(ip.cutM6)!=nullptr);
            if(!fOk)continue;
            const auto findFull=[&](double cVal) -> const std::vector<double>* {
                for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cVal))return &e.field;
                return nullptr;
            };
            if(ip.curCrosses){if(const auto* fl=findFull(ip.cutCur))(void)groundSubexposuresV5(ip.cutCur,*fl);ip.bCur=getOrCreatePhaseBankV5(ip.cutCur);}
            if(ip.p6Crosses){if(const auto* fl=findFull(ip.cutP6))(void)groundSubexposuresV5(ip.cutP6,*fl);ip.bP6=getOrCreatePhaseBankV5(ip.cutP6);}
            if(ip.m6Crosses){if(const auto* fl=findFull(ip.cutM6))(void)groundSubexposuresV5(ip.cutM6,*fl);ip.bM6=getOrCreatePhaseBankV5(ip.cutM6);}
            ip.ready=true;
        }
        // Re-resolve vector pointers after all cache mutations.
        for(std::size_t m=0u;m<mCount;++m) {
            auto& ip=preps[m];
            if(!ip.ready)continue;
            const auto findFull=[&](double cVal) -> const std::vector<double>* {
                for(const auto& e:groundFieldCache)if(exactScalar(e.cutoff,cVal))return &e.field;
                return nullptr;
            };
            const auto findSub=[&](double cVal) -> const std::vector<double>* {
                for(const auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,cVal))return &e.subexposure;
                return nullptr;
            };
            if(ip.curCrosses){ip.fullCur=findFull(ip.cutCur);ip.subCur=findSub(ip.cutCur);if(!ip.fullCur||!ip.subCur||!ip.bCur){ip.ready=false;continue;}}
            if(ip.p6Crosses){ip.fullP6=findFull(ip.cutP6);ip.subP6=findSub(ip.cutP6);if(!ip.fullP6||!ip.subP6||!ip.bP6){ip.ready=false;continue;}}
            if(ip.m6Crosses){ip.fullM6=findFull(ip.cutM6);ip.subM6=findSub(ip.cutM6);if(!ip.fullM6||!ip.subM6||!ip.bM6){ip.ready=false;continue;}}
            for(unsigned s=0u;s<14u;++s) {
                const double cutS=(s==12u)?ip.cutP6:((s==13u)?ip.cutM6:ip.cutCur);
                const auto& qs=(s<12u)?geomSlotShapes[s]:geomShape;
                const auto* tr=slotTrajs[s];
                if(qs[4]==0||qs[5]==0||tr->minimumLevel>=cutS){ip.slotMode[s]=0u;ip.slotSourceRel[s]=false;}
                else if(tr->maximumLevel<cutS){ip.slotMode[s]=1u;ip.slotSourceRel[s]=true;}
                else {ip.slotMode[s]=2u;ip.slotSourceRel[s]=false;anyStraddleAll=true;}
            }
        }

        const double sigma=p.psfSigmaRad;
        const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
        const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
        const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);

        struct WarmTask {const conic_moments_v4::Bank* bank;unsigned col;};
        std::vector<WarmTask> warmTasks;
        std::vector<std::tuple<CachedPhaseBank*,unsigned,unsigned>> warmRanges;
        if(anyStraddleAll) {
            double minX=infinity,maxX=-infinity;
            for(std::size_t ti=0u;ti<samples;++ti) {
                if(baseTraj->x[ti]<minX)minX=baseTraj->x[ti];
                if(baseTraj->x[ti]>maxX)maxX=baseTraj->x[ti];
            }
            if(minX<=maxX) {
                const double padX=2.0*p.pixelPitchRad/1024.0;
                const double rLeft=std::max(fLeft,minX-padX-0.5*geomShape[4]-padX);
                const double rRight=std::min(fRight,maxX+padX+0.5*geomShape[4]+padX);
                unsigned cBegin=p.width,cEnd=0u;
                for(unsigned col=0u;col<p.width;++col) {
                    const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                    const double cL=std::max(rLeft,std::max(-1.55,px0-margin));
                    const double cR=std::min(rRight,std::min(1.55,px1+margin));
                    if(cR>cL){if(col<cBegin)cBegin=col;cEnd=col+1u;}
                }
                const auto addWarm=[&](double cut,const std::shared_ptr<conic_moments_v4::Bank>& bk) {
                    if(!bk||cBegin>=cEnd)return;
                    CachedPhaseBank* entry=nullptr;
                    for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,cut)){entry=&item;break;}
                    for(unsigned col=cBegin;col<cEnd;++col)
                        if(!entry||!entry->columnWarmed(col))warmTasks.push_back({bk.get(),col});
                    if(entry)warmRanges.emplace_back(entry,cBegin,cEnd);
                };
                for(std::size_t m=0u;m<mCount;++m) {
                    if(!preps[m].ready)continue;
                    if(preps[m].bCur)addWarm(preps[m].cutCur,preps[m].bCur);
                    if(preps[m].bP6)addWarm(preps[m].cutP6,preps[m].bP6);
                    if(preps[m].bM6)addWarm(preps[m].cutM6,preps[m].bM6);
                }
            }
        }

        const std::size_t totalSubSlots=mCount*14u;
        std::vector<double> subVals(anyStraddleAll?(totalSubSlots*samples):0u,0.0);
        std::vector<std::atomic<unsigned char>> itemRefused(mCount);
        for(std::size_t m=0u;m<mCount;++m)itemRefused[m].store(0u,std::memory_order_relaxed);
        const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
        const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?maxW:1u;
        const auto tInfo0=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};

        if(anyStraddleAll) {
            const auto nativeForward=unit(forward),nativeUp=unit(up);
            auto nativeRight=unit(cross(nativeForward,nativeUp));
            if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
            const auto nativeVertical=unit(cross(nativeRight,nativeForward));
            const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
            const auto eligible=[&](const std::array<double,4>& region) noexcept {
                const double lE=std::max(fLeft,region[0]),rE=std::min(fRight,region[1]);
                const double bE=std::max(fBottom,region[2]),tE=std::min(fTop,region[3]);
                if(!(rE>lE)||!(tE>bE))return true;
                const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
                const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
                const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
            };

            std::array<JacSlotStats,maximumPhaseWorkersV5> wStats{};
            std::array<std::exception_ptr,maximumPhaseWorkersV5> wErrors{};
            std::atomic<std::size_t> nextWarm{0u};
            std::atomic<std::size_t> nextTi{0u};

            const auto runChunk=[&](unsigned worker) noexcept {
                try {
                    while(true) {
                        const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                        if(wi>=warmTasks.size())break;
                        warmTasks[wi].bank->ensureColumnV5(warmTasks[wi].col);
                    }
                    auto& ws=phaseWorkspacesV5[worker];
                    auto& st=wStats[worker];
                    const auto evalFallback=[&](std::size_t m,double cutS,std::size_t ti,const std::array<double,4>& region,
                        const conic_moments_v4::ColumnWeightsView& colW,
                        const conic_moments_v4::Bank* bk,const std::vector<double>* fl,const double* gsPtr,double& outVal) -> bool {
                        const double* occPtr=nullptr;
                        std::optional<std::vector<double>> fbOcc;
                        if(eligible(region)) {
                            const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                            double occDot=0.0,maxErr=0.0;
                            if(bk->evaluateFastContractV5(region,colW,occDot,maxErr)) {
                                if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                                ++st.fields;st.maximumError=std::max(st.maximumError,maxErr);
                                outVal=gsPtr[ti]-occDot;
                                return true;
                            }
                            const bool ok=bk->evaluateFastIntoV5(region,ws);
                            if(profile.enabled)st.renderUs+=std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count();
                            if(ok&&ws.field.size()==pixels) {
                                ++st.fields;st.maximumError=std::max(st.maximumError,ws.maxError);
                                occPtr=ws.field.data();
                            }
                        }
                        if(!occPtr) {
                            ++st.fallbacks;
                            bool acc=false;
                            fbOcc=ThermalReticleReceiverV1::unitGroundFieldFastV2(p,forward,up,cutS,region,[&](){return fl;},&acc);
                            if(acc)++st.accelerated;else ++st.native;
                            if(fbOcc)occPtr=fbOcc->data();
                        }
                        if(!occPtr){itemRefused[m].store(1u,std::memory_order_relaxed);return false;}
                        double val=0.0;
                        const double* fullPtr=fl->data();
                        if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                            const std::size_t bIdx=(*sparseOffsetV5Ptr)[ti],eIdx=(*sparseOffsetV5Ptr)[ti+1];
                            accumulateSparseDiffV5(val,fullPtr,occPtr,
                                sparsePixelV5Ptr->data(),sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),
                                bIdx,eIdx,pixelArea,invExposureV5);
                        } else {
                            const double* weightsPtr=optics.timeWeights.data()+ti*pixels;
                            const double* solidPtr=optics.solidAngles.data();
                            for(std::size_t i=0;i<pixels;++i) {
                                const double fld=fullPtr[i]-occPtr[i];
                                if(fld==0.0)continue;
                                val+=fld*solidPtr[i]*weightsPtr[i]/pixelArea/p.exposureSamples;
                            }
                        }
                        outVal=val;
                        return true;
                    };

                    std::array<std::array<double,4>,12> slotRegions{};
                    std::array<bool,12> slotInsideField{},slotRegEligible{},slotHaveClip{},slotClipOk{};
                    std::array<double,12> slotClipVal{};
                    std::array<std::size_t,128> actBankItem{};
                    std::array<const conic_moments_v4::Bank*,128> actBanks{};
                    std::array<std::uint16_t,128> actMasks{};
                    std::vector<double> actDots(128u*12u,0.0),actErrs(128u*12u,0.0);
                    std::vector<unsigned char> actOks(128u*12u,0u);
                    std::array<std::size_t,256> extItem{};
                    std::array<unsigned,256> extSlot{};
                    std::array<const conic_moments_v4::Bank*,256> extBanks{};
                    std::array<double,256> extDots{},extErrs{};
                    std::array<unsigned char,256> extOks{};

                    while(true) {
                        const std::size_t ti=nextTi.fetch_add(1u,std::memory_order_relaxed);
                        if(ti>=samples)break;
                        const auto colW=colReticleV5Ptr->view(ti);
                        for(unsigned s=0u;s<12u;++s) {
                            const auto* tr=slotTrajs[s];
                            const double xi=tr->x[ti],yi=tr->y[ti],hw=0.5*geomSlotShapes[s][4],hh=0.5*geomSlotShapes[s][5];
                            slotRegions[s]={{xi-hw,xi+hw,yi-hh,yi+hh}};
                            slotInsideField[s]=(xi-hw>=fLeft&&xi+hw<=fRight&&yi-hh>=fBottom&&yi+hh<=fTop);
                            slotRegEligible[s]=eligible(slotRegions[s]);
                            slotHaveClip[s]=false;slotClipOk[s]=false;slotClipVal[s]=0.0;
                        }
                        const double bxi=baseTraj->x[ti],byi=baseTraj->y[ti],bhw=0.5*geomShape[4],bhh=0.5*geomShape[5];
                        const std::array<double,4> baseRegion{{bxi-bhw,bxi+bhw,byi-bhh,byi+bhh}};
                        const bool baseInside=(bxi-bhw>=fLeft&&bxi+bhw<=fRight&&byi-bhh>=fBottom&&byi+bhh<=fTop);
                        const bool baseElig=eligible(baseRegion);
                        bool baseHaveClip=false,baseClipOk=false;double baseClipVal=0.0;

                        unsigned nBanks=0u,nExtra=0u;
                        for(std::size_t m=0u;m<mCount;++m) {
                            const auto& ip=preps[m];
                            if(!ip.ready||itemRefused[m].load(std::memory_order_relaxed))continue;
                            std::uint16_t mask=0u;
                            if(ip.curCrosses) {
                                const double* gsPtr=ip.subCur->data();
                                for(unsigned s=0u;s<12u;++s) {
                                    if(ip.slotMode[s]!=2u)continue;
                                    const auto* tr=slotTrajs[s];
                                    const std::size_t dstIdx=(m*14u+s)*samples+ti;
                                    if(tr->levelMin[ti]>=ip.cutCur){subVals[dstIdx]=gsPtr[ti];continue;}
                                    if(tr->subexposureSource.size()==samples&&tr->levelMax[ti]<ip.cutCur) {
                                        if(slotInsideField[s]) {
                                            subVals[dstIdx]=gsPtr[ti]-slotAreaScale[s]*tr->subexposureSource[ti];
                                            continue;
                                        }
                                        if(!slotHaveClip[s]) {
                                            slotClipOk[s]=contractPureGroundClippedV5(ti,slotRegions[s],fLeft,fRight,fBottom,fTop,slotClipVal[s]);
                                            slotHaveClip[s]=true;
                                        }
                                        if(slotClipOk[s]){subVals[dstIdx]=gsPtr[ti]-slotClipVal[s];continue;}
                                    }
                                    ++st.regions;++st.requests;
                                    if(slotRegEligible[s])mask=static_cast<std::uint16_t>(mask|(1u<<s));
                                    else {
                                        double v=0.0;
                                        if(evalFallback(m,ip.cutCur,ti,slotRegions[s],colW,ip.bCur.get(),ip.fullCur,gsPtr,v))
                                            subVals[dstIdx]=v;
                                    }
                                }
                                if(mask!=0u) {
                                    actBankItem[nBanks]=m;actBanks[nBanks]=ip.bCur.get();actMasks[nBanks]=mask;
                                    ++nBanks;
                                }
                            }
                            for(unsigned s=12u;s<14u;++s) {
                                if(ip.slotMode[s]!=2u)continue;
                                const double cutS=(s==12u)?ip.cutP6:ip.cutM6;
                                const double* gsPtr=(s==12u)?ip.subP6->data():ip.subM6->data();
                                const std::size_t dstIdx=(m*14u+s)*samples+ti;
                                if(baseTraj->levelMin[ti]>=cutS){subVals[dstIdx]=gsPtr[ti];continue;}
                                if(baseTraj->subexposureSource.size()==samples&&baseTraj->levelMax[ti]<cutS) {
                                    if(baseInside) {
                                        subVals[dstIdx]=gsPtr[ti]-slotAreaScale[s]*baseTraj->subexposureSource[ti];
                                        continue;
                                    }
                                    if(!baseHaveClip) {
                                        baseClipOk=contractPureGroundClippedV5(ti,baseRegion,fLeft,fRight,fBottom,fTop,baseClipVal);
                                        baseHaveClip=true;
                                    }
                                    if(baseClipOk){subVals[dstIdx]=gsPtr[ti]-baseClipVal;continue;}
                                }
                                ++st.regions;++st.requests;
                                const conic_moments_v4::Bank* bk=(s==12u)?ip.bP6.get():ip.bM6.get();
                                const std::vector<double>* fl=(s==12u)?ip.fullP6:ip.fullM6;
                                if(baseElig) {
                                    extItem[nExtra]=m;extSlot[nExtra]=s;extBanks[nExtra]=bk;++nExtra;
                                } else {
                                    double v=0.0;
                                    if(evalFallback(m,cutS,ti,baseRegion,colW,bk,fl,gsPtr,v))subVals[dstIdx]=v;
                                }
                            }
                        }
                        if(nBanks==0u&&nExtra==0u)continue;
                        const auto began=profile.enabled?LocalProfile::Clock::now():LocalProfile::Clock::time_point{};
                        const bool ok=conic_moments_v4::Bank::evaluateFastContractBatchMultiBanksV5(
                            slotRegions.data(),nBanks>0u?12u:0u,
                            actBanks.data(),actMasks.data(),nBanks,
                            nExtra>0u?&baseRegion:nullptr,extBanks.data(),nExtra,
                            colW,actDots.data(),actErrs.data(),actOks.data(),
                            extDots.data(),extErrs.data(),extOks.data());
                        const double dtUs=profile.enabled
                            ?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-began).count():0.0;
                        unsigned okCnt=0u;
                        if(ok) {
                            for(unsigned bi=0u;bi<nBanks;++bi) {
                                std::uint16_t rem=actMasks[bi];
                                while(rem!=0u) {
                                    const unsigned s=static_cast<unsigned>(__builtin_ctz(rem));
                                    rem=static_cast<std::uint16_t>(rem&(rem-1u));
                                    if(actOks[bi*12u+s])++okCnt;
                                }
                            }
                            for(unsigned ei=0u;ei<nExtra;++ei)if(extOks[ei])++okCnt;
                        }
                        const double perFieldUs=(profile.enabled&&okCnt>0u)?(dtUs/static_cast<double>(okCnt)):0.0;
                        for(unsigned bi=0u;bi<nBanks;++bi) {
                            const std::size_t m=actBankItem[bi];
                            const auto& ip=preps[m];
                            const double* gsPtr=ip.subCur->data();
                            std::uint16_t rem=actMasks[bi];
                            while(rem!=0u) {
                                const unsigned s=static_cast<unsigned>(__builtin_ctz(rem));
                                rem=static_cast<std::uint16_t>(rem&(rem-1u));
                                const std::size_t dstIdx=(m*14u+s)*samples+ti;
                                const std::size_t oIdx=bi*12u+s;
                                if(ok&&actOks[oIdx]) {
                                    subVals[dstIdx]=gsPtr[ti]-actDots[oIdx];
                                    ++st.fields;st.maximumError=std::max(st.maximumError,actErrs[oIdx]);
                                    if(profile.enabled)st.renderUs+=perFieldUs;
                                } else {
                                    double v=0.0;
                                    if(evalFallback(m,ip.cutCur,ti,slotRegions[s],colW,ip.bCur.get(),ip.fullCur,gsPtr,v))
                                        subVals[dstIdx]=v;
                                }
                            }
                        }
                        for(unsigned ei=0u;ei<nExtra;++ei) {
                            const std::size_t m=extItem[ei];
                            const unsigned s=extSlot[ei];
                            const auto& ip=preps[m];
                            const double cutS=(s==12u)?ip.cutP6:ip.cutM6;
                            const double* gsPtr=(s==12u)?ip.subP6->data():ip.subM6->data();
                            const std::vector<double>* fl=(s==12u)?ip.fullP6:ip.fullM6;
                            const std::size_t dstIdx=(m*14u+s)*samples+ti;
                            if(ok&&extOks[ei]) {
                                subVals[dstIdx]=gsPtr[ti]-extDots[ei];
                                ++st.fields;st.maximumError=std::max(st.maximumError,extErrs[ei]);
                                if(profile.enabled)st.renderUs+=perFieldUs;
                            } else {
                                double v=0.0;
                                if(evalFallback(m,cutS,ti,baseRegion,colW,extBanks[ei],fl,gsPtr,v))
                                    subVals[dstIdx]=v;
                            }
                        }
                    }
                } catch(...) {
                    wErrors[worker]=std::current_exception();
                }
            };
            runPoolOrSerial(workers,runChunk);
            for(const auto& wr:warmRanges)std::get<0>(wr)->markWarmedRange(std::get<1>(wr),std::get<2>(wr));
            for(const auto& err:wErrors)if(err)std::rethrow_exception(err);
            for(unsigned w=0u;w<workers;++w) {
                diagnostic.regionalFields+=wStats[w].regions;
                if(profile.enabled) {
                    profile.conicRequests+=wStats[w].requests;
                    profile.conicFields+=wStats[w].fields;
                    profile.conicFallbacks+=wStats[w].fallbacks;
                    profile.parallelFields+=wStats[w].regions;
                    profile.conicRenderUs+=wStats[w].renderUs;
                    profile.regionalAccelerated+=wStats[w].accelerated;
                    profile.regionalNative+=wStats[w].native;
                    profile.conicMaximumError=std::max(profile.conicMaximumError,wStats[w].maximumError);
                }
            }
        }
        const double infoWallUs=profile.enabled?std::chrono::duration<double,std::micro>(LocalProfile::Clock::now()-tInfo0).count():0.0;
        std::size_t handledCount=0u;
        std::array<std::vector<double>,14> slotPreds{};
        std::array<Shape,14> slotShapes=geomSlotShapes;
        std::array<double,7> coordDivisor=baseDivisor;
        std::vector<double> uWork(count);

        for(std::size_t m=0u;m<mCount;++m) {
            const auto& ip=preps[m];
            if(!ip.ready||!items[m].baseProj0)continue;
            if(itemRefused[m].load(std::memory_order_relaxed)){diagnostic.refusal=22;outHandled[m]=1u;continue;}
            outHandled[m]=1u;
            ++handledCount;
            diagnostic.basisEvaluations+=14u;
            Shape q=geomShape;q[6]=ip.cutCur;
            for(unsigned s=0u;s<12u;++s)slotShapes[s][6]=ip.cutCur;
            slotShapes[12]=q;slotShapes[12][6]=ip.cutP6;
            slotShapes[13]=q;slotShapes[13][6]=ip.cutM6;
            coordDivisor[6]=ip.div6;
            const Fit& fit=items[m].fit;
            for(unsigned s=0u;s<14u;++s) {
                const std::vector<double>* p0Vec=nullptr;
                if(ip.slotMode[s]==0u||ip.slotMode[s]==1u) {
                    const Ground& g=(s==12u)?*ip.gP6:((s==13u)?*ip.gM6:*ip.gCur);
                    p0Vec=&g.wave;
                } else {
                    const double* src=subVals.data()+(m*14u+s)*samples;
                    double prev=0.0;
                    for(unsigned j=0u;j<count;++j) {
                        double sum=0.0;
                        const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                        for(unsigned k=0u;k<p.exposureSamples;++k)sum+=src[baseTi+k];
                        prev+=alpha*(sum-prev);
                        uWork[j]=prev;
                    }
                    project(uWork,optics.nuisance);
                    p0Vec=&uWork;
                }
                const double d=effectiveSource(slotShapes[s],ip.slotSourceRel[s],fit);
                slotPreds[s].resize(count);
                const double* p0=p0Vec->data();
                const double* p1=slotTrajs[s]->projectedSource.data();
                double* dst=slotPreds[s].data();
                for(unsigned j=0u;j<count;++j)dst[j]=fit.background*p0[j]+d*p1[j];
            }
            outInfos[m]=finalizeInformationFromPreds(q,branch,*items[m].baseProj0,baseTraj->projectedSource,
                slotShapes,coordDivisor,slotTrajs,slotPreds);
        }
        if(profile.enabled&&handledCount>0u) {
            profile.calls[LocalProfile::BasisWork]+=handledCount*14u;
            profile.micros[LocalProfile::BasisWork]+=infoWallUs;
            profile.micros[LocalProfile::Regional]+=infoWallUs;
            ++profile.parallelBatches;
            profile.parallelWorkersPeak=std::max<std::size_t>(profile.parallelWorkersPeak,workers);
        }
    }

    V world(V optical) const {return unit(add(scale(forward,optical.x),add(scale(right,optical.y),scale(vertical,optical.z))));}
    std::optional<std::array<double,5>> modeFromInfo(const Shape& q,unsigned branch,const Information& info) {
        const auto route=path(q,branch);if(!route||route->domainBoundary)return std::nullopt;
        const auto firstPhoton=photonAtState(*route,first-measured.timeS),lastPhoton=photonAtState(*route,last-measured.timeS);
        const std::vector<std::array<double,5>> firstMode{{{std::atan2(firstPhoton.y,firstPhoton.x),std::atan2(firstPhoton.z,firstPhoton.x),q[4],q[5],info.first}}};
        const std::vector<std::array<double,5>> lastMode{{{std::atan2(lastPhoton.y,lastPhoton.x),std::atan2(lastPhoton.z,lastPhoton.x),q[4],q[5],info.last}}};
        if(!ThermalReticleReceiverV1::finiteMirrorEnvelopeV1(c,firstMode)||!ThermalReticleReceiverV1::finiteMirrorEnvelopeV1(c,lastMode))return std::nullopt;
        if(!ThermalReticleReceiverV1::finiteMirrorEnvelopeV1(c,{{{q[0],q[1],0,0,info.firstState}}})||
           !ThermalReticleReceiverV1::finiteMirrorEnvelopeV1(c,{{{q[2],q[3],0,0,info.lastState}}}))return std::nullopt;
        const double speed=norm(route->readDerivative)*p.integrationTimeS;
        if(!(speed+p.detectionSigma*std::sqrt(info.readRate)*p.integrationTimeS<.5))return std::nullopt;
        const auto capture=directionAt(*route,measured.measurementTimeS-measured.timeS);
        if(!(capture.x>0))return std::nullopt;
        return std::array<double,5>{{std::atan2(capture.y,capture.x),std::atan2(capture.z,capture.x),q[4],q[5],std::pow(std::sqrt(info.capture)+route->endpointRoundoffRad,2)}};
    }
    std::optional<std::array<double,5>> mode(const Shape& q,unsigned branch,const Fit& fit) {
        LocalTimer timer(&profile,LocalProfile::ModeWork);
        const auto route=path(q,branch);if(!route||route->domainBoundary)return std::nullopt;
        const auto info=information(q,branch,fit);if(!info)return std::nullopt;
        return modeFromInfo(q,branch,*info);
    }
    void run(ThermalReticleResultV1& output) {
        diagnostic.refusal=1;
        if(!(high>low)||!(last>first)||!(diagnostic.degrees>0)||!std::isfinite(first)||!std::isfinite(last)||
           measured.measurementTimeS<first||measured.measurementTimeS>last)return;
        diagnostic.refusal=2;
        const double threshold2=diagnostic.evidenceThreshold*diagnostic.evidenceThreshold;
        if(dataNorm/variance<threshold2)return;
        diagnostic.refusal=3;if(!nullSearch())return;
        diagnostic.nullResidual=nullCost/variance;
        // Physical null remains authoritative. This is also an exact bound
        // on possible source gain; no shape can improve more than null energy.
        diagnostic.refusal=4;
        if(std::min(nullCost,dataNorm)/variance<threshold2)return;
        const auto selected=optimize();profile.checkpoint("optimizer.end",selected.fit.cost/variance);
        if(diagnostic.refusal==21||diagnostic.refusal==22)return;
        diagnostic.fitAvailable=std::isfinite(selected.fit.cost);diagnostic.residual=selected.fit.cost/variance;
        diagnostic.endpointsWidthHeightCutoff=selected.shape;diagnostic.branch=selected.branch;
        diagnostic.refusal=5;
        const double admitResidualBound=diagnostic.residualBound+
            (diagnostic.nullResidual>400.0*diagnostic.residualBound?0.005*diagnostic.nullResidual:0.0);
        if(!diagnostic.fitAvailable||diagnostic.residual>admitResidualBound)return;
        diagnostic.refusal=6;
        if(!physical(selected.shape,selected.branch,selected.fit,&diagnostic.rawBudget))return;
        const auto route=path(selected.shape,selected.branch);if(!route)return;
        const auto capture=directionAt(*route,measured.measurementTimeS-measured.timeS);
        diagnostic.captureDirection=world(capture);
        const auto rate=derivativeAt(*route,measured.measurementTimeS-measured.timeS);
        diagnostic.captureDirectionRate=add(scale(forward,rate.x),add(scale(right,rate.y),scale(vertical,rate.z)));
        diagnostic.domainBoundary=route->domainBoundary;
        // Fixed trajectory source waveforms are independent of cutoff. Cache
        // bounded mode/derivative trajectories in O(1), never spatial fields.
        modeCache=true;sources.clear();sources.reserve(1024);modeTrajectories.clear();modeTrajMap.clear();lastShape.reset();lastBasis.reset();
        // Exact O(1) incremental evaluator of ThermalReticleReceiverV1::finiteMirrorEnvelopeV1
        // so large mode banks avoid O(M^2) full-vector rescans while preserving 0-ULP parity.
        struct IncrementalMirrorEnvelope {
            const ThermalReticleConfigV1& cfg;
            double hx=0,hy=0,lowX=0,highX=0,lowY=0,highY=0,envelope=0,selectedClearance=0;
            V selectedRay{};
            bool initialized=false,ok=false;
            explicit IncrementalMirrorEnvelope(const ThermalReticleConfigV1& config) noexcept
                : cfg(config), hx(.5*config.detector.width*config.detector.pixelPitchRad),
                  hy(.5*config.detector.height*config.detector.pixelPitchRad),
                  lowX(-hx), highX(hx), lowY(-hy), highY(hy),
                  ok(ThermalReticleReceiverV1::validConfig(config)) {}
            double clearance(V direction) const noexcept {
                double distance=std::atan(cfg.stopRadiusRad+cfg.scanRadiusRad)-
                    std::atan2(std::hypot(direction.y,direction.z),direction.x);
                for(const double sign:{-1.,1.}) {
                    distance=std::min(distance,std::asin(std::clamp(std::sin(hx)*direction.x+sign*std::cos(hx)*direction.y,-1.,1.)));
                    distance=std::min(distance,std::asin(std::clamp(std::sin(hy)*direction.x+sign*std::cos(hy)*direction.z,-1.,1.)));
                }
                return distance;
            }
            bool add(const std::array<double,5>& q) noexcept {
                if(!ok)return false;
                const auto& det=cfg.detector;
                if(!std::all_of(q.begin(),q.end(),[](double value){return std::isfinite(value);})||q[4]<=0||
                    q[2]<0||q[3]<0||q[2]>=hx||q[3]>=hy||
                    q[0]-.5*q[2]<=-hx||q[0]+.5*q[2]>=hx||q[1]-.5*q[3]<=-hy||q[1]+.5*q[3]>=hy){ok=false;return false;}
                const auto direction=unit(V{1,std::tan(q[0]),std::tan(q[1])});
                const double clr=clearance(direction);
                if(!initialized){selectedRay=direction;selectedClearance=clr;initialized=true;}
                if(!(det.detectionSigma*std::sqrt(q[4])<clr)){ok=false;return false;}
                lowX=std::max(lowX,q[0]-.5*q[2]);highX=std::min(highX,q[0]+.5*q[2]);
                lowY=std::max(lowY,q[1]-.5*q[3]);highY=std::min(highY,q[1]+.5*q[3]);
                if(lowX>highX||lowY>highY){ok=false;return false;}
                const double displacement=std::nextafter(std::atan2(norm(cross(selectedRay,direction)),dot(selectedRay,direction)),infinity);
                const double spread=std::nextafter(std::sqrt(q[4]),infinity);
                const double total=std::nextafter(spread+displacement,infinity);
                envelope=std::max(envelope,std::nextafter(total*total,infinity));
                if(!std::isfinite(envelope)||!(det.detectionSigma*std::sqrt(envelope)<selectedClearance)){ok=false;return false;}
                return true;
            }
        } mirrorEnv(c);
        std::vector<std::array<double,5>> modes;
        bool unresolved=searchUnresolved||std::any_of(diagnostic.rawBudget.begin(),diagnostic.rawBudget.end(),[](double x){return x<=0;});
        if(!unresolved) {
            if(const auto own=mode(selected.shape,selected.branch,selected.fit)) {
                modes.push_back(*own);
                if(!mirrorEnv.add(*own))unresolved=true;
            } else unresolved=true;
        }
        // Each independently optimized physical basin participates, including
        // basins that were initially worse than the global selected fit.
        for(const auto& local:localModes) {
            if(unresolved)break;
            if(local.branch==selected.branch&&exactCoordinates(local.shape,selected.shape))continue;
            if(local.fit.cost>selected.fit.cost+threshold2*variance)continue;
            if(const auto candidate=mode(local.shape,local.branch,local.fit)) {
                modes.push_back(*candidate);
                if(!mirrorEnv.add(*candidate))unresolved=true;
            } else unresolved=true;
        }
        // Canonical identity, including branch and all six geometry values,
        // is the only deduplication rule. Different cutoffs share a geometry
        // bank because every optimizer cutoff is explicitly visited below.
        struct ModeGeometry {Shape shape;unsigned branch;};
        std::vector<ModeGeometry> geometries;
        std::vector<ModeGeometry> profileSeeds;
        const auto addGeometry=[&](const Selected& local) {
            if(local.fit.cost>selected.fit.cost+threshold2*variance)return;
            for(const double sx:{1.,-1.})for(const double sy:{1.,-1.}) {
                auto q=local.shape;q[0]*=sx;q[2]*=sx;q[1]*=sy;q[3]*=sy;
                if(!path(q,local.branch))continue;
                const auto sameGeometry=[&](const ModeGeometry& item) {
                    return item.branch==local.branch&&std::equal(q.begin(),q.begin()+6,item.shape.begin(),exactScalar);
                };
                if(std::none_of(geometries.begin(),geometries.end(),sameGeometry))geometries.push_back({q,local.branch});
                if(std::none_of(profileSeeds.begin(),profileSeeds.end(),[&](const ModeGeometry& item){return item.branch==local.branch&&exactCoordinates(item.shape,q);}))
                    profileSeeds.push_back({q,local.branch});
            }
        };
        if(!unresolved){addGeometry(selected);for(const auto& local:localModes)addGeometry(local);}
        // A moving endpoint/domain or an unseen support-edge continuation is
        // an unresolved family, even if one fitted local covariance is finite.
        // Check these finite endpoint continuations before scanning the full
        // cutoff bank: once unresolved, no mirror envelope can be admitted.
        // Group and deduplicate candidates by cutoff + (q[0..5], branch) across all seeds.
        struct ProfileCutGroup {
            std::uint64_t cutKey=0u;
            double seedCut=0.0;
            std::vector<Shape> candidates;
        };
        std::vector<ProfileCutGroup> profileGroups;
        if(!unresolved&&!profileSeeds.empty()) {
            for(const auto& seed:profileSeeds) {
                const double sCut=seed.shape[6];
                const std::uint64_t cKey=cutoffBits(sCut);
                ProfileCutGroup* grp=nullptr;
                for(auto& g:profileGroups)if(g.cutKey==cKey){grp=&g;break;}
                if(!grp) {
                    profileGroups.push_back({cKey,sCut,{}});
                    grp=&profileGroups.back();
                    grp->candidates.reserve(32u);
                }
                const auto addCand=[&](const Shape& qRaw) {
                    const Shape q=quantize(qRaw);
                    for(const auto& prev:grp->candidates) {
                        if(exactCoordinates(prev,q))return;
                    }
                    grp->candidates.push_back(q);
                };
                for(unsigned coordinate=0;coordinate<4;++coordinate)for(const double sign:{-1.,1.}) {
                    auto q=seed.shape;q[coordinate]=sign*(coordinate%2?halfY:halfX);
                    if(q[coordinate]!=seed.shape[coordinate])addCand(q);
                }
                for(unsigned axis=0;axis<2;++axis)for(const double sign:{-1.,1.}) {
                    const double half=axis?halfY:halfX,extent=seed.shape[axis+4];
                    const double firstShift=std::max({-half-seed.shape[axis],-half-seed.shape[axis+2],sign>0?-.5*extent:.5*(extent-2*half)});
                    const double lastShift=std::min({half-seed.shape[axis],half-seed.shape[axis+2],sign>0?.5*(2*half-extent):.5*extent});
                    if(firstShift>lastShift)continue;
                    for(const double shift:{firstShift,lastShift})if(std::abs(shift)>angularLattice) {
                        auto q=seed.shape;q[axis]+=shift;q[axis+2]+=shift;q[axis+4]+=2*sign*shift;
                        addCand(q);
                    }
                }
            }
        }
        for(const auto& grp:profileGroups) {
            if(unresolved)break;
            const auto& seedCandidates=grp.candidates;
            std::vector<unsigned char> batchSeedRefused(seedCandidates.size()*2u,0u);
            if(!seedCandidates.empty()) {
                std::vector<std::pair<Shape,unsigned>> batchReq;
                batchReq.reserve(seedCandidates.size()*2u);
                for(const auto& cand:seedCandidates) {
                    batchReq.emplace_back(cand,0u);
                    batchReq.emplace_back(cand,1u);
                }
                prepareModeBatchV5(batchReq);
                // All seedCandidates share the exact same cutoff grp.seedCut: batch
                // cascaded certified subset refusals across straddling (cand, branch) pairs.
                const double seedCut=grp.seedCut;
                const double seedCostLimit=selected.fit.cost+threshold2*variance;
                if(regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
                   colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration&&
                   seedCostLimit>=0.0&&std::isfinite(seedCostLimit)&&calibration(seedCut)) {
                    prepareSubsetMaps();
                    if(!subsetMaps.empty()) {
                        struct SeedSlot {
                            std::size_t outIdx=0;
                            Shape q{};
                            const Trajectory* tr=nullptr;
                            double halfW=0,halfH=0,areaScale=0;
                            bool alive=true;
                        };
                        std::vector<SeedSlot> sSlots;
                        sSlots.reserve(seedCandidates.size()*2u);
                        const std::size_t samplesSeed=static_cast<std::size_t>(count)*p.exposureSamples;
                        for(std::size_t ci=0u;ci<seedCandidates.size();++ci) {
                            const Shape q=quantize(seedCandidates[ci]);
                            if(!valid(q)||!(q[4]>0.0&&q[5]>0.0)||!exactScalar(q[6],seedCut))continue;
                            for(unsigned br=0u;br<2u;++br) {
                                if(lastBasis&&lastShape&&exactCoordinates(*lastShape,q)&&lastBranch==br)continue;
                                const Trajectory* tr=prepare(q,br);
                                if(!tr||tr->path.stationary||tr->x.size()!=samplesSeed||
                                   !(tr->minimumLevel<seedCut&&tr->maximumLevel>=seedCut))continue;
                                const double hw=0.5*q[4],hh=0.5*q[5];
                                bool regOk=true;
                                for(std::size_t ti=0u;ti<samplesSeed;++ti) {
                                    if(tr->levelMin[ti]>=seedCut)continue;
                                    const double x0=tr->x[ti]-hw,x1=tr->x[ti]+hw,y0=tr->y[ti]-hh,y1=tr->y[ti]+hh;
                                    if(!std::isfinite(x0)||!std::isfinite(x1)||!std::isfinite(y0)||!std::isfinite(y1)||
                                       std::abs(x0)>1.55||std::abs(x1)>1.55||std::abs(y0)>1.55||std::abs(y1)>1.55||
                                       !(x1>x0)||!(y1>y0)){regOk=false;break;}
                                }
                                if(!regOk)continue;
                                sSlots.push_back({ci*2u+br,q,tr,hw,hh,(q[4]*q[5])/pixelArea,true});
                            }
                        }
                        if(sSlots.size()>=2u) {
                            const std::vector<double>* fl=groundField(seedCut);
                            if(fl) {
                                LocalTimer subTimer(&profile,LocalProfile::SubsetWork);
                                // Lazy per-stage groundSub entry: only compute subexposures for newTis!
                                GroundSubCache* seedSubEntry=nullptr;
                                for(auto& e:groundSubCacheV5)if(exactScalar(e.cutoff,seedCut)){seedSubEntry=&e;break;}
                                if(!seedSubEntry) {
                                    std::vector<double> cachedSub;
                                    const bool canShareSeed=(!exactCalibration&&colReticleV5Ptr&&colReticleV5Ptr->ready&&p.width<=128u&&p.height<=128u);
                                    bool hitShared=false;
                                    if(canShareSeed) {
                                        const auto sk=SharedGroundSubCacheV5::makeKey(colReticleV5Ptr,p,count,forward,up,seedCut);
                                        hitShared=SharedGroundSubCacheV5::lookup(sk,cachedSub)&&cachedSub.size()==samplesSeed;
                                    }
                                    if(groundSubCacheV5.size()>=activeMaxPhaseBanksV5())groundSubCacheV5.pop_back();
                                    if(hitShared)
                                        groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{seedCut,std::move(cachedSub),{},true});
                                    else
                                        groundSubCacheV5.insert(groundSubCacheV5.begin(),GroundSubCache{seedCut,std::vector<double>(samplesSeed,0.0),std::vector<unsigned char>(samplesSeed,0u),false});
                                    seedSubEntry=&groundSubCacheV5.front();
                                }
                                const double* gsPtr=seedSubEntry->subexposure.data();
                                // All 64-200 seed slots share ONE single seedCut: always build/attach 1 Bank before Stage 0!
                                std::shared_ptr<conic_moments_v4::Bank> bk=getOrCreatePhaseBankV5(seedCut);
                                CachedPhaseBank* bkEntry=nullptr;
                                for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,seedCut)){bkEntry=&item;break;}
                                const double sigma=p.psfSigmaRad;
                                const double margin=9*sigma,hx=.5*p.width*p.pixelPitchRad,hy=.5*p.height*p.pixelPitchRad;
                                const double fLeft=std::max(-1.55,-hx-margin),fRight=std::min(1.55,hx+margin);
                                const double fBottom=std::max(-1.55,-hy-margin),fTop=std::min(1.55,hy+margin);
                                const auto nativeForward=unit(forward),nativeUp=unit(up);
                                auto nativeRight=unit(cross(nativeForward,nativeUp));
                                if(norm(nativeRight)<.5)nativeRight=unit(cross(nativeForward,std::abs(nativeForward.z)<.9?V{0,0,1}:V{0,1,0}));
                                const auto nativeVertical=unit(cross(nativeRight,nativeForward));
                                const double aa=dot(nativeForward,nativeUp),bb=dot(nativeRight,nativeUp),cc=dot(nativeVertical,nativeUp);
                                const auto eligible=[&](const std::array<double,4>& region) noexcept {
                                    const double lE=std::max(fLeft,region[0]),rE=std::min(fRight,region[1]);
                                    const double bE=std::max(fBottom,region[2]),tE=std::min(fTop,region[3]);
                                    if(!(rE>lE)||!(tE>bE))return true;
                                    const double maxTx=std::max(std::abs(std::tan(lE)),std::abs(std::tan(rE)));
                                    const double maxTy=std::max(std::abs(std::tan(bE)),std::abs(std::tan(tE)));
                                    const double maxN=std::nextafter(std::abs(aa)+std::nextafter(std::abs(bb)*maxTx,infinity),infinity);
                                    return std::nextafter(cc,-infinity)>std::nextafter(maxN*maxTy,infinity);
                                };
                                const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
                                const unsigned workers=(maxW>=2u&&phasePoolV5.syncEnvironment())?maxW:1u;
                                std::vector<double> slotSubs(sSlots.size()*samplesSeed,0.0);
                                std::vector<unsigned char> slotDonePhase(count,0u);
                                std::vector<unsigned char> slotFail(sSlots.size(),0u);
                                const double beta=1-alpha,tiny=std::numeric_limits<double>::denorm_min();
                                const double lop=upperPositive(std::sqrt(1+static_cast<long double>(beta)*beta));
                                const auto fullNorm=std::sqrt((static_cast<long double>(seedCostLimit)+count*tiny)/(1-roundGamma(2*count+8)));
                                std::size_t seedStageIdx=0u;
                                for(const auto& map:subsetMaps) {
                                    const bool isSeedStage0=(seedStageIdx++==0u);
                                    std::vector<std::size_t> aliveIdx;
                                    for(std::size_t si=0u;si<sSlots.size();++si)if(sSlots[si].alive&&!slotFail[si])aliveIdx.push_back(si);
                                    if(aliveIdx.empty())break;
                                    if(!isSeedStage0&&!bk) {
                                        bk=getOrCreatePhaseBankV5(seedCut);
                                        for(auto& item:phaseBankCacheV5)if(exactScalar(item.cutoff,seedCut)){bkEntry=&item;break;}
                                    }
                                    std::vector<std::size_t> newTis;
                                    for(const unsigned j:map.phases) {
                                        if(j>=count||slotDonePhase[j])continue;
                                        for(unsigned k=0u;k<p.exposureSamples;++k)
                                            newTis.push_back(static_cast<std::size_t>(j)*p.exposureSamples+k);
                                    }
                                    if(!newTis.empty()) {
                                        if(!seedSubEntry->allKnown) {
                                            bool anyMiss=false;
                                            for(const std::size_t ti:newTis)if(ti>=seedSubEntry->tiKnown.size()||!seedSubEntry->tiKnown[ti]){anyMiss=true;break;}
                                            if(anyMiss)computeGroundSubForTisSerialV5(*fl,newTis,seedSubEntry->subexposure,seedSubEntry->tiKnown);
                                        }
                                        // Warm only columns touched by aliveIdx in newTis (only if bank exists).
                                        std::vector<unsigned> warmCols;
                                        unsigned wColLo=p.width,wColHi=0u;
                                        if(bk) {
                                            double minX=infinity,maxX=-infinity;
                                            for(const std::size_t si:aliveIdx) {
                                                const auto& sl=sSlots[si];
                                                for(const std::size_t ti:newTis) {
                                                    if(sl.tr->levelMin[ti]>=seedCut||sl.tr->levelMax[ti]<seedCut)continue;
                                                    if(sl.tr->x[ti]-sl.halfW<minX)minX=sl.tr->x[ti]-sl.halfW;
                                                    if(sl.tr->x[ti]+sl.halfW>maxX)maxX=sl.tr->x[ti]+sl.halfW;
                                                }
                                            }
                                            if(minX<=maxX) {
                                                const double rL=std::max(fLeft,minX),rR=std::min(fRight,maxX);
                                                for(unsigned col=0u;col<p.width;++col) {
                                                    const double px0=(col-.5*p.width)*p.pixelPitchRad,px1=px0+p.pixelPitchRad;
                                                    if(std::min(rR,std::min(1.55,px1+margin))>std::max(rL,std::max(-1.55,px0-margin))) {
                                                        if(col<wColLo)wColLo=col;
                                                        wColHi=col+1u;
                                                        if(!bkEntry||!bkEntry->columnWarmed(col))warmCols.push_back(col);
                                                    }
                                                }
                                            }
                                        }
                                        std::vector<std::atomic<unsigned char>> stageFail(sSlots.size());
                                        for(std::size_t si=0u;si<sSlots.size();++si)stageFail[si].store(slotFail[si],std::memory_order_relaxed);
                                        std::atomic<std::size_t> nextWarm{0u};
                                        std::atomic<std::size_t> nextTiIdx{0u};
                                        const unsigned sw=std::min(workers,static_cast<unsigned>(std::max<std::size_t>(1u,newTis.size()+warmCols.size())));
                                        const auto runSeedStage=[&](unsigned worker) noexcept {
                                            while(bk) {
                                                const std::size_t wi=nextWarm.fetch_add(1u,std::memory_order_relaxed);
                                                if(wi>=warmCols.size())break;
                                                bk->ensureColumnV5(warmCols[wi]);
                                            }
                                            auto& ws=phaseWorkspacesV5[worker];
                                            std::array<std::size_t,16> bSlot{};
                                            std::array<std::array<double,4>,16> bReg{};
                                            std::array<double,16> bDot{},bErr{};
                                            while(true) {
                                                const std::size_t tIdx=nextTiIdx.fetch_add(1u,std::memory_order_relaxed);
                                                if(tIdx>=newTis.size())break;
                                                const std::size_t ti=newTis[tIdx];
                                                const auto colW=colReticleV5Ptr->view(ti);
                                                std::size_t pos=0u;
                                                while(pos<aliveIdx.size()) {
                                                    unsigned nB=0u;
                                                    while(pos<aliveIdx.size()&&nB<16u) {
                                                        const std::size_t si=aliveIdx[pos++];
                                                        if(stageFail[si].load(std::memory_order_relaxed))continue;
                                                        const auto& sl=sSlots[si];
                                                        const double lv0=sl.tr->levelMin[ti],lv1=sl.tr->levelMax[ti];
                                                        if(lv0>=seedCut){slotSubs[si*samplesSeed+ti]=gsPtr[ti];continue;}
                                                        const double xi=sl.tr->x[ti],yi=sl.tr->y[ti];
                                                        const std::array<double,4> reg{{xi-sl.halfW,xi+sl.halfW,yi-sl.halfH,yi+sl.halfH}};
                                                        if(sl.tr->subexposureSource.size()==samplesSeed&&lv1<seedCut) {
                                                            if(reg[0]>=fLeft&&reg[1]<=fRight&&reg[2]>=fBottom&&reg[3]<=fTop) {
                                                                slotSubs[si*samplesSeed+ti]=gsPtr[ti]-sl.areaScale*sl.tr->subexposureSource[ti];
                                                                continue;
                                                            }
                                                            double occDot=0.0;
                                                            if(contractPureGroundClippedV5(ti,reg,fLeft,fRight,fBottom,fTop,occDot)) {
                                                                slotSubs[si*samplesSeed+ti]=gsPtr[ti]-occDot;
                                                                continue;
                                                            }
                                                        }
                                                        if(eligible(reg)) {
                                                            if(!bk) {
                                                                const double occDot=evaluateDirectOccDotV5(colW,aa,bb,cc,fLeft,fRight,fBottom,fTop,
                                                                    reg[0],reg[1],reg[2],reg[3],seedCut);
                                                                slotSubs[si*samplesSeed+ti]=gsPtr[ti]-occDot;
                                                            } else {
                                                                bSlot[nB]=si;bReg[nB]=reg;++nB;
                                                            }
                                                        } else {
                                                            stageFail[si].store(1u,std::memory_order_relaxed);
                                                        }
                                                    }
                                                    if(nB==0u)continue;
                                                    if(bk->evaluateFastContractBatchV5(bReg.data(),nB,colW,bDot.data(),bErr.data())) {
                                                        for(unsigned bi=0u;bi<nB;++bi)
                                                            slotSubs[bSlot[bi]*samplesSeed+ti]=gsPtr[ti]-bDot[bi];
                                                    } else {
                                                        for(unsigned bi=0u;bi<nB;++bi) {
                                                            const std::size_t si=bSlot[bi];
                                                            double occDot=0.0,maxErr=0.0;
                                                            if(bk->evaluateFastContractV5(bReg[bi],colW,occDot,maxErr)) {
                                                                slotSubs[si*samplesSeed+ti]=gsPtr[ti]-occDot;
                                                            } else if(bk->evaluateFastIntoV5(bReg[bi],ws)&&ws.field.size()==pixels) {
                                                                double val=0.0;const double* fp=fl->data();const double* op=ws.field.data();
                                                                if(sparseMaskReadyV5&&powerOfTwoExposureV5) {
                                                                    const std::size_t bIdx=(*sparseOffsetV5Ptr)[ti],eIdx=(*sparseOffsetV5Ptr)[ti+1];
                                                                    accumulateSparseDiffV5(val,fp,op,sparsePixelV5Ptr->data(),
                                                                        sparseSolidV5Ptr->data(),sparseWeightV5Ptr->data(),bIdx,eIdx,pixelArea,invExposureV5);
                                                                } else {
                                                                    const double* wp=optics.timeWeights.data()+ti*pixels;
                                                                    const double* sp=optics.solidAngles.data();
                                                                    for(std::size_t i=0u;i<pixels;++i) {
                                                                        const double f=fp[i]-op[i];
                                                                        if(f!=0.0)val+=f*sp[i]*wp[i]/pixelArea/p.exposureSamples;
                                                                    }
                                                                }
                                                                slotSubs[si*samplesSeed+ti]=val;
                                                            } else {
                                                                stageFail[si].store(1u,std::memory_order_relaxed);
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        };
                                        runPoolOrSerial(sw,runSeedStage);
                                        if(bk&&bkEntry&&wColLo<wColHi)bkEntry->markWarmedRange(wColLo,wColHi);
                                        for(std::size_t si=0u;si<sSlots.size();++si)if(stageFail[si].load(std::memory_order_relaxed))slotFail[si]=1u;
                                        for(const unsigned j:map.phases)if(j<count)slotDonePhase[j]=1u;
                                    }
                                    const auto rows=map.phases.size();if(rows==0u||rows>count)continue;
                                    const auto apply=[&](const std::vector<double>& values) {
                                        std::vector<double> result(rows,0.0);
                                        for(std::size_t row=0u;row<rows;++row)
                                            for(std::size_t col=0u;col<rows;++col)result[row]+=map.matrix[row][col]*values[col];
                                        return result;
                                    };
                                    const double poleError=upperPositive(std::sqrt(static_cast<long double>(rows))*roundGamma(20)*polePhaseBound+16*static_cast<double>(rows)*tiny);
                                    const double projectionError=upperPositive(projectionRoundFactor*backgroundNormBound+4*static_cast<double>(count*optics.nuisance.size())*tiny*(1+projectionRoundFactor));
                                    const double projectedNorm=upperPositive((1+projectionRoundFactor)*backgroundNormBound);
                                    const double allowed=upperPositive(map.operatorBound*lop*fullNorm);
                                    std::vector<double> input(rows),sourceInput(rows);
                                    for(const std::size_t si:aliveIdx) {
                                        if(slotFail[si])continue;
                                        if(profile.enabled)++profile.subsetChecks;
                                        const auto& sl=sSlots[si];
                                        const auto& srcProj=sl.tr->projectedSource;
                                        const double sourceNorm=vectorUpper(srcProj);
                                        const double* subPtr=slotSubs.data()+si*samplesSeed;
                                        for(std::size_t row=0u;row<rows;++row) {
                                            const auto j=map.phases[row];
                                            double sum=0.0;
                                            const std::size_t baseTi=static_cast<std::size_t>(j)*p.exposureSamples;
                                            for(unsigned k=0u;k<p.exposureSamples;++k)sum+=subPtr[baseTi+k];
                                            input[row]=alpha*sum;
                                            sourceInput[row]=std::fma(-beta,srcProj[j-1u],srcProj[j]);
                                        }
                                        const double inputNorm=vectorUpper(input),sourceInputNorm=vectorUpper(sourceInput);
                                        const double backgroundError=upperPositive(map.operatorBound*(poleError+lop*(projectionError+roundGamma(5)*projectedNorm))+
                                            map.coefficientLeak+roundGamma(2*rows+4)*map.matrixNorm*inputNorm+static_cast<double>(rows*rows)*tiny);
                                        const double sourceError=upperPositive(map.operatorBound*(roundGamma(2)*sourceInputNorm+lop*roundGamma(5)*sourceNorm+static_cast<double>(rows)*tiny)+
                                            roundGamma(2*rows+4)*map.matrixNorm*sourceInputNorm+static_cast<double>(rows*rows)*tiny);
                                        std::array<std::vector<double>,2> columns{{apply(input),apply(sourceInput)}};
                                        if(certifiedSubsetRefusalV2(map.target,std::move(columns),map.targetError,{{backgroundError,sourceError}},allowed)) {
                                            if(profile.enabled)++profile.subsetRefusals;
                                            batchSeedRefused[sl.outIdx]=1u;
                                            sSlots[si].alive=false;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            for(std::size_t ci=0u;ci<seedCandidates.size()&&!unresolved;++ci) {
                Shape q=quantize(seedCandidates[ci]);
                for(unsigned br=0u;br<2u&&!unresolved;++br) {
                    if(batchSeedRefused[ci*2u+br])continue;
                    if(certifiedModeRefusal(q,br,selected.fit.cost+threshold2*variance))continue;
                    const auto alternative=solve(q,br);
                    if(alternative&&alternative->cost<=selected.fit.cost+threshold2*variance&&physical(q,br,*alternative))unresolved=true;
                }
            }
        }
        // Snapshot values are immutable: curvature adds cutoff neighbours but
        // never recursively grows the mode bank. All independent local basins
        // and all their reflected geometries visit the SAME complete cutoff
        // set, including rejected optimizer trials. Because finiteMirrorEnvelopeV1
        // is monotone-decreasing under added modes, scanning stops once
        // unresolved or once the mirror envelope is already refuted.
        std::vector<double> cutoffs;
        if(!unresolved){
            cutoffs.reserve(grounds.size());
            for(const auto& item:grounds)if(item.modeCandidate)cutoffs.push_back(item.cutoff);
        }
        if(profile.enabled)std::fprintf(stderr,
            "MOVING_MODE_BANK {\"read\":%.17g,\"geometries\":%zu,\"cutoffs\":%zu,\"initial_modes\":%zu,\"unresolved\":%d,\"initial_envelope\":%d}\n",
            measured.timeS,geometries.size(),cutoffs.size(),modes.size(),unresolved,
            ThermalReticleReceiverV1::finiteMirrorEnvelopeV1(c,modes).has_value());
        profile.checkpoint("modes.begin",selected.fit.cost/variance,unresolved);
        const auto visitModeCandidate=[&](const ModeGeometry& candidateGeometry,double cutoff) {
            auto q=candidateGeometry.shape;
            if(profile.enabled){++profile.modes;if(profile.modes%32==0)profile.checkpoint("modes.progress",selected.fit.cost/variance,unresolved);}
            q[6]=cutoff;
            if(candidateGeometry.branch==selected.branch&&exactCoordinates(q,selected.shape))return;
            if(certifiedModeRefusal(q,candidateGeometry.branch,selected.fit.cost+threshold2*variance))return;
            const auto alternative=solve(q,candidateGeometry.branch);
            if(!alternative||alternative->cost>selected.fit.cost+threshold2*variance)return;
            if(profile.enabled)++profile.admittedModes;
            std::array<double,3> budget{};if(!physical(q,candidateGeometry.branch,*alternative,&budget))return;
            if(std::any_of(budget.begin(),budget.end(),[](double x){return x<=0;})){unresolved=true;return;}
            if(const auto candidate=mode(q,candidateGeometry.branch,*alternative)) {
                modes.push_back(*candidate);
                if(!mirrorEnv.add(*candidate))unresolved=true;
            } else unresolved=true;
            if(profile.enabled)std::fprintf(stderr,
                "MOVING_MODE_ENVELOPE {\"read\":%.17g,\"visited\":%zu,\"admitted\":%zu,\"modes\":%zu,\"unresolved\":%d,\"finite\":%d}\n",
                measured.timeS,profile.modes,profile.admittedModes,modes.size(),unresolved,
                mirrorEnv.ok?1:0);
        };
        if(!unresolved&&!cutoffs.empty()&&!geometries.empty()) {
            // Partition pure sky/ground cutoffs (zero conic work) from horizon-band
            // cutoffs. Tile horizon-band cutoffs in chunks of <=32 so every bank
            // stays cached across all geometries while precomputing each geometry's
            // cutoff-independent Gaussian rectangle moments once per tile.
            double gMinLevel=infinity,gMaxLevel=-infinity;
            {
                std::vector<std::pair<Shape,unsigned>> geomBatch;
                geomBatch.reserve(geometries.size());
                for(const auto& g:geometries)geomBatch.emplace_back(g.shape,g.branch);
                prepareModeBatchV5(geomBatch);
            }
            for(const auto& g:geometries) {
                if(const auto* tr=prepare(g.shape,g.branch)) {
                    gMinLevel=std::min(gMinLevel,tr->minimumLevel);
                    gMaxLevel=std::max(gMaxLevel,tr->maximumLevel);
                }
            }
            const double bandPad=16.0*std::max(cutStep,p.pixelPitchRad)/1024.0;
            std::vector<double> plainCutoffs,horizonCutoffs;
            plainCutoffs.reserve(cutoffs.size());
            horizonCutoffs.reserve(cutoffs.size());
            for(const double cutoff:cutoffs) {
                if(gMinLevel<=gMaxLevel&&cutoff>=gMinLevel-bandPad&&cutoff<=gMaxLevel+bandPad)
                    horizonCutoffs.push_back(cutoff);
                else plainCutoffs.push_back(cutoff);
            }
            std::sort(horizonCutoffs.begin(),horizonCutoffs.end());
            const auto canPossiblyPassGeometry=[&](const ModeGeometry& mg) -> bool {
                if(!mirrorEnv.ok)return false;
                const auto& q=mg.shape;
                const auto rt=path(q,mg.branch);
                if(!rt||rt->domainBoundary)return false;
                const double w=q[4],h=q[5];
                if(!std::isfinite(w)||!std::isfinite(h)||w<0.0||h<0.0||w>=halfX||h>=halfY)return false;
                if(std::abs(q[0])>=halfX||std::abs(q[1])>=halfY||std::abs(q[2])>=halfX||std::abs(q[3])>=halfY)return false;
                const auto fp=photonAtState(*rt,first-measured.timeS);
                const auto lp=photonAtState(*rt,last-measured.timeS);
                if(!(fp.x>0.0)||!(lp.x>0.0))return false;
                const double fx=std::atan2(fp.y,fp.x),fy=std::atan2(fp.z,fp.x);
                const double lx=std::atan2(lp.y,lp.x),ly=std::atan2(lp.z,lp.x);
                if(fx-0.5*w<=-halfX||fx+0.5*w>=halfX||fy-0.5*h<=-halfY||fy+0.5*h>=halfY)return false;
                if(lx-0.5*w<=-halfX||lx+0.5*w>=halfX||ly-0.5*h<=-halfY||ly+0.5*h>=halfY)return false;
                if(!(norm(rt->readDerivative)*p.integrationTimeS<0.5))return false;
                const auto cap=directionAt(*rt,measured.measurementTimeS-measured.timeS);
                if(!(cap.x>0.0))return false;
                const double cx=std::atan2(cap.y,cap.x),cy=std::atan2(cap.z,cap.x);
                if(cx-0.5*w<=-halfX||cx+0.5*w>=halfX||cy-0.5*h<=-halfY||cy+0.5*h>=halfY)return false;
                if(std::max(mirrorEnv.lowX,cx-0.5*w)>std::min(mirrorEnv.highX,cx+0.5*w))return false;
                if(std::max(mirrorEnv.lowY,cy-0.5*h)>std::min(mirrorEnv.highY,cy+0.5*h))return false;
                const auto dir=unit(V{1.0,std::tan(cx),std::tan(cy)});
                if(!(mirrorEnv.clearance(dir)>0.0))return false;
                if(mirrorEnv.initialized) {
                    const double disp=std::nextafter(std::atan2(norm(cross(mirrorEnv.selectedRay,dir)),dot(mirrorEnv.selectedRay,dir)),infinity);
                    if(!std::isfinite(disp)||!(c.detector.detectionSigma*disp<mirrorEnv.selectedClearance))return false;
                }
                return true;
            };
            // Check geometries that immediately refute the mirror envelope first (exact
            // commutativity/associativity of finiteMirrorEnvelopeV1 over modes[1..]).
            std::vector<unsigned char> geomCanPass(geometries.size(),1u);
            std::vector<std::size_t> geomOrder;
            geomOrder.reserve(geometries.size());
            for(std::size_t gi=0u;gi<geometries.size();++gi) {
                geomCanPass[gi]=canPossiblyPassGeometry(geometries[gi])?1u:0u;
                if(!geomCanPass[gi])geomOrder.push_back(gi);
            }
            for(std::size_t gi=0u;gi<geometries.size();++gi) {
                if(geomCanPass[gi])geomOrder.push_back(gi);
            }
            const bool canMultiBankModes=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
                colReticleV5Ptr&&colReticleV5Ptr->ready&&!exactCalibration;
            const bool canPrecomputeRegions=regionalOperator==RegionalOperator::ConicFastV5&&certifiedArithmeticV2()&&
                !(colReticleV5Ptr&&colReticleV5Ptr->ready);
            if(!plainCutoffs.empty()) {
                if(canMultiBankModes) {
                    const double costLimit=selected.fit.cost+threshold2*variance;
                    for(const std::size_t gIdx:geomOrder) {
                        if(unresolved)break;
                        const auto& candidateGeometry=geometries[gIdx];
                        Trajectory* baseTr=prepare(candidateGeometry.shape,candidateGeometry.branch);
                        if(!baseTr||baseTr->path.stationary||!(candidateGeometry.shape[4]>0.0&&candidateGeometry.shape[5]>0.0)) {
                            for(const double cutoff:plainCutoffs) {
                                if(unresolved)break;
                                visitModeCandidate(candidateGeometry,cutoff);
                            }
                            continue;
                        }
                        const auto& v=baseTr->projectedSource;
                        const double vv=inner(v,v),yv=inner(data,v);
                        const double areaScale=(candidateGeometry.shape[4]*candidateGeometry.shape[5])/pixelArea;
                        std::vector<InfoBatchItemV5> pendingPlain;
                        pendingPlain.reserve(128u);
                        const auto flushPlain=[&]() {
                            if(pendingPlain.empty()||unresolved){pendingPlain.clear();return;}
                            if(pendingPlain.size()==1u) {
                                auto q=candidateGeometry.shape;q[6]=pendingPlain[0].cutoff;
                                if(const auto candidate=mode(q,candidateGeometry.branch,pendingPlain[0].fit)) {
                                    modes.push_back(*candidate);
                                    if(!mirrorEnv.add(*candidate))unresolved=true;
                                } else unresolved=true;
                                if(profile.enabled)std::fprintf(stderr,
                                    "MOVING_MODE_ENVELOPE {\"read\":%.17g,\"visited\":%zu,\"admitted\":%zu,\"modes\":%zu,\"unresolved\":%d,\"finite\":%d}\n",
                                    measured.timeS,profile.modes,profile.admittedModes,modes.size(),unresolved,mirrorEnv.ok?1:0);
                                pendingPlain.clear();
                                return;
                            }
                            for(auto& item:pendingPlain) {
                                if(!item.baseProj0) {
                                    if(const Ground* gResolved=calibration(item.cutoff))item.baseProj0=&gResolved->wave;
                                }
                            }
                            std::vector<std::optional<Information>> batchInfos;
                            std::vector<unsigned char> batchHandled;
                            informationBatchV5(candidateGeometry.shape,candidateGeometry.branch,baseTr,
                                pendingPlain,batchInfos,batchHandled);
                            for(std::size_t bi=0u;bi<pendingPlain.size()&&!unresolved;++bi) {
                                auto q=candidateGeometry.shape;q[6]=pendingPlain[bi].cutoff;
                                std::optional<std::array<double,5>> candidate;
                                if(batchHandled[bi]) {
                                    if(batchInfos[bi])candidate=modeFromInfo(q,candidateGeometry.branch,*batchInfos[bi]);
                                } else {
                                    candidate=mode(q,candidateGeometry.branch,pendingPlain[bi].fit);
                                }
                                if(candidate) {
                                    modes.push_back(*candidate);
                                    if(!mirrorEnv.add(*candidate))unresolved=true;
                                } else unresolved=true;
                                if(profile.enabled)std::fprintf(stderr,
                                    "MOVING_MODE_ENVELOPE {\"read\":%.17g,\"visited\":%zu,\"admitted\":%zu,\"modes\":%zu,\"unresolved\":%d,\"finite\":%d}\n",
                                    measured.timeS,profile.modes,profile.admittedModes,modes.size(),unresolved,mirrorEnv.ok?1:0);
                            }
                            pendingPlain.clear();
                        };
                        for(const double cutoff:plainCutoffs) {
                            if(unresolved)break;
                            auto q=candidateGeometry.shape;q[6]=cutoff;
                            if(profile.enabled){++profile.modes;if(profile.modes%32==0)profile.checkpoint("modes.progress",selected.fit.cost/variance,unresolved);}
                            if(candidateGeometry.branch==selected.branch&&exactCoordinates(q,selected.shape))continue;
                            if(baseTr->minimumLevel<cutoff&&baseTr->maximumLevel>=cutoff) {
                                flushPlain();
                                if(unresolved)break;
                                visitModeCandidate(candidateGeometry,cutoff);
                                continue;
                            }
                            const Ground* g=calibration(cutoff);
                            if(!g)continue;
                            ++diagnostic.basisEvaluations;
                            if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
                            const auto& u=g->wave;
                            const double uu2=inner(u,u),uv=inner(u,v),determinant=uu2*vv-uv*uv;
                            if(!(uu2>0.0)||!(vv>0.0)||!(determinant>128*epsilon*uu2*vv))continue;
                            const double yu=inner(data,u),b=(yu*vv-yv*uv)/determinant,d=(yv*uu2-yu*uv)/determinant;
                            const bool sourceRel=(baseTr->maximumLevel<cutoff);
                            Fit fit;fit.cost=0.0;fit.background=b;fit.source=d+(sourceRel?areaScale*b:0.0);
                            for(unsigned j=0u;j<count;++j){const double r=data[j]-b*u[j]-d*v[j];fit.cost+=r*r;}
                            if(!std::isfinite(fit.cost)||!std::isfinite(b)||!std::isfinite(fit.source)||fit.cost>costLimit)continue;
                            if(profile.enabled)++profile.admittedModes;
                            std::array<double,3> budget{};
                            if(!(g->hasDots?physicalFromDots(q,fit,sourceRel,g->dotUnif,g->dotTran,baseTr->rawSource,&budget)
                                           :physicalFromRaw(q,fit,sourceRel,g->raw,baseTr->rawSource,&budget)))continue;
                            if(std::any_of(budget.begin(),budget.end(),[](double x){return x<=0.0;})||!geomCanPass[gIdx]) {
                                flushPlain();
                                unresolved=true;
                                break;
                            }
                            pendingPlain.push_back({cutoff,fit,nullptr});
                            if(pendingPlain.size()>=128u)flushPlain();
                        }
                        flushPlain();
                    }
                } else {
                    for(const double cutoff:plainCutoffs) {
                        if(unresolved)break;
                        for(const std::size_t gIdx:geomOrder) {
                            if(unresolved)break;
                            visitModeCandidate(geometries[gIdx],cutoff);
                        }
                    }
                }
            }
            std::vector<Trajectory*> allPrecomputedTrajs;
            std::vector<std::size_t> geomAdmittedCounts(geometries.size(),0u);
            for(std::size_t tileBegin=0;tileBegin<horizonCutoffs.size()&&!unresolved;) {
                const std::size_t tileCap=(tileBegin==0u)?16u:((tileBegin<48u)?32u:128u);
                const std::size_t tileEnd=std::min(horizonCutoffs.size(),tileBegin+tileCap);
                double tileMin=infinity,tileMax=-infinity;
                for(std::size_t ci=tileBegin;ci<tileEnd;++ci) {
                    tileMin=std::min(tileMin,horizonCutoffs[ci]);
                    tileMax=std::max(tileMax,horizonCutoffs[ci]);
                }
                const double cutPad=2.0*(cutStep/1024.0);
                const std::shared_ptr<conic_moments_v4::Bank> prepBank=canPrecomputeRegions
                    ?getOrCreatePhaseBankV5(horizonCutoffs[tileBegin]):nullptr;
                for(const std::size_t gIdx:geomOrder) {
                    const auto& candidateGeometry=geometries[gIdx];
                    if(unresolved)break;
                    if(canMultiBankModes&&candidateGeometry.shape[4]>0&&candidateGeometry.shape[5]>0) {
                        Trajectory* baseTr=prepare(candidateGeometry.shape,candidateGeometry.branch);
                        if(baseTr&&!baseTr->path.stationary) {
                            const double costLimit=selected.fit.cost+threshold2*variance;
                            const std::size_t tileLen=tileEnd-tileBegin;
                            std::vector<int> tileToSolve(tileLen,-1);
                            std::vector<std::size_t> candKs;
                            std::vector<double> candCuts;
                            candKs.reserve(tileLen);candCuts.reserve(tileLen);
                            for(std::size_t k=0u;k<tileLen;++k) {
                                const double cut=horizonCutoffs[tileBegin+k];
                                auto q=candidateGeometry.shape;q[6]=cut;
                                if(candidateGeometry.branch==selected.branch&&exactCoordinates(q,selected.shape))continue;
                                if(baseTr->minimumLevel<cut&&baseTr->maximumLevel>=cut) {
                                    candKs.push_back(k);
                                    candCuts.push_back(cut);
                                }
                            }
                            std::vector<unsigned char> subRefused;
                            std::vector<double> subPrecompVals;
                            std::vector<unsigned char> subPhaseDone;
                            if(candCuts.size()>=2u) {
                                batchSubsetRefusalTileV5(candidateGeometry.shape,candidateGeometry.branch,baseTr,
                                    candCuts,costLimit,subRefused,subPrecompVals,subPhaseDone);
                            }
                            std::vector<double> straddleCuts;
                            std::vector<std::size_t> solveToPrecomp;
                            straddleCuts.reserve(candCuts.size());
                            solveToPrecomp.reserve(candCuts.size());
                            for(std::size_t ci=0u;ci<candCuts.size();++ci) {
                                const std::size_t k=candKs[ci];
                                const double cut=candCuts[ci];
                                if(ci<subRefused.size()&&subRefused[ci]==1u) {
                                    tileToSolve[k]=-2;
                                    continue;
                                }
                                if(candCuts.size()<2u) {
                                    auto q=candidateGeometry.shape;q[6]=cut;
                                    if(certifiedModeRefusal(q,candidateGeometry.branch,costLimit)) {
                                        tileToSolve[k]=-2;
                                        continue;
                                    }
                                }
                                tileToSolve[k]=static_cast<int>(straddleCuts.size());
                                straddleCuts.push_back(cut);
                                solveToPrecomp.push_back((ci<subRefused.size()&&subRefused[ci]==0u)?ci:static_cast<std::size_t>(-1));
                            }
                            std::vector<TileSolveResultV5> solveRes;
                            if(straddleCuts.size()>=2u) {
                                const bool usePre=!subPrecompVals.empty()&&subPhaseDone.size()==count;
                                solveTileBatchV5(candidateGeometry.shape,candidateGeometry.branch,baseTr,straddleCuts,solveRes,
                                    usePre?&subPrecompVals:nullptr,usePre?&subPhaseDone:nullptr,usePre?&solveToPrecomp:nullptr);
                            }
                            // Walk tile cutoffs in exact order; batch admitted straddling cutoffs
                            // through multi-bank informationBatchV5 with ramping chunk 1 -> 16 -> 128
                            // so early-exit unresolved preserves exact cutoff order & ground budgets.
                            struct PendingInfo {
                                std::size_t k=0;
                                double cutoff=0.0;
                                Fit fit{};
                                const std::vector<double>* proj0=nullptr;
                            };
                            std::vector<PendingInfo> pendingChunk;
                            pendingChunk.reserve(128u);
                            const auto flushPendingChunk=[&]() {
                                if(pendingChunk.empty()||unresolved) {pendingChunk.clear();return;}
                                if(pendingChunk.size()==1u) {
                                    auto q=candidateGeometry.shape;q[6]=pendingChunk[0].cutoff;
                                    if(const auto candidate=mode(q,candidateGeometry.branch,pendingChunk[0].fit)) {
                                        modes.push_back(*candidate);
                                        if(!mirrorEnv.add(*candidate))unresolved=true;
                                        else ++geomAdmittedCounts[gIdx];
                                    } else unresolved=true;
                                    if(profile.enabled)std::fprintf(stderr,
                                        "MOVING_MODE_ENVELOPE {\"read\":%.17g,\"visited\":%zu,\"admitted\":%zu,\"modes\":%zu,\"unresolved\":%d,\"finite\":%d}\n",
                                        measured.timeS,profile.modes,profile.admittedModes,modes.size(),unresolved,mirrorEnv.ok?1:0);
                                    pendingChunk.clear();
                                    return;
                                }
                                std::vector<InfoBatchItemV5> batchIn(pendingChunk.size());
                                for(std::size_t bi=0u;bi<pendingChunk.size();++bi) {
                                    const std::vector<double>* p0=pendingChunk[bi].proj0;
                                    if(!p0) {
                                        if(const Ground* gResolved=calibration(pendingChunk[bi].cutoff))p0=&gResolved->wave;
                                    }
                                    batchIn[bi]={pendingChunk[bi].cutoff,pendingChunk[bi].fit,p0};
                                }
                                std::vector<std::optional<Information>> batchInfos;
                                std::vector<unsigned char> batchHandled;
                                informationBatchV5(candidateGeometry.shape,candidateGeometry.branch,baseTr,
                                    batchIn,batchInfos,batchHandled);
                                for(std::size_t bi=0u;bi<pendingChunk.size()&&!unresolved;++bi) {
                                    auto q=candidateGeometry.shape;q[6]=pendingChunk[bi].cutoff;
                                    std::optional<std::array<double,5>> candidate;
                                    if(batchHandled[bi]) {
                                        if(batchInfos[bi])candidate=modeFromInfo(q,candidateGeometry.branch,*batchInfos[bi]);
                                    } else {
                                        candidate=mode(q,candidateGeometry.branch,pendingChunk[bi].fit);
                                    }
                                    if(candidate) {
                                        modes.push_back(*candidate);
                                        if(!mirrorEnv.add(*candidate))unresolved=true;
                                        else ++geomAdmittedCounts[gIdx];
                                    } else unresolved=true;
                                    if(profile.enabled)std::fprintf(stderr,
                                        "MOVING_MODE_ENVELOPE {\"read\":%.17g,\"visited\":%zu,\"admitted\":%zu,\"modes\":%zu,\"unresolved\":%d,\"finite\":%d}\n",
                                        measured.timeS,profile.modes,profile.admittedModes,modes.size(),unresolved,mirrorEnv.ok?1:0);
                                }
                                pendingChunk.clear();
                            };
                            const auto& baseV=baseTr->projectedSource;
                            const double baseVV=inner(baseV,baseV),baseYV=inner(data,baseV);
                            const double baseAreaScale=(candidateGeometry.shape[4]*candidateGeometry.shape[5])/pixelArea;
                            for(std::size_t k=0u;k<tileLen&&!unresolved;++k) {
                                const double cut=horizonCutoffs[tileBegin+k];
                                const int sIdx=tileToSolve[k];
                                if(sIdx==-2) {
                                    if(profile.enabled){++profile.modes;if(profile.modes%32==0)profile.checkpoint("modes.progress",selected.fit.cost/variance,unresolved);}
                                    continue;
                                }
                                if(sIdx>=0&&static_cast<std::size_t>(sIdx)<solveRes.size()) {
                                    const auto& sr=solveRes[static_cast<std::size_t>(sIdx)];
                                    if(sr.refused) {
                                        flushPendingChunk();
                                        if(unresolved)break;
                                        diagnostic.refusal=22;unresolved=true;break;
                                    }
                                    if(sr.valid) {
                                        if(profile.enabled){++profile.modes;if(profile.modes%32==0)profile.checkpoint("modes.progress",selected.fit.cost/variance,unresolved);}
                                        if(sr.fit.cost>costLimit)continue;
                                        if(profile.enabled)++profile.admittedModes;
                                        auto q=candidateGeometry.shape;q[6]=cut;
                                        std::array<double,3> budget{};
                                        if(!physicalFromRaw(q,sr.fit,false,sr.raw0,baseTr->rawSource,&budget))continue;
                                        if(std::any_of(budget.begin(),budget.end(),[](double x){return x<=0;})||!geomCanPass[gIdx]) {
                                            flushPendingChunk();
                                            unresolved=true;
                                            break;
                                        }
                                        const std::size_t chunkCap=(geomAdmittedCounts[gIdx]==0u)?1u:
                                            (geomAdmittedCounts[gIdx]<17u?16u:128u);
                                        pendingChunk.push_back({k,cut,sr.fit,&sr.proj0});
                                        if(pendingChunk.size()>=chunkCap)flushPendingChunk();
                                        continue;
                                    }
                                }
                                // Handle non-straddling cutoffs in horizonCutoffs inline without shattering pendingChunk!
                                if(sIdx==-1&&!(baseTr->minimumLevel<cut&&baseTr->maximumLevel>=cut)) {
                                    auto q=candidateGeometry.shape;q[6]=cut;
                                    if(profile.enabled){++profile.modes;if(profile.modes%32==0)profile.checkpoint("modes.progress",selected.fit.cost/variance,unresolved);}
                                    if(candidateGeometry.branch==selected.branch&&exactCoordinates(q,selected.shape))continue;
                                    const Ground* g=calibration(cut);
                                    if(!g)continue;
                                    ++diagnostic.basisEvaluations;
                                    if(profile.enabled)++profile.calls[LocalProfile::BasisWork];
                                    const auto& u=g->wave;
                                    const double uu2=inner(u,u),uv=inner(u,baseV),determinant=uu2*baseVV-uv*uv;
                                    if(!(uu2>0.0)||!(baseVV>0.0)||!(determinant>128*epsilon*uu2*baseVV))continue;
                                    const double yu=inner(data,u),b=(yu*baseVV-baseYV*uv)/determinant,d=(baseYV*uu2-yu*uv)/determinant;
                                    const bool sourceRel=(baseTr->maximumLevel<cut);
                                    Fit fit;fit.cost=0.0;fit.background=b;fit.source=d+(sourceRel?baseAreaScale*b:0.0);
                                    for(unsigned j=0u;j<count;++j){const double r=data[j]-b*u[j]-d*baseV[j];fit.cost+=r*r;}
                                    if(!std::isfinite(fit.cost)||!std::isfinite(b)||!std::isfinite(fit.source)||fit.cost>costLimit)continue;
                                    if(profile.enabled)++profile.admittedModes;
                                    std::array<double,3> budget{};
                                    if(!(g->hasDots?physicalFromDots(q,fit,sourceRel,g->dotUnif,g->dotTran,baseTr->rawSource,&budget)
                                           :physicalFromRaw(q,fit,sourceRel,g->raw,baseTr->rawSource,&budget)))continue;
                                    if(std::any_of(budget.begin(),budget.end(),[](double x){return x<=0.0;})||!geomCanPass[gIdx]) {
                                        flushPendingChunk();
                                        unresolved=true;
                                        break;
                                    }
                                    const std::size_t chunkCap=(geomAdmittedCounts[gIdx]==0u)?1u:
                                        (geomAdmittedCounts[gIdx]<17u?16u:128u);
                                    pendingChunk.push_back({k,cut,fit,nullptr});
                                    if(pendingChunk.size()>=chunkCap)flushPendingChunk();
                                    continue;
                                }
                                flushPendingChunk();
                                if(unresolved)break;
                                const std::size_t beforeModes=modes.size();
                                visitModeCandidate(candidateGeometry,cut);
                                if(!unresolved&&modes.size()>beforeModes)++geomAdmittedCounts[gIdx];
                            }
                            flushPendingChunk();
                            continue;
                        }
                    }
                    std::vector<Trajectory*> geomTrajs;
                    const auto addUniqueTraj=[&](Trajectory* tr) {
                        if(!tr||tr->path.stationary)return;
                        if(std::find(geomTrajs.begin(),geomTrajs.end(),tr)==geomTrajs.end())geomTrajs.push_back(tr);
                    };
                    if(prepBank&&candidateGeometry.shape[4]>0&&candidateGeometry.shape[5]>0) {
                        Trajectory* baseTr=prepare(candidateGeometry.shape,candidateGeometry.branch);
                        unsigned crossingCutsInTile=0u;
                        if(baseTr&&!baseTr->path.stationary) {
                            for(std::size_t ci=tileBegin;ci<tileEnd;++ci) {
                                const double cut=horizonCutoffs[ci];
                                if(baseTr->minimumLevel<cut+cutPad&&baseTr->maximumLevel>=cut-cutPad)
                                    ++crossingCutsInTile;
                            }
                        }
                        struct PrepTask {Trajectory* traj;std::size_t ti;};
                        std::vector<PrepTask> tasks;
                        const double marginP=9*p.psfSigmaRad,hxP=.5*p.width*p.pixelPitchRad,hyP=.5*p.height*p.pixelPitchRad;
                        const double fLP=std::max(-1.55,-hxP-marginP),fRP=std::min(1.55,hxP+marginP);
                        const double fBP=std::max(-1.55,-hyP-marginP),fTP=std::min(1.55,hyP+marginP);
                        if(crossingCutsInTile>=2u) {
                            addUniqueTraj(baseTr);
                            for(Trajectory* tr:geomTrajs) {
                                if(tr->minimumLevel>=tileMax+cutPad||tr->maximumLevel<tileMin-cutPad)continue;
                                if(tr->precomputedRegions.size()!=tr->x.size())tr->precomputedRegions.resize(tr->x.size());
                                if(std::find(allPrecomputedTrajs.begin(),allPrecomputedTrajs.end(),tr)==allPrecomputedTrajs.end())
                                    allPrecomputedTrajs.push_back(tr);
                                const double halfW=.5*tr->shape[4],halfH=.5*tr->shape[5];
                                for(std::size_t ti=0;ti<tr->x.size();++ti) {
                                    if(tr->precomputedRegions[ti].valid)continue;
                                    if(tr->levelMin[ti]>=tileMax+cutPad)continue;
                                    if(tr->levelMax[ti]<tileMin-cutPad&&
                                       tr->x[ti]-halfW>=fLP&&tr->x[ti]+halfW<=fRP&&
                                       tr->y[ti]-halfH>=fBP&&tr->y[ti]+halfH<=fTP)continue;
                                    tasks.push_back({tr,ti});
                                }
                            }
                        }
                        if(!tasks.empty()) {
                            const unsigned maxW=ReticleNestedPoolGuard::maxWorkers(maximumPhaseWorkersV5);
                            const unsigned workers=std::min<unsigned>(maxW,static_cast<unsigned>(tasks.size()));
                            if(workers>=2u&&phasePoolV5.syncEnvironment()) {
                                std::atomic<std::size_t> nextTask{0u};
                                const auto runPrep=[&](unsigned) noexcept {
                                    while(true) {
                                        const std::size_t idx=nextTask.fetch_add(1u,std::memory_order_relaxed);
                                        if(idx>=tasks.size())break;
                                        auto& task=tasks[idx];
                                        const auto* tr=task.traj;
                                        const std::size_t ti=task.ti;
                                        const std::array<double,4> reg{{tr->x[ti]-.5*tr->shape[4],tr->x[ti]+.5*tr->shape[4],tr->y[ti]-.5*tr->shape[5],tr->y[ti]+.5*tr->shape[5]}};
                                        (void)prepBank->prepareRegionV5(reg,task.traj->precomputedRegions[ti]);
                                    }
                                };
                                phasePoolV5.run(workers,runPrep);
                            } else {
                                for(auto& task:tasks) {
                                    const auto* tr=task.traj;
                                    const std::size_t ti=task.ti;
                                    const std::array<double,4> reg{{tr->x[ti]-.5*tr->shape[4],tr->x[ti]+.5*tr->shape[4],tr->y[ti]-.5*tr->shape[5],tr->y[ti]+.5*tr->shape[5]}};
                                    (void)prepBank->prepareRegionV5(reg,task.traj->precomputedRegions[ti]);
                                }
                            }
                        }
                    }
                    for(std::size_t ci=tileBegin;ci<tileEnd&&!unresolved;++ci) {
                        visitModeCandidate(candidateGeometry,horizonCutoffs[ci]);
                    }
                }
                tileBegin=tileEnd;
            }
            for(Trajectory* tr:allPrecomputedTrajs) {
                std::vector<conic_moments_v4::RegionMoments>().swap(tr->precomputedRegions);
            }
        }
        profile.checkpoint("modes.end",selected.fit.cost/variance,unresolved);
        diagnostic.nullResidual=nullCost/variance;
        if(diagnostic.refusal==21||diagnostic.refusal==22)return;
        // Score cap makes the2D Gaussian-projection bound explicit even when
        // a constrained raw null cannot choose zero contrast. It never treats
        // an impossible raw null as a physical background explanation.
        const double gain=std::max(0.,std::min(nullCost-selected.fit.cost,dataNorm-selected.fit.cost))/variance;
        diagnostic.refusal=7;if(gain<threshold2)return;
        const auto envelope=!unresolved?ThermalReticleReceiverV1::finiteMirrorEnvelopeV1(c,modes):std::nullopt;
        const bool compact=selected.shape[4]<halfX||selected.shape[5]<halfY;
        const double x=std::atan2(capture.y,capture.x),y=std::atan2(capture.z,capture.x);
        const bool nearStop=std::hypot(x,y)>=.75*c.stopRadiusRad;
        diagnostic.refusal=8;if(!envelope&&!compact&&!nearStop)return;
        const double radius=std::atan(std::hypot(std::tan(halfX),std::tan(halfY)));
        ThermalImageFeatureV1 feature;feature.direction=diagnostic.captureDirection;feature.signalToNoise=std::sqrt(gain);
        feature.angularVarianceRad2=envelope?*envelope:4*radius*radius;
        feature.signedContrastElectrons=selected.fit.source;feature.extent.widthRad=selected.shape[4];feature.extent.heightRad=selected.shape[5];
        feature.centroidColumn=x/p.pixelPitchRad+.5*p.width;feature.centroidRow=y/p.pixelPitchRad+.5*p.height;
        output.features.push_back(feature);output.bearingResolved=true;output.preciseBearing=envelope.has_value();
        output.fitSnr=feature.signalToNoise;output.fitResidual=diagnostic.residual;
        diagnostic.accepted=true;diagnostic.precise=envelope.has_value();diagnostic.angularVarianceRad2=feature.angularVarianceRad2;diagnostic.refusal=9;
    }
};
bool validOptics(const Optics& optics) {
    const auto& c=optics.policy;const auto pixels=static_cast<std::size_t>(c.detector.width)*c.detector.height;
    return ThermalReticleReceiverV1::validConfig(c)&&optics.weights.size()==pixels*c.samplesPerScan&&
        optics.timeWeights.size()==pixels*c.samplesPerScan*c.detector.exposureSamples&&optics.solidAngles.size()==pixels&&
        optics.flat.size()==c.samplesPerScan&&static_cast<bool>(optics.staticSourceRaw)&&
        std::all_of(optics.nuisance.begin(),optics.nuisance.end(),[&](const auto& column){return column.size()==c.samplesPerScan;});
}
}
std::shared_ptr<WorkerPool> makeWorkerPoolV5() {
    return std::make_shared<WorkerPool>();
}
void runWorkerPoolV5(WorkerPool& pool,unsigned workers,void (*fn)(const void*,unsigned),const void* context) {
    if(!fn)return;
    if(workers<=1u){fn(context,0u);return;}
    if(pool.pool.syncEnvironment()) {
        const auto dispatch=[&](unsigned id) noexcept {fn(context,id);};
        pool.pool.run(workers,dispatch);
    } else {
        fn(context,0u);
    }
}
std::shared_ptr<const OpticsCache> makeOpticsCacheV5(const Optics& optics) {
    auto cache=std::make_shared<OpticsCache>();
    populateCachedOpticsDataV5(optics,cache->data);
    return cache;
}
bool subsetCertificateArithmeticV2() noexcept {return certifiedArithmeticV2();}
bool certifiedSubsetRefusalV2(const std::vector<double>& target,
    const std::array<std::vector<double>,2>& columns,double targetError,
    const std::array<double,2>& columnErrors,double allowedResidualNorm) {
    return certifiedTwoColumnRefusal(target,columns,targetError,columnErrors,allowedResidualNorm);
}
void infer(const Optics& optics,ThermalReticleResultV1& result,V pointing,V up,ThermalReticleMovingDiagnostic* output) {
    infer(optics,result,pointing,up,output,nullptr);
}
void infer(const Optics& optics,ThermalReticleResultV1& result,V pointing,V up,ThermalReticleMovingDiagnostic* output,
    const ThermalReticleMeasuredPrior* prior) {
    ThermalReticleMovingDiagnostic diagnostic;diagnostic.refusal=1;
    const auto& c=optics.policy;
    const auto validTime=[](double x){return std::isfinite(x)&&x>=0;};
    if(!validOptics(optics)||!result.valid||!result.complete||result.saturated||!result.features.empty()||
       result.measuredElectrons.size()!=c.samplesPerScan||!std::isfinite(result.varianceBoundElectrons2)||result.varianceBoundElectrons2<=0||
       !finite(pointing)||!(norm(pointing)>0)||!finite(up)||std::abs(norm(up)-1)>1e-6||
       !validTime(result.timeS)||!validTime(result.exposureStartTimeS)||!validTime(result.exposureEndTimeS)||!validTime(result.measurementTimeS)||
       !(result.exposureEndTimeS>result.exposureStartTimeS)||result.timeS<result.exposureEndTimeS||
       !std::all_of(result.measuredElectrons.begin(),result.measuredElectrons.end(),[](double x){return std::isfinite(x)&&x>=0;})) {
        if(output)*output=diagnostic;
        return;
    }
    conic_moments_v4::ScopedX87ExtendedPrecision x87PrecisionGuard;
    Inverse inverse(optics,result,pointing,up,RegionalOperator::ConicFastV5,prior);inverse.run(result);if(output)*output=inverse.diagnostic;
}
std::optional<std::array<std::vector<double>,2>> calibrateBasis(const Optics& optics,
    const ThermalReticleResultV1& clock,V pointing,V up,const Shape& q,unsigned branch) {
    if(!validOptics(optics)||clock.measuredElectrons.size()!=optics.policy.samplesPerScan||
       !std::isfinite(clock.varianceBoundElectrons2)||clock.varianceBoundElectrons2<=0||
       !finite(pointing)||norm(pointing)<=0||!finite(up)||std::abs(norm(up)-1)>1e-6)return std::nullopt;
    Inverse inverse(optics,clock,pointing,up,RegionalOperator::LegacyV2);const auto values=inverse.basis(q,branch);
    if(!values)return std::nullopt;
    // Return canonical sky-relative columns even if a ground-relative contrast
    // was used as an exact internal change of linear coordinates.
    auto raw=values->raw;
    if(values->sourceRelativeGround)for(unsigned j=0;j<optics.policy.samplesPerScan;++j)
        raw[0][j]-=q[4]*q[5]/(optics.policy.detector.pixelPitchRad*optics.policy.detector.pixelPitchRad)*raw[1][j];
    return raw;
}
// Explicit versioned calibration of the production V4 regional operator.
std::optional<std::array<std::vector<double>,2>> calibrateBasisV4(const Optics& optics,
    const ThermalReticleResultV1& clock,V pointing,V up,const Shape& q,unsigned branch) {
    if(!validOptics(optics)||clock.measuredElectrons.size()!=optics.policy.samplesPerScan||
       !std::isfinite(clock.varianceBoundElectrons2)||clock.varianceBoundElectrons2<=0||
       !finite(pointing)||norm(pointing)<=0||!finite(up)||std::abs(norm(up)-1)>1e-6)return std::nullopt;
    conic_moments_v4::ScopedX87ExtendedPrecision x87PrecisionGuard;
    Inverse inverse(optics,clock,pointing,up,RegionalOperator::ConicV4);const auto values=inverse.basis(q,branch);
    if(!values)return std::nullopt;
    // Return canonical sky-relative columns even if a ground-relative contrast
    // was used as an exact internal change of linear coordinates.
    auto raw=values->raw;
    if(values->sourceRelativeGround)for(unsigned j=0;j<optics.policy.samplesPerScan;++j)
        raw[0][j]-=q[4]*q[5]/(optics.policy.detector.pixelPitchRad*optics.policy.detector.pixelPitchRad)*raw[1][j];
    return raw;
}

// Explicit version5 uses bounded fast moments and exact-order sparse source sums.
std::optional<std::array<std::vector<double>,2>> calibrateBasisV5(const Optics& optics,
    const ThermalReticleResultV1& clock,V pointing,V up,const Shape& q,unsigned branch) {
    if(!validOptics(optics)||clock.measuredElectrons.size()!=optics.policy.samplesPerScan||
       !std::isfinite(clock.varianceBoundElectrons2)||clock.varianceBoundElectrons2<=0||
       !finite(pointing)||norm(pointing)<=0||!finite(up)||std::abs(norm(up)-1)>1e-6)return std::nullopt;
    conic_moments_v4::ScopedX87ExtendedPrecision x87PrecisionGuard;
    Inverse inverse(optics,clock,pointing,up,RegionalOperator::ConicFastV5,nullptr,true);const auto values=inverse.basis(q,branch);
    if(!values)return std::nullopt;
    // Return canonical sky-relative columns even if a ground-relative contrast
    // was used as an exact internal change of linear coordinates.
    auto raw=values->raw;
    if(values->sourceRelativeGround)for(unsigned j=0;j<optics.policy.samplesPerScan;++j)
        raw[0][j]-=q[4]*q[5]/(optics.policy.detector.pixelPitchRad*optics.policy.detector.pixelPitchRad)*raw[1][j];
    return raw;
}
}
