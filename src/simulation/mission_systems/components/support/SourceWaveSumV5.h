#pragma once

// Internal exact-order source-wave summation. This is not a public SDK type.
#include <array>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>
#if (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__)
#include <immintrin.h>
#define FSIM_SOURCE_WAVE_HAS_AVX2 1
#else
#define FSIM_SOURCE_WAVE_HAS_AVX2 0
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
#include <xmmintrin.h>
#endif
#endif

namespace fsim::ms::components::source_wave_sum_v5 {

inline bool arithmeticV5() noexcept {
#if FLT_EVAL_METHOD != 0 || defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__>0)
    return false;
#endif
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
    if((_mm_getcsr()&0xe040u)!=0)return false; // FTZ, DAZ, or non-nearest.
#else
    return false;
#endif
    return std::numeric_limits<double>::is_iec559&&std::fegetround()==FE_TONEAREST;
}

class OpticsV5 {
    // The inverse borrows these immutable arrays for one synchronous call.
    // No reference escapes the inverse lifetime and no cache is global.
    const std::vector<double>& solidAngles;
    const std::vector<double>& timeWeights;
    const unsigned width,height,exposureSamples;
    const std::size_t pixels,samples;
    const double pixelArea;
    bool powerOfTwoExposure=false;
    double invExposure=0.0;
    bool domain=false;
    std::vector<int> activeColMin,activeColMax,activeRowMin,activeRowMax;
    // Precomputed row-major combined optical weights: (solidAngles[idx]/pixelArea)*(timeWeights[ti,idx]/exposureSamples)
    // and per-(ti, row) nonzero column bounds for branchless AVX2 FMA row contraction.
    std::vector<double> weightedRowMajor;
    std::vector<std::uint16_t> rowColBegin,rowColEnd;
    // Phase-base (k=0) contiguous optical weights (4x smaller than weightedRowMajor),
    // 2D integral image P2D for O(1) flat-interior box collapse, and sparse deltas for k>=1.
    unsigned phasesCount=0u;
    std::vector<double> phaseBaseWm;
    std::vector<double> phase2DPref;
    std::vector<std::uint16_t> phaseRowColBegin,phaseRowColEnd;
    std::vector<int> phaseActiveColMin,phaseActiveColMax,phaseActiveRowMin,phaseActiveRowMax;
    std::vector<std::uint8_t> phaseHasDelta;
    std::vector<std::uint32_t> deltaRowOff;
    std::vector<std::uint8_t> deltaRow,deltaCol;
    std::vector<double> deltaW;
#if FSIM_SOURCE_WAVE_HAS_AVX2
    __attribute__((target("avx2,fma")))
    static double dotColStripAvx2(const double* __restrict pHi,const double* __restrict pLo,
        const double* __restrict xP,unsigned c0,unsigned c1) noexcept {
        __m256d acc=_mm256_setzero_pd();
        unsigned c=c0;
        for(;c+4u<=c1;c+=4u) {
            const __m256d d1=_mm256_sub_pd(_mm256_loadu_pd(pHi+c+1u),_mm256_loadu_pd(pLo+c+1u));
            const __m256d d0=_mm256_sub_pd(_mm256_loadu_pd(pHi+c),_mm256_loadu_pd(pLo+c));
            acc=_mm256_fmadd_pd(_mm256_loadu_pd(xP+c),_mm256_sub_pd(d1,d0),acc);
        }
        double s=hsumAvx2(acc);
        for(;c<c1;++c)s+=xP[c]*((pHi[c+1u]-pLo[c+1u])-(pHi[c]-pLo[c]));
        return s;
    }
    __attribute__((target("avx2,fma")))
    static void dotColStrip3Avx2(const double* __restrict pHi,const double* __restrict pLo,
        const double* __restrict x0,const double* __restrict x1,const double* __restrict x2,
        unsigned c0,unsigned c1,double& o0,double& o1,double& o2) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd();
        unsigned c=c0;
        for(;c+4u<=c1;c+=4u) {
            const __m256d d1=_mm256_sub_pd(_mm256_loadu_pd(pHi+c+1u),_mm256_loadu_pd(pLo+c+1u));
            const __m256d d0=_mm256_sub_pd(_mm256_loadu_pd(pHi+c),_mm256_loadu_pd(pLo+c));
            const __m256d vw=_mm256_sub_pd(d1,d0);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+c),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+c),vw,a1);
            a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+c),vw,a2);
        }
        double s0=hsumAvx2(a0),s1=hsumAvx2(a1),s2=hsumAvx2(a2);
        for(;c<c1;++c) {
            const double w=(pHi[c+1u]-pLo[c+1u])-(pHi[c]-pLo[c]);
            s0+=x0[c]*w;s1+=x1[c]*w;s2+=x2[c]*w;
        }
        o0=s0;o1=s1;o2=s2;
    }
    static inline bool hasAvx2Fma() noexcept {
        static const bool supported=__builtin_cpu_supports("avx2")&&__builtin_cpu_supports("fma");
        return supported;
    }
    __attribute__((target("avx2,fma")))
    static double dotRowAvx2(const double* __restrict a,const double* __restrict b,unsigned n) noexcept {
        __m256d acc0=_mm256_setzero_pd(),acc1=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+8u<=n;i+=8u) {
            acc0=_mm256_fmadd_pd(_mm256_loadu_pd(a+i),_mm256_loadu_pd(b+i),acc0);
            acc1=_mm256_fmadd_pd(_mm256_loadu_pd(a+i+4u),_mm256_loadu_pd(b+i+4u),acc1);
        }
        acc0=_mm256_add_pd(acc0,acc1);
        for(;i+4u<=n;i+=4u)acc0=_mm256_fmadd_pd(_mm256_loadu_pd(a+i),_mm256_loadu_pd(b+i),acc0);
        alignas(32) double tmp[4];
        _mm256_store_pd(tmp,acc0);
        double s=(tmp[0]+tmp[1])+(tmp[2]+tmp[3]);
        for(;i<n;++i)s+=a[i]*b[i];
        return s;
    }
    __attribute__((target("avx2,fma")))
    static void dotRow4Avx2(const double* __restrict wm,
        const double* x0,const double* x1,const double* x2,const double* x3,
        unsigned n,double& d0,double& d1,double& d2,double& d3) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+4u<=n;i+=4u) {
            const __m256d vw=_mm256_loadu_pd(wm+i);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
            a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
            a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
        }
        alignas(32) double t0[4],t1[4],t2[4],t3[4];
        _mm256_store_pd(t0,a0);_mm256_store_pd(t1,a1);_mm256_store_pd(t2,a2);_mm256_store_pd(t3,a3);
        double s0=(t0[0]+t0[1])+(t0[2]+t0[3]);
        double s1=(t1[0]+t1[1])+(t1[2]+t1[3]);
        double s2=(t2[0]+t2[1])+(t2[2]+t2[3]);
        double s3=(t3[0]+t3[1])+(t3[2]+t3[3]);
        for(;i<n;++i) {
            const double w=wm[i];
            s0+=x0[i]*w;s1+=x1[i]*w;s2+=x2[i]*w;s3+=x3[i]*w;
        }
        d0=s0;d1=s1;d2=s2;d3=s3;
    }
    __attribute__((target("avx2,fma")))
    static inline double hsumAvx2(__m256d v) noexcept {
        alignas(32) double t[4];
        _mm256_store_pd(t,v);
        return (t[0]+t[1])+(t[2]+t[3]);
    }
    __attribute__((target("avx2,fma")))
    static void dotRow3Avx2(const double* __restrict wm,
        const double* x0,const double* x1,const double* x2,
        unsigned n,double& d0,double& d1,double& d2) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+4u<=n;i+=4u) {
            const __m256d vw=_mm256_loadu_pd(wm+i);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
            a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
        }
        double s0=hsumAvx2(a0),s1=hsumAvx2(a1),s2=hsumAvx2(a2);
        for(;i<n;++i) {
            const double w=wm[i];
            s0+=x0[i]*w;s1+=x1[i]*w;s2+=x2[i]*w;
        }
        d0=s0;d1=s1;d2=s2;
    }
    __attribute__((target("avx2,fma")))
    static void dotRow2Avx2(const double* __restrict wm,
        const double* x0,const double* x1,
        unsigned n,double& d0,double& d1) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+4u<=n;i+=4u) {
            const __m256d vw=_mm256_loadu_pd(wm+i);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
        }
        double s0=hsumAvx2(a0),s1=hsumAvx2(a1);
        for(;i<n;++i) {
            const double w=wm[i];
            s0+=x0[i]*w;s1+=x1[i]*w;
        }
        d0=s0;d1=s1;
    }
    __attribute__((target("avx2,fma")))
    static void dotRowMultiAvx2(const double* __restrict wm,
        const double* const* xPtrs,unsigned kCount,unsigned n,double* __restrict out) noexcept {
        // Stream wm once for up to 12 unique x-vectors (<=14 live YMM registers, zero spills).
        if(kCount==12u) {
            __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
            __m256d a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd(),a6=_mm256_setzero_pd(),a7=_mm256_setzero_pd();
            __m256d a8=_mm256_setzero_pd(),a9=_mm256_setzero_pd(),a10=_mm256_setzero_pd(),a11=_mm256_setzero_pd();
            const double* x0=xPtrs[0],*x1=xPtrs[1],*x2=xPtrs[2],*x3=xPtrs[3];
            const double* x4=xPtrs[4],*x5=xPtrs[5],*x6=xPtrs[6],*x7=xPtrs[7];
            const double* x8=xPtrs[8],*x9=xPtrs[9],*x10=xPtrs[10],*x11=xPtrs[11];
            unsigned i=0;
            for(;i+4u<=n;i+=4u) {
                const __m256d vw=_mm256_loadu_pd(wm+i);
                a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
                a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
                a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
                a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
                a4=_mm256_fmadd_pd(_mm256_loadu_pd(x4+i),vw,a4);
                a5=_mm256_fmadd_pd(_mm256_loadu_pd(x5+i),vw,a5);
                a6=_mm256_fmadd_pd(_mm256_loadu_pd(x6+i),vw,a6);
                a7=_mm256_fmadd_pd(_mm256_loadu_pd(x7+i),vw,a7);
                a8=_mm256_fmadd_pd(_mm256_loadu_pd(x8+i),vw,a8);
                a9=_mm256_fmadd_pd(_mm256_loadu_pd(x9+i),vw,a9);
                a10=_mm256_fmadd_pd(_mm256_loadu_pd(x10+i),vw,a10);
                a11=_mm256_fmadd_pd(_mm256_loadu_pd(x11+i),vw,a11);
            }
            out[0]=hsumAvx2(a0);out[1]=hsumAvx2(a1);out[2]=hsumAvx2(a2);out[3]=hsumAvx2(a3);
            out[4]=hsumAvx2(a4);out[5]=hsumAvx2(a5);out[6]=hsumAvx2(a6);out[7]=hsumAvx2(a7);
            out[8]=hsumAvx2(a8);out[9]=hsumAvx2(a9);out[10]=hsumAvx2(a10);out[11]=hsumAvx2(a11);
            for(;i<n;++i) {
                const double w=wm[i];
                out[0]+=x0[i]*w;out[1]+=x1[i]*w;out[2]+=x2[i]*w;out[3]+=x3[i]*w;
                out[4]+=x4[i]*w;out[5]+=x5[i]*w;out[6]+=x6[i]*w;out[7]+=x7[i]*w;
                out[8]+=x8[i]*w;out[9]+=x9[i]*w;out[10]+=x10[i]*w;out[11]+=x11[i]*w;
            }
            return;
        }
        if(kCount==11u) {
            __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
            __m256d a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd(),a6=_mm256_setzero_pd(),a7=_mm256_setzero_pd();
            __m256d a8=_mm256_setzero_pd(),a9=_mm256_setzero_pd(),a10=_mm256_setzero_pd();
            const double* x0=xPtrs[0],*x1=xPtrs[1],*x2=xPtrs[2],*x3=xPtrs[3];
            const double* x4=xPtrs[4],*x5=xPtrs[5],*x6=xPtrs[6],*x7=xPtrs[7];
            const double* x8=xPtrs[8],*x9=xPtrs[9],*x10=xPtrs[10];
            unsigned i=0;
            for(;i+4u<=n;i+=4u) {
                const __m256d vw=_mm256_loadu_pd(wm+i);
                a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
                a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
                a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
                a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
                a4=_mm256_fmadd_pd(_mm256_loadu_pd(x4+i),vw,a4);
                a5=_mm256_fmadd_pd(_mm256_loadu_pd(x5+i),vw,a5);
                a6=_mm256_fmadd_pd(_mm256_loadu_pd(x6+i),vw,a6);
                a7=_mm256_fmadd_pd(_mm256_loadu_pd(x7+i),vw,a7);
                a8=_mm256_fmadd_pd(_mm256_loadu_pd(x8+i),vw,a8);
                a9=_mm256_fmadd_pd(_mm256_loadu_pd(x9+i),vw,a9);
                a10=_mm256_fmadd_pd(_mm256_loadu_pd(x10+i),vw,a10);
            }
            out[0]=hsumAvx2(a0);out[1]=hsumAvx2(a1);out[2]=hsumAvx2(a2);out[3]=hsumAvx2(a3);
            out[4]=hsumAvx2(a4);out[5]=hsumAvx2(a5);out[6]=hsumAvx2(a6);out[7]=hsumAvx2(a7);
            out[8]=hsumAvx2(a8);out[9]=hsumAvx2(a9);out[10]=hsumAvx2(a10);
            for(;i<n;++i) {
                const double w=wm[i];
                out[0]+=x0[i]*w;out[1]+=x1[i]*w;out[2]+=x2[i]*w;out[3]+=x3[i]*w;
                out[4]+=x4[i]*w;out[5]+=x5[i]*w;out[6]+=x6[i]*w;out[7]+=x7[i]*w;
                out[8]+=x8[i]*w;out[9]+=x9[i]*w;out[10]+=x10[i]*w;
            }
            return;
        }
        unsigned k=0u;
        for(;k+8u<=kCount;k+=8u) {
            __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
            __m256d a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd(),a6=_mm256_setzero_pd(),a7=_mm256_setzero_pd();
            const double* x0=xPtrs[k],*x1=xPtrs[k+1u],*x2=xPtrs[k+2u],*x3=xPtrs[k+3u];
            const double* x4=xPtrs[k+4u],*x5=xPtrs[k+5u],*x6=xPtrs[k+6u],*x7=xPtrs[k+7u];
            unsigned i=0;
            for(;i+4u<=n;i+=4u) {
                const __m256d vw=_mm256_loadu_pd(wm+i);
                a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
                a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
                a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
                a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
                a4=_mm256_fmadd_pd(_mm256_loadu_pd(x4+i),vw,a4);
                a5=_mm256_fmadd_pd(_mm256_loadu_pd(x5+i),vw,a5);
                a6=_mm256_fmadd_pd(_mm256_loadu_pd(x6+i),vw,a6);
                a7=_mm256_fmadd_pd(_mm256_loadu_pd(x7+i),vw,a7);
            }
            out[k]=hsumAvx2(a0);out[k+1u]=hsumAvx2(a1);out[k+2u]=hsumAvx2(a2);out[k+3u]=hsumAvx2(a3);
            out[k+4u]=hsumAvx2(a4);out[k+5u]=hsumAvx2(a5);out[k+6u]=hsumAvx2(a6);out[k+7u]=hsumAvx2(a7);
            for(;i<n;++i) {
                const double w=wm[i];
                out[k]+=x0[i]*w;out[k+1u]+=x1[i]*w;out[k+2u]+=x2[i]*w;out[k+3u]+=x3[i]*w;
                out[k+4u]+=x4[i]*w;out[k+5u]+=x5[i]*w;out[k+6u]+=x6[i]*w;out[k+7u]+=x7[i]*w;
            }
        }
        for(;k+6u<=kCount;k+=6u) {
            __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd();
            __m256d a3=_mm256_setzero_pd(),a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd();
            const double* x0=xPtrs[k],*x1=xPtrs[k+1u],*x2=xPtrs[k+2u];
            const double* x3=xPtrs[k+3u],*x4=xPtrs[k+4u],*x5=xPtrs[k+5u];
            unsigned i=0;
            for(;i+4u<=n;i+=4u) {
                const __m256d vw=_mm256_loadu_pd(wm+i);
                a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
                a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
                a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
                a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
                a4=_mm256_fmadd_pd(_mm256_loadu_pd(x4+i),vw,a4);
                a5=_mm256_fmadd_pd(_mm256_loadu_pd(x5+i),vw,a5);
            }
            out[k]=hsumAvx2(a0);out[k+1u]=hsumAvx2(a1);out[k+2u]=hsumAvx2(a2);
            out[k+3u]=hsumAvx2(a3);out[k+4u]=hsumAvx2(a4);out[k+5u]=hsumAvx2(a5);
            for(;i<n;++i) {
                const double w=wm[i];
                out[k]+=x0[i]*w;out[k+1u]+=x1[i]*w;out[k+2u]+=x2[i]*w;
                out[k+3u]+=x3[i]*w;out[k+4u]+=x4[i]*w;out[k+5u]+=x5[i]*w;
            }
        }
        for(;k+4u<=kCount;k+=4u) {
            dotRow4Avx2(wm,xPtrs[k],xPtrs[k+1u],xPtrs[k+2u],xPtrs[k+3u],n,
                out[k],out[k+1u],out[k+2u],out[k+3u]);
        }
        if(k+3u<=kCount) {
            dotRow3Avx2(wm,xPtrs[k],xPtrs[k+1u],xPtrs[k+2u],n,out[k],out[k+1u],out[k+2u]);
            k+=3u;
        }
        if(k+2u<=kCount) {
            dotRow2Avx2(wm,xPtrs[k],xPtrs[k+1u],n,out[k],out[k+1u]);
            k+=2u;
        }
        if(k<kCount)out[k]=dotRowAvx2(xPtrs[k],wm,n);
    }
#endif
public:
    OpticsV5(const std::vector<double>& solid,const std::vector<double>& transmission,
        unsigned columns,unsigned rows,unsigned phases,unsigned exposures,double area):
        solidAngles(solid),timeWeights(transmission),width(columns),height(rows),exposureSamples(exposures),
        pixels(static_cast<std::size_t>(columns)*rows),samples(static_cast<std::size_t>(phases)*exposures),pixelArea(area) {
        if(!arithmeticV5()||width<8||width>128||height<8||height>128||phases<1||phases>512||
           exposureSamples<1||exposureSamples>16||!std::isfinite(pixelArea)||pixelArea<1e-14||pixelArea>1||
           solidAngles.size()!=pixels||timeWeights.size()!=pixels*samples)return;
        for(const auto value:solidAngles)if(!std::isfinite(value)||value<0||value>pixelArea)return;
        for(const auto value:timeWeights)if(!std::isfinite(value)||value<0||value>1)return;
        powerOfTwoExposure=(exposureSamples&(exposureSamples-1u))==0u;
        invExposure=powerOfTwoExposure?(1.0/static_cast<double>(exposureSamples)):0.0;
        activeColMin.assign(samples,static_cast<int>(width));
        activeColMax.assign(samples,-1);
        activeRowMin.assign(samples,static_cast<int>(height));
        activeRowMax.assign(samples,-1);
        weightedRowMajor.resize(samples*pixels,0.0);
        rowColBegin.assign(samples*height,static_cast<std::uint16_t>(width));
        rowColEnd.assign(samples*height,0u);
        const double invExpExact=1.0/static_cast<double>(exposureSamples);
        for(std::size_t ti=0;ti<samples;++ti) {
            const double* twBase=timeWeights.data()+ti*pixels;
            double* wmBase=weightedRowMajor.data()+ti*pixels;
            int c0=static_cast<int>(width),c1=-1,r0=static_cast<int>(height),r1=-1;
            for(unsigned row=0;row<height;++row) {
                const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                const double* rowPtr=twBase+rowOff;
                double* wmRow=wmBase+rowOff;
                unsigned rc0=width,rc1=0u;
                for(unsigned col=0;col<width;++col) {
                    const double tw=rowPtr[col];
                    if(tw!=0.0) {
                        wmRow[col]=(solidAngles[rowOff+col]/pixelArea)*(tw*invExpExact);
                        if(col<rc0)rc0=col;
                        rc1=col+1u;
                        const int r=static_cast<int>(row),c=static_cast<int>(col);
                        if(c<c0)c0=c;
                        if(c>c1)c1=c;
                        if(r<r0)r0=r;
                        if(r>r1)r1=r;
                    }
                }
                rowColBegin[ti*height+row]=static_cast<std::uint16_t>(rc0);
                rowColEnd[ti*height+row]=static_cast<std::uint16_t>(rc1);
            }
            activeColMin[ti]=c0;activeColMax[ti]=c1;
            activeRowMin[ti]=r0;activeRowMax[ti]=r1;
        }
        // Build contiguous phase-base (k=0) weights, 2D integral images P2D, and sparse k>=1 deltas.
        phasesCount=phases;
        phaseBaseWm.resize(static_cast<std::size_t>(phases)*pixels,0.0);
        const std::size_t strideP=static_cast<std::size_t>(width)+1u;
        const std::size_t planeP=static_cast<std::size_t>(height+1u)*strideP;
        phase2DPref.assign(static_cast<std::size_t>(phases)*planeP,0.0);
        phaseRowColBegin.assign(static_cast<std::size_t>(phases)*height,static_cast<std::uint16_t>(width));
        phaseRowColEnd.assign(static_cast<std::size_t>(phases)*height,0u);
        phaseActiveColMin.assign(phases,static_cast<int>(width));
        phaseActiveColMax.assign(phases,-1);
        phaseActiveRowMin.assign(phases,static_cast<int>(height));
        phaseActiveRowMax.assign(phases,-1);
        phaseHasDelta.assign(phases,0u);
        const unsigned deltaSlices=(exposureSamples>1u)?(exposureSamples-1u):0u;
        if(deltaSlices>0u)deltaRowOff.assign(static_cast<std::size_t>(phases)*deltaSlices*(height+1u),0u);
        for(unsigned j=0u;j<phases;++j) {
            const std::size_t ti0=static_cast<std::size_t>(j)*exposureSamples;
            const double* srcBase=weightedRowMajor.data()+ti0*pixels;
            double* dstBase=phaseBaseWm.data()+static_cast<std::size_t>(j)*pixels;
            for(std::size_t i=0u;i<pixels;++i)dstBase[i]=srcBase[i];
            for(unsigned row=0u;row<height;++row) {
                phaseRowColBegin[static_cast<std::size_t>(j)*height+row]=rowColBegin[ti0*height+row];
                phaseRowColEnd[static_cast<std::size_t>(j)*height+row]=rowColEnd[ti0*height+row];
            }
            double* p2d=phase2DPref.data()+static_cast<std::size_t>(j)*planeP;
            for(unsigned row=0u;row<height;++row) {
                const double* wmRow=dstBase+static_cast<std::size_t>(row)*width;
                const double* prevRow=p2d+static_cast<std::size_t>(row)*strideP;
                double* curRow=p2d+static_cast<std::size_t>(row+1u)*strideP;
                double rSum=0.0;
                curRow[0]=0.0;
                for(unsigned col=0u;col<width;++col) {
                    rSum+=wmRow[col];
                    curRow[col+1u]=prevRow[col+1u]+rSum;
                }
            }
            int pc0=static_cast<int>(width),pc1=-1,pr0=static_cast<int>(height),pr1=-1;
            for(unsigned k=0u;k<exposureSamples;++k) {
                const std::size_t ti=ti0+k;
                if(activeColMin[ti]<=activeColMax[ti]) {
                    if(activeColMin[ti]<pc0)pc0=activeColMin[ti];
                    if(activeColMax[ti]>pc1)pc1=activeColMax[ti];
                    if(activeRowMin[ti]<pr0)pr0=activeRowMin[ti];
                    if(activeRowMax[ti]>pr1)pr1=activeRowMax[ti];
                }
            }
            phaseActiveColMin[j]=pc0;phaseActiveColMax[j]=pc1;
            phaseActiveRowMin[j]=pr0;phaseActiveRowMax[j]=pr1;
            if(deltaSlices==0u) {
                phaseHasDelta[j]=1u;
            } else {
                const std::size_t maxSparse=pixels/4u;
                bool okSparse=true;
                for(unsigned k=1u;k<exposureSamples;++k) {
                    const double* wmK=weightedRowMajor.data()+(ti0+k)*pixels;
                    std::size_t diffCnt=0u;
                    for(std::size_t i=0u;i<pixels;++i)if(wmK[i]!=dstBase[i])++diffCnt;
                    if(diffCnt>maxSparse){okSparse=false;break;}
                }
                if(okSparse) {
                    phaseHasDelta[j]=1u;
                    for(unsigned k=1u;k<exposureSamples;++k) {
                        const double* wmK=weightedRowMajor.data()+(ti0+k)*pixels;
                        const std::size_t sliceOff=(static_cast<std::size_t>(j)*deltaSlices+(k-1u))*(height+1u);
                        for(unsigned row=0u;row<height;++row) {
                            deltaRowOff[sliceOff+row]=static_cast<std::uint32_t>(deltaW.size());
                            const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                            for(unsigned col=0u;col<width;++col) {
                                const double dw=wmK[rowOff+col]-dstBase[rowOff+col];
                                if(dw!=0.0) {
                                    deltaRow.push_back(static_cast<std::uint8_t>(row));
                                    deltaCol.push_back(static_cast<std::uint8_t>(col));
                                    deltaW.push_back(dw);
                                }
                            }
                        }
                        deltaRowOff[sliceOff+height]=static_cast<std::uint32_t>(deltaW.size());
                    }
                }
            }
        }
        domain=true;
    }
    bool eligibleOptics() const noexcept {return domain;}
    bool intersectActiveBounds(std::size_t timeIndex,int& col0,int& col1,int& row0,int& row1) const noexcept {
        if(!domain||timeIndex>=samples)return true;
        if(activeColMin[timeIndex]>activeColMax[timeIndex])return false;
        if(col0<activeColMin[timeIndex])col0=activeColMin[timeIndex];
        if(col1>activeColMax[timeIndex])col1=activeColMax[timeIndex];
        if(row0<activeRowMin[timeIndex])row0=activeRowMin[timeIndex];
        if(row1>activeRowMax[timeIndex])row1=activeRowMax[timeIndex];
        return col0<=col1&&row0<=row1;
    }
    bool hasPhaseDeltaFast(unsigned phase) const noexcept {
        return domain&&phase<phasesCount&&phaseHasDelta[phase]!=0u;
    }
    bool intersectPhaseActiveBounds(unsigned phase,int& col0,int& col1,int& row0,int& row1) const noexcept {
        if(!domain||phase>=phasesCount)return true;
        if(phaseActiveColMin[phase]>phaseActiveColMax[phase])return false;
        if(col0<phaseActiveColMin[phase])col0=phaseActiveColMin[phase];
        if(col1>phaseActiveColMax[phase])col1=phaseActiveColMax[phase];
        if(row0<phaseActiveRowMin[phase])row0=phaseActiveRowMin[phase];
        if(row1>phaseActiveRowMax[phase])row1=phaseActiveRowMax[phase];
        return col0<=col1&&row0<=row1;
    }
    // Single-slot flat-aware baseWm contraction + optional k>=1 sparse delta for phase j.
    // xProb/yProb MUST be filled (including flat interior) and zero-padded outside [c0,c1)/[r0,r1).
    double evalPhaseBaseFlatAwareV5(unsigned phase,const double* xProb,const double* yProb,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        unsigned flatC0,unsigned flatC1,double flatX,
        unsigned flatR0,unsigned flatR1,double flatY) const noexcept {
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        if(colBegin>=cEnd||rowBegin>=rEnd)return 0.0;
        const double* wmBase=phaseBaseWm.data()+static_cast<std::size_t>(phase)*pixels;
        const std::uint16_t* rcBeg=phaseRowColBegin.data()+static_cast<std::size_t>(phase)*height;
        const std::uint16_t* rcEnd=phaseRowColEnd.data()+static_cast<std::size_t>(phase)*height;
        const std::size_t strideP=static_cast<std::size_t>(width)+1u;
        const std::size_t planeP=static_cast<std::size_t>(height+1u)*strideP;
        const double* p2d=phase2DPref.data()+static_cast<std::size_t>(phase)*planeP;
        unsigned fc0=flatC0<colBegin?colBegin:flatC0;
        unsigned fc1=flatC1>cEnd?cEnd:flatC1;
        if(fc0+4u>=fc1){fc0=cEnd;fc1=cEnd;}
        unsigned fr0=flatR0<rowBegin?rowBegin:flatR0;
        unsigned fr1=flatR1>rEnd?rEnd:flatR1;
        if(fr0+2u>=fr1){fr0=rEnd;fr1=rEnd;}
        const bool hasFC=(fc0<fc1),hasFR=(fr0<fr1);
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        const auto evalRow=[&](unsigned row) noexcept -> double {
            const double yv=yProb[row];
            if(yv==0.0)return 0.0;
            const unsigned c0=colBegin>rcBeg[row]?colBegin:static_cast<unsigned>(rcBeg[row]);
            const unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)return 0.0;
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width;
            double rowDot=0.0;
            if(hasFC&&fc0<c1&&fc1>c0) {
                const unsigned ifc0=fc0>c0?fc0:c0;
                const unsigned ifc1=fc1<c1?fc1:c1;
                if(ifc0>c0) {
                    const unsigned nL=ifc0-c0;
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)rowDot+=dotRowAvx2(xProb+c0,wmRow+c0,nL);
                    else
#endif
                    {for(unsigned i=c0;i<ifc0;++i)rowDot+=xProb[i]*wmRow[i];}
                }
                const double* pNext=p2d+static_cast<std::size_t>(row+1u)*strideP;
                const double* pCur=p2d+static_cast<std::size_t>(row)*strideP;
                rowDot+=flatX*((pNext[ifc1]-pNext[ifc0])-(pCur[ifc1]-pCur[ifc0]));
                if(c1>ifc1) {
                    const unsigned nR=c1-ifc1;
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)rowDot+=dotRowAvx2(xProb+ifc1,wmRow+ifc1,nR);
                    else
#endif
                    {for(unsigned i=ifc1;i<c1;++i)rowDot+=xProb[i]*wmRow[i];}
                }
            } else {
                const unsigned n=c1-c0;
#if FSIM_SOURCE_WAVE_HAS_AVX2
                if(useAvx2)rowDot=dotRowAvx2(xProb+c0,wmRow+c0,n);
                else
#endif
                {for(unsigned i=c0;i<c1;++i)rowDot+=xProb[i]*wmRow[i];}
            }
            return yv*rowDot;
        };
        double acc=0.0;
        if(hasFR) {
            for(unsigned row=rowBegin;row<fr0;++row)acc+=evalRow(row);
            const double* pHi=p2d+static_cast<std::size_t>(fr1)*strideP;
            const double* pLo=p2d+static_cast<std::size_t>(fr0)*strideP;
            double flatStrip=0.0;
            if(hasFC) {
                if(fc0>colBegin) {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)flatStrip+=dotColStripAvx2(pHi,pLo,xProb,colBegin,fc0);
                    else
#endif
                    {for(unsigned c=colBegin;c<fc0;++c)flatStrip+=xProb[c]*((pHi[c+1u]-pLo[c+1u])-(pHi[c]-pLo[c]));}
                }
                flatStrip+=flatX*((pHi[fc1]-pHi[fc0])-(pLo[fc1]-pLo[fc0]));
                if(cEnd>fc1) {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)flatStrip+=dotColStripAvx2(pHi,pLo,xProb,fc1,cEnd);
                    else
#endif
                    {for(unsigned c=fc1;c<cEnd;++c)flatStrip+=xProb[c]*((pHi[c+1u]-pLo[c+1u])-(pHi[c]-pLo[c]));}
                }
            } else {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                if(useAvx2)flatStrip=dotColStripAvx2(pHi,pLo,xProb,colBegin,cEnd);
                else
#endif
                {for(unsigned c=colBegin;c<cEnd;++c)flatStrip+=xProb[c]*((pHi[c+1u]-pLo[c+1u])-(pHi[c]-pLo[c]));}
            }
            acc+=flatY*flatStrip;
            for(unsigned row=fr1;row<rEnd;++row)acc+=evalRow(row);
        } else {
            for(unsigned row=rowBegin;row<rEnd;++row)acc+=evalRow(row);
        }
        return acc;
    }
    double evalPhaseDeltaV5(unsigned phase,unsigned subK,const double* xProb,const double* yProb,
        unsigned rowBegin,unsigned rowEnd) const noexcept {
        if(subK==0u||subK>=exposureSamples)return 0.0;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        if(rowBegin>=rEnd)return 0.0;
        const unsigned deltaSlices=exposureSamples-1u;
        const std::size_t sliceOff=(static_cast<std::size_t>(phase)*deltaSlices+(subK-1u))*(height+1u);
        const std::uint32_t d0=deltaRowOff[sliceOff+rowBegin];
        const std::uint32_t d1=deltaRowOff[sliceOff+rEnd];
        if(d0>=d1)return 0.0;
        const std::uint8_t* dRow=deltaRow.data();
        const std::uint8_t* dCol=deltaCol.data();
        const double* dW=deltaW.data();
        double acc=0.0;
        for(std::uint32_t idx=d0;idx<d1;++idx)
            acc+=yProb[dRow[idx]]*xProb[dCol[idx]]*dW[idx];
        return acc;
    }
    // Single-slot phase contraction using L1/L2 phaseBaseWm + P2D flat collapse + sparse delta.
    bool evalPhaseSubFastV5(unsigned phase,unsigned subK,const double* xProb,const double* yProb,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        unsigned flatC0,unsigned flatC1,double flatX,
        unsigned flatR0,unsigned flatR1,double flatY,double& outVal) const noexcept {
        if(!domain||phase>=phasesCount||subK>=exposureSamples||!xProb||!yProb)return false;
        if(!phaseHasDelta[phase]) {
            double acc=0.0;
            if(!addSampleRangeFastV5(acc,xProb,yProb,colBegin,colEnd,rowBegin,rowEnd,
                static_cast<std::size_t>(phase)*exposureSamples+subK,&outVal))return false;
            return true;
        }
        double v=evalPhaseBaseFlatAwareV5(phase,xProb,yProb,colBegin,colEnd,rowBegin,rowEnd,
            flatC0,flatC1,flatX,flatR0,flatR1,flatY);
        if(subK>0u)v+=evalPhaseDeltaV5(phase,subK,xProb,yProb,rowBegin,rowEnd);
        outVal=v;
        return true;
    }
    // Multi-slot phase-base contraction on L1-resident phaseBaseWm[phase] + sparse deltas for k>=1.
    // All xProbs[s]/yProbs[s] must be zero-padded outside their active ranges.
    bool evalPhaseBatchFastV5(unsigned phase,const double* const* xProbs,const double* const* yProbs,
        const unsigned* subKs,unsigned slotCount,unsigned unionColBegin,unsigned unionColEnd,
        unsigned unionRowBegin,unsigned unionRowEnd,double* subOuts,
        const int* slotCol0=nullptr,const int* slotCol1=nullptr,
        const int* slotRow0=nullptr,const int* slotRow1=nullptr) const noexcept {
        if(!domain||phase>=phasesCount||slotCount==0u||slotCount>16u||!xProbs||!yProbs||!subKs||!subOuts)return false;
        if(!phaseHasDelta[phase]) {
            for(unsigned s=0u;s<slotCount;++s) {
                const unsigned c0=slotCol0?(slotCol0[s]>0?static_cast<unsigned>(slotCol0[s]):0u):unionColBegin;
                const unsigned c1=slotCol1?(slotCol1[s]>=0?static_cast<unsigned>(slotCol1[s]+1):0u):unionColEnd;
                const unsigned r0=slotRow0?(slotRow0[s]>0?static_cast<unsigned>(slotRow0[s]):0u):unionRowBegin;
                const unsigned r1=slotRow1?(slotRow1[s]>=0?static_cast<unsigned>(slotRow1[s]+1):0u):unionRowEnd;
                double dummy=0.0;
                if(!addSampleRangeFastV5(dummy,xProbs[s],yProbs[s],c0,c1,r0,r1,
                    static_cast<std::size_t>(phase)*exposureSamples+subKs[s],&subOuts[s]))return false;
            }
            return true;
        }
        const unsigned cEnd=unionColEnd<width?unionColEnd:width;
        const unsigned rEnd=unionRowEnd<height?unionRowEnd:height;
        const double* wmBase=phaseBaseWm.data()+static_cast<std::size_t>(phase)*pixels;
        const std::uint16_t* rcBeg=phaseRowColBegin.data()+static_cast<std::size_t>(phase)*height;
        const std::uint16_t* rcEnd=phaseRowColEnd.data()+static_cast<std::size_t>(phase)*height;
        double acc[16]{};
        const double* uniqXBase[16];
        unsigned slotToUniqX[16];
        unsigned nUniqX=0u;
        for(unsigned s=0u;s<slotCount;++s) {
            const double* xp=xProbs[s];
            unsigned found=nUniqX;
            for(unsigned u=0u;u<nUniqX;++u)if(uniqXBase[u]==xp){found=u;break;}
            if(found==nUniqX)uniqXBase[nUniqX++]=xp;
            slotToUniqX[s]=found;
        }
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        for(unsigned row=unionRowBegin;row<rEnd;++row) {
            unsigned c0=unionColBegin>rcBeg[row]?unionColBegin:static_cast<unsigned>(rcBeg[row]);
            unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)continue;
            unsigned activeIdx[16];
            double activeY[16];
            unsigned nAct=0u;
            unsigned xMask=0u;
            unsigned actC0=c1,actC1=c0;
            for(unsigned s=0u;s<slotCount;++s) {
                const double yv=yProbs[s][row];
                if(yv!=0.0) {
                    activeIdx[nAct]=s;
                    activeY[nAct]=yv;
                    xMask|=(1u<<slotToUniqX[s]);
                    if(slotCol0&&slotCol1) {
                        const unsigned sc0=slotCol0[s]>0?static_cast<unsigned>(slotCol0[s]):0u;
                        const unsigned sc1=slotCol1[s]>=0?static_cast<unsigned>(slotCol1[s]+1):0u;
                        if(sc0<actC0)actC0=sc0;
                        if(sc1>actC1)actC1=sc1;
                    }
                    ++nAct;
                }
            }
            if(nAct==0u)continue;
            if(slotCol0&&slotCol1) {
                if(actC0>c0)c0=actC0;
                if(actC1<c1)c1=actC1;
                if(c0>=c1)continue;
            }
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width+c0;
            const unsigned n=c1-c0;
            const double* rowXPtrs[16];
            unsigned rowXUniq[16];
            unsigned nRowX=0u;
            for(unsigned u=0u;u<nUniqX;++u) {
                if(xMask&(1u<<u)) {
                    rowXPtrs[nRowX]=uniqXBase[u]+c0;
                    rowXUniq[nRowX]=u;
                    ++nRowX;
                }
            }
            double rowDots[16];
#if FSIM_SOURCE_WAVE_HAS_AVX2
            if(useAvx2)dotRowMultiAvx2(wmRow,rowXPtrs,nRowX,n,rowDots);
            else
#endif
            {
                for(unsigned k=0u;k<nRowX;++k) {
                    const double* xr=rowXPtrs[k];
                    double d=0.0;
                    for(unsigned i=0u;i<n;++i)d+=xr[i]*wmRow[i];
                    rowDots[k]=d;
                }
            }
            double uniqDot[16];
            for(unsigned k=0u;k<nRowX;++k)uniqDot[rowXUniq[k]]=rowDots[k];
            for(unsigned ai=0u;ai<nAct;++ai) {
                const unsigned s=activeIdx[ai];
                acc[s]+=activeY[ai]*uniqDot[slotToUniqX[s]];
            }
        }
        for(unsigned s=0u;s<slotCount;++s) {
            double v=acc[s];
            if(subKs[s]>0u) {
                const unsigned sr0=slotRow0?(slotRow0[s]>0?static_cast<unsigned>(slotRow0[s]):0u):unionRowBegin;
                const unsigned sr1=slotRow1?(slotRow1[s]>=0?static_cast<unsigned>(slotRow1[s]+1):0u):rEnd;
                v+=evalPhaseDeltaV5(phase,subKs[s],xProbs[s],yProbs[s],sr0,sr1);
            }
            subOuts[s]=v;
        }
        return true;
    }
    // Single-pass flat-aware Jac4 contraction on phaseBaseWm[phase] + P2D + sparse delta for subK.
    bool addPhaseJac4FastV5(unsigned phase,unsigned subK,
        const double* xP,const double* dXc,const double* dXs,
        const double* yP,const double* dYc,const double* dYs,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        unsigned flatC0,unsigned flatC1,double flatX,double flatDXs,
        unsigned flatR0,unsigned flatR1,double flatY,double flatDYs,
        double& dSdx,double& dSdy,double& dSdsw,double& dSdsh) const noexcept {
        if(!domain||phase>=phasesCount||subK>=exposureSamples||!xP||!dXc||!dXs||!yP||!dYc||!dYs)return false;
        if(!phaseHasDelta[phase]) {
            return addSampleRangeJac4FastV5(xP,dXc,dXs,yP,dYc,dYs,colBegin,colEnd,rowBegin,rowEnd,
                static_cast<std::size_t>(phase)*exposureSamples+subK,dSdx,dSdy,dSdsw,dSdsh);
        }
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        if(colBegin>=cEnd||rowBegin>=rEnd){dSdx=0.0;dSdy=0.0;dSdsw=0.0;dSdsh=0.0;return true;}
        const double* wmBase=phaseBaseWm.data()+static_cast<std::size_t>(phase)*pixels;
        const std::uint16_t* rcBeg=phaseRowColBegin.data()+static_cast<std::size_t>(phase)*height;
        const std::uint16_t* rcEnd=phaseRowColEnd.data()+static_cast<std::size_t>(phase)*height;
        const std::size_t strideP=static_cast<std::size_t>(width)+1u;
        const std::size_t planeP=static_cast<std::size_t>(height+1u)*strideP;
        const double* p2d=phase2DPref.data()+static_cast<std::size_t>(phase)*planeP;
        unsigned fc0=flatC0<colBegin?colBegin:flatC0;
        unsigned fc1=flatC1>cEnd?cEnd:flatC1;
        if(fc0+4u>=fc1){fc0=cEnd;fc1=cEnd;}
        unsigned fr0=flatR0<rowBegin?rowBegin:flatR0;
        unsigned fr1=flatR1>rEnd?rEnd:flatR1;
        if(fr0+2u>=fr1){fr0=rEnd;fr1=rEnd;}
        const bool hasFC=(fc0<fc1),hasFR=(fr0<fr1);
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        double aX=0.0,aY=0.0,aW=0.0,aH=0.0;
        const auto accumRow=[&](unsigned row) noexcept {
            const double yp=yP[row],yc=dYc[row],ys=dYs[row];
            if(yp==0.0&&yc==0.0&&ys==0.0)return;
            const unsigned c0=colBegin>rcBeg[row]?colBegin:static_cast<unsigned>(rcBeg[row]);
            const unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)return;
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width;
            const bool needP=(yc!=0.0||ys!=0.0),needCS=(yp!=0.0);
            double dotP=0.0,dotC=0.0,dotS=0.0;
            const auto addSeg=[&](unsigned s0,unsigned s1) noexcept {
                const unsigned n=s1-s0;
                if(n==0u)return;
                double p0=0.0,p1=0.0,p2=0.0;
                if(needP&&needCS) {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)dotRow3Avx2(wmRow+s0,xP+s0,dXc+s0,dXs+s0,n,p0,p1,p2);
                    else
#endif
                    {for(unsigned i=s0;i<s1;++i){const double w=wmRow[i];p0+=xP[i]*w;p1+=dXc[i]*w;p2+=dXs[i]*w;}}
                    dotP+=p0;dotC+=p1;dotS+=p2;
                } else if(needCS) {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)dotRow2Avx2(wmRow+s0,dXc+s0,dXs+s0,n,p1,p2);
                    else
#endif
                    {for(unsigned i=s0;i<s1;++i){const double w=wmRow[i];p1+=dXc[i]*w;p2+=dXs[i]*w;}}
                    dotC+=p1;dotS+=p2;
                } else {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                    if(useAvx2)p0=dotRowAvx2(xP+s0,wmRow+s0,n);
                    else
#endif
                    {for(unsigned i=s0;i<s1;++i)p0+=xP[i]*wmRow[i];}
                    dotP+=p0;
                }
            };
            if(hasFC&&fc0<c1&&fc1>c0) {
                const unsigned ifc0=fc0>c0?fc0:c0;
                const unsigned ifc1=fc1<c1?fc1:c1;
                addSeg(c0,ifc0);
                const double* pNext=p2d+static_cast<std::size_t>(row+1u)*strideP;
                const double* pCur=p2d+static_cast<std::size_t>(row)*strideP;
                const double rowFlatW=(pNext[ifc1]-pNext[ifc0])-(pCur[ifc1]-pCur[ifc0]);
                dotP+=flatX*rowFlatW;
                dotS+=flatDXs*rowFlatW;
                addSeg(ifc1,c1);
            } else {
                addSeg(c0,c1);
            }
            if(needCS){aX+=yp*dotC;aW+=yp*dotS;}
            if(needP){aY+=yc*dotP;aH+=ys*dotP;}
        };
        if(hasFR) {
            for(unsigned row=rowBegin;row<fr0;++row)accumRow(row);
            const double* pHi=p2d+static_cast<std::size_t>(fr1)*strideP;
            const double* pLo=p2d+static_cast<std::size_t>(fr0)*strideP;
            double fDotP=0.0,fDotC=0.0,fDotS=0.0;
            const auto addColStrip=[&](unsigned s0,unsigned s1) noexcept {
                if(s0>=s1)return;
                double p0=0.0,p1=0.0,p2=0.0;
#if FSIM_SOURCE_WAVE_HAS_AVX2
                if(useAvx2)dotColStrip3Avx2(pHi,pLo,xP,dXc,dXs,s0,s1,p0,p1,p2);
                else
#endif
                {
                    for(unsigned c=s0;c<s1;++c) {
                        const double w=(pHi[c+1u]-pLo[c+1u])-(pHi[c]-pLo[c]);
                        p0+=xP[c]*w;p1+=dXc[c]*w;p2+=dXs[c]*w;
                    }
                }
                fDotP+=p0;fDotC+=p1;fDotS+=p2;
            };
            if(hasFC) {
                addColStrip(colBegin,fc0);
                const double flatW=(pHi[fc1]-pHi[fc0])-(pLo[fc1]-pLo[fc0]);
                fDotP+=flatX*flatW;
                fDotS+=flatDXs*flatW;
                addColStrip(fc1,cEnd);
            } else {
                addColStrip(colBegin,cEnd);
            }
            aX+=flatY*fDotC;
            aW+=flatY*fDotS;
            aH+=flatDYs*fDotP;
            for(unsigned row=fr1;row<rEnd;++row)accumRow(row);
        } else {
            for(unsigned row=rowBegin;row<rEnd;++row)accumRow(row);
        }
        if(subK>0u) {
            const unsigned deltaSlices=exposureSamples-1u;
            const std::size_t sliceOff=(static_cast<std::size_t>(phase)*deltaSlices+(subK-1u))*(height+1u);
            const std::uint32_t d0=deltaRowOff[sliceOff+rowBegin];
            const std::uint32_t d1=deltaRowOff[sliceOff+rEnd];
            const std::uint8_t* dRow=deltaRow.data();
            const std::uint8_t* dCol=deltaCol.data();
            const double* dW=deltaW.data();
            for(std::uint32_t idx=d0;idx<d1;++idx) {
                const unsigned r=dRow[idx],c=dCol[idx];
                const double dw=dW[idx];
                const double yp=yP[r],xp=xP[c];
                aX+=(yp*dXc[c])*dw;
                aW+=(yp*dXs[c])*dw;
                aY+=(dYc[r]*xp)*dw;
                aH+=(dYs[r]*xp)*dw;
            }
        }
        dSdx=aX;dSdy=aY;dSdsw=aW;dSdsh=aH;
        return true;
    }

    // Stack-buffer overload avoiding per-trajectory 512 KB heap allocations
    // while preserving the exact nonzero row-major arithmetic and checks.
    // When subOut is non-null, writes the per-subexposure sum without changing
    // the exact cross-subexposure accumulation order in accumulator.
    bool addSampleRange(double& accumulator,const double* xProb,const double* yProb,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        std::size_t timeIndex,double* subOut=nullptr,bool arithmeticVerified=false) const noexcept {
        if(!domain||(!arithmeticVerified&&!arithmeticV5())||timeIndex>=samples||!xProb||!yProb||
           !std::isfinite(accumulator)||accumulator<0||(accumulator==0&&std::signbit(accumulator)))return false;
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        std::array<unsigned,128> columns{},rows{};std::size_t columnCount=0,rowCount=0;
        for(unsigned col=colBegin;col<cEnd;++col) {
            const double value=xProb[col];
            if(!std::isfinite(value)||value<0||value>1)return false;
            if(value!=0)columns[columnCount++]=col;
        }
        for(unsigned row=rowBegin;row<rEnd;++row) {
            const double value=yProb[row];
            if(!std::isfinite(value)||value<0||value>1)return false;
            if(value!=0)rows[rowCount++]=row;
        }
        const double* twBase=timeWeights.data()+timeIndex*pixels;
        double subAcc=0.0;
        if(powerOfTwoExposure) {
            const double invExp=invExposure;
            for(std::size_t ri=0;ri<rowCount;++ri) {
                const auto row=rows[ri];
                const double yv=yProb[row];
                const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                for(std::size_t ci=0;ci<columnCount;++ci) {
                    const auto col=columns[ci];
                    const auto index=rowOff+col;
                    const double tw=twBase[index];
                    if(tw==0.0)continue;
                    const double value=yv*xProb[col]*solidAngles[index]/pixelArea;
                    const double term=value*tw*invExp;
                    accumulator+=term;
                    if(subOut)subAcc+=term;
                }
            }
        } else {
            for(std::size_t ri=0;ri<rowCount;++ri) {
                const auto row=rows[ri];
                const double yv=yProb[row];
                const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                for(std::size_t ci=0;ci<columnCount;++ci) {
                    const auto col=columns[ci];
                    const auto index=rowOff+col;
                    const double tw=twBase[index];
                    if(tw==0.0)continue;
                    const double value=yv*xProb[col]*solidAngles[index]/pixelArea;
                    const double term=value*tw/exposureSamples;
                    accumulator+=term;
                    if(subOut)subAcc+=term;
                }
            }
        }
        if(subOut)*subOut=subAcc;
        return true;
    }

    // Fast branchless AVX2 FMA separable contraction using precomputed combined
    // optical weights (solidAngles/pixelArea)*(timeWeights/exposureSamples) on the
    // exact active column span per row. For ConicFastV5 (certified <= 1e-9).
    bool addSampleRangeFastV5(double& accumulator,const double* xProb,const double* yProb,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        std::size_t timeIndex,double* subOut=nullptr) const noexcept {
        if(!domain||timeIndex>=samples||!xProb||!yProb||!std::isfinite(accumulator))return false;
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        const double* wmBase=weightedRowMajor.data()+timeIndex*pixels;
        const std::uint16_t* rcBeg=rowColBegin.data()+timeIndex*height;
        const std::uint16_t* rcEnd=rowColEnd.data()+timeIndex*height;
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        double subAcc=0.0;
        for(unsigned row=rowBegin;row<rEnd;++row) {
            const double yv=yProb[row];
            if(yv==0.0)continue;
            const unsigned c0=colBegin>rcBeg[row]?colBegin:static_cast<unsigned>(rcBeg[row]);
            const unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)continue;
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width+c0;
            const double* xRow=xProb+c0;
            const unsigned n=c1-c0;
            double rowDot=0.0;
#if FSIM_SOURCE_WAVE_HAS_AVX2
            if(useAvx2)rowDot=dotRowAvx2(xRow,wmRow,n);
            else
#endif
            {
                for(unsigned i=0;i<n;++i)rowDot+=xRow[i]*wmRow[i];
            }
            subAcc+=yv*rowDot;
        }
        accumulator+=subAcc;
        if(subOut)*subOut=subAcc;
        return true;
    }

    // Batched multi-slot separable contraction on one subexposure timeIndex,
    // streaming weightedRowMajor[timeIndex] once from cache across all slots.
    // All xProbs[s] must be zero-padded outside their active column range.
    bool addSampleRangeBatchFastV5(const double* const* xProbs,const double* const* yProbs,
        unsigned slotCount,unsigned unionColBegin,unsigned unionColEnd,
        unsigned unionRowBegin,unsigned unionRowEnd,std::size_t timeIndex,
        double* subOuts,const int* slotCol0=nullptr,const int* slotCol1=nullptr) const noexcept {
        if(!domain||timeIndex>=samples||slotCount==0u||slotCount>16u||!xProbs||!yProbs||!subOuts)return false;
        const unsigned cEnd=unionColEnd<width?unionColEnd:width;
        const unsigned rEnd=unionRowEnd<height?unionRowEnd:height;
        const double* wmBase=weightedRowMajor.data()+timeIndex*pixels;
        const std::uint16_t* rcBeg=rowColBegin.data()+timeIndex*height;
        const std::uint16_t* rcEnd=rowColEnd.data()+timeIndex*height;
        double acc[16]{};
        const double* uniqXBase[16];
        unsigned slotToUniqX[16];
        unsigned nUniqX=0u;
        for(unsigned s=0u;s<slotCount;++s) {
            const double* xp=xProbs[s];
            unsigned found=nUniqX;
            for(unsigned u=0u;u<nUniqX;++u) {
                if(uniqXBase[u]==xp){found=u;break;}
            }
            if(found==nUniqX)uniqXBase[nUniqX++]=xp;
            slotToUniqX[s]=found;
        }
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        for(unsigned row=unionRowBegin;row<rEnd;++row) {
            unsigned c0=unionColBegin>rcBeg[row]?unionColBegin:static_cast<unsigned>(rcBeg[row]);
            unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)continue;
            unsigned activeIdx[16];
            double activeY[16];
            unsigned nAct=0u;
            unsigned xMask=0u;
            unsigned actC0=c1,actC1=c0;
            for(unsigned s=0u;s<slotCount;++s) {
                const double yv=yProbs[s][row];
                if(yv!=0.0) {
                    activeIdx[nAct]=s;
                    activeY[nAct]=yv;
                    xMask|=(1u<<slotToUniqX[s]);
                    if(slotCol0&&slotCol1) {
                        const unsigned sc0=slotCol0[s]>0?static_cast<unsigned>(slotCol0[s]):0u;
                        const unsigned sc1=slotCol1[s]>=0?static_cast<unsigned>(slotCol1[s]+1):0u;
                        if(sc0<actC0)actC0=sc0;
                        if(sc1>actC1)actC1=sc1;
                    }
                    ++nAct;
                }
            }
            if(nAct==0u)continue;
            if(slotCol0&&slotCol1) {
                if(actC0>c0)c0=actC0;
                if(actC1<c1)c1=actC1;
                if(c0>=c1)continue;
            }
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width+c0;
            const unsigned n=c1-c0;
            const double* rowXPtrs[16];
            unsigned rowXUniq[16];
            unsigned nRowX=0u;
            for(unsigned u=0u;u<nUniqX;++u) {
                if(xMask&(1u<<u)) {
                    rowXPtrs[nRowX]=uniqXBase[u]+c0;
                    rowXUniq[nRowX]=u;
                    ++nRowX;
                }
            }
            double rowDots[16];
#if FSIM_SOURCE_WAVE_HAS_AVX2
            if(useAvx2) {
                dotRowMultiAvx2(wmRow,rowXPtrs,nRowX,n,rowDots);
            } else
#endif
            {
                for(unsigned k=0u;k<nRowX;++k) {
                    const double* xr=rowXPtrs[k];
                    double d=0.0;
                    for(unsigned i=0u;i<n;++i)d+=xr[i]*wmRow[i];
                    rowDots[k]=d;
                }
            }
            double uniqDot[16];
            for(unsigned k=0u;k<nRowX;++k)uniqDot[rowXUniq[k]]=rowDots[k];
            for(unsigned ai=0u;ai<nAct;++ai) {
                const unsigned s=activeIdx[ai];
                acc[s]+=activeY[ai]*uniqDot[slotToUniqX[s]];
            }
        }
        for(unsigned s=0u;s<slotCount;++s)subOuts[s]=acc[s];
        return true;
    }

    // Specialized single-pass 4-derivative separable contraction for analytic
    // source Jacobians: computes (dS/dx, dS/dy, dS/dsw, dS/dsh) in ONE scan of
    // weightedRowMajor[timeIndex] with zero slot deduplication or bitmask overhead.
    bool addSampleRangeJac4FastV5(const double* xP,const double* dXc,const double* dXs,
        const double* yP,const double* dYc,const double* dYs,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        std::size_t timeIndex,double& dSdx,double& dSdy,double& dSdsw,double& dSdsh) const noexcept {
        if(!domain||timeIndex>=samples||!xP||!dXc||!dXs||!yP||!dYc||!dYs)return false;
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        const double* wmBase=weightedRowMajor.data()+timeIndex*pixels;
        const std::uint16_t* rcBeg=rowColBegin.data()+timeIndex*height;
        const std::uint16_t* rcEnd=rowColEnd.data()+timeIndex*height;
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        double aX=0.0,aY=0.0,aW=0.0,aH=0.0;
        for(unsigned row=rowBegin;row<rEnd;++row) {
            const double yp=yP[row],yc=dYc[row],ys=dYs[row];
            if(yp==0.0&&yc==0.0&&ys==0.0)continue;
            const unsigned c0=colBegin>rcBeg[row]?colBegin:static_cast<unsigned>(rcBeg[row]);
            const unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)continue;
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width+c0;
            const unsigned n=c1-c0;
            const bool needP=(yc!=0.0||ys!=0.0);
            const bool needCS=(yp!=0.0);
            double dotP=0.0,dotC=0.0,dotS=0.0;
            if(needP&&needCS) {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                if(useAvx2)dotRow3Avx2(wmRow,xP+c0,dXc+c0,dXs+c0,n,dotP,dotC,dotS);
                else
#endif
                {
                    const double* xp=xP+c0,*xc=dXc+c0,*xs=dXs+c0;
                    for(unsigned i=0u;i<n;++i){const double w=wmRow[i];dotP+=xp[i]*w;dotC+=xc[i]*w;dotS+=xs[i]*w;}
                }
                aX+=yp*dotC;aW+=yp*dotS;
                aY+=yc*dotP;aH+=ys*dotP;
            } else if(needCS) {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                if(useAvx2)dotRow2Avx2(wmRow,dXc+c0,dXs+c0,n,dotC,dotS);
                else
#endif
                {
                    const double* xc=dXc+c0,*xs=dXs+c0;
                    for(unsigned i=0u;i<n;++i){const double w=wmRow[i];dotC+=xc[i]*w;dotS+=xs[i]*w;}
                }
                aX+=yp*dotC;aW+=yp*dotS;
            } else {
#if FSIM_SOURCE_WAVE_HAS_AVX2
                if(useAvx2)dotP=dotRowAvx2(xP+c0,wmRow,n);
                else
#endif
                {
                    const double* xp=xP+c0;
                    for(unsigned i=0u;i<n;++i)dotP+=xp[i]*wmRow[i];
                }
                aY+=yc*dotP;aH+=ys*dotP;
            }
        }
        dSdx=aX;dSdy=aY;dSdsw=aW;dSdsh=aH;
        return true;
    }

    bool addSampleSlice(double& accumulator,const double* xProb,const double* yProb,
        std::size_t timeIndex,double* subOut=nullptr) const noexcept {
        return addSampleRange(accumulator,xProb,yProb,0u,width,0u,height,timeIndex,subOut,false);
    }

    // False leaves the caller's accumulator untouched and REQUIRES the exact
    // old dense loop. No refusal, threshold, tail cutoff, or replacement value.
    // A double& deliberately preserves addition order ACROSS subexposures.
    bool addSample(double& accumulator,const std::vector<double>& xProbability,
        const std::vector<double>& yProbability,std::size_t timeIndex) const noexcept {
        if(!domain||!arithmeticV5()||timeIndex>=samples||
           xProbability.size()!=samples*width||yProbability.size()!=samples*height)return false;
        return addSampleSlice(accumulator,xProbability.data()+timeIndex*width,
            yProbability.data()+timeIndex*height,timeIndex);
    }
};
} // namespace fsim::ms::components::source_wave_sum_v5
